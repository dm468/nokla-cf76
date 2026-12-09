/* dev/dsp_lle.c — optional low-level DSP emulation (--dsp=lle; default stays the dev/baseband.c stub).
 *
 * The PMB8876 Teak DSP (mask ROM 0801, embedded from runner/dsprom/) runs on its own host thread "dsp" through
 * the pmb887x-emu DSP LLE runtime + peripherals copied to src/dsplle/ (GPL-2.0-or-later, see the note there) and
 * a plain-C Teak interpreter (src/dsplle/teak_interp.c) in place of the QEMU TCG JIT.
 *
 * ARM side (thread F, traps): DSP regs F6000000..F6000FFF are delegated here by dev/baseband.c (dsp_lle_ops);
 * the shared RAM F6001000.. (DSP D000..DBFF) is the same memory as baseband.c's alias (direct guest access, no
 * traps), so the runtime reads/writes it in place.  SCU_DSP_INT bits -> DSP INT requests, SCU_RST_REQ.DSP ->
 * reset, DSP -> ARM requests are posted atomically and raised on thread F (SCU DSP_SRCn, IRQ 57..60) from a 1 ms
 * htimer and on every DSP register access.
 *
 * Time: the DSP thread runs clock_hz * elapsed wall time cycles (default 104 MHz, EL71_DSP_MHZ), like the
 * pmb887x-emu dsp_sync() but on wall-clock; if it falls behind more than 20 ms the backlog is dropped (DSP time
 * slows down, audio is not lost: sinks take samples by DSP time).  When the core is idle (halt / waiting for an
 * interrupt) the thread sleeps until the next peripheral event (max 20 ms) or a kick from the ARM side.
 * Handshake: a COM_STATUS read with a flag the ARM set and the DSP has not cleared yet waits for the DSP
 * (<= 20 ms) like pmb887x-emu's dsp_wait_comm_clear, so firmware poll budgets are not burnt in microseconds.
 *
 * Audio: I2S1/I2S2 TX frames and the AFE EP/EPPA lines -> WAV files (EL71_DSP_WAV=prefix or --dsp-wav, one file
 * per source and format: PREFIX.i2s2.wav, ...) and, if --snd is given, the host sink (snd_push from this thread;
 * each output is its own mixer source with this thread as its single producer; the PASIC key click of
 * dev/dsp_audio.c is another source, filled by thread F). */
#define _GNU_SOURCE
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include <unistd.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include "dev.h"
#include "log.h"
#include "decode.h"
#include "mem.h"
#include "pmb_mod.h"
#include "sysregs.h"
#include "timers.h"
#include "ipc.h"
#include "snd.h"
#include "baseband.h"
#include "../dsplle/dsp_compat.h"
#include "../dsplle/runtime.h"

const char *dsp_mode_opt;        /* --dsp: "stub" (default) | "lle" */
const char *dsp_wav_opt;         /* --dsp-wav PREFIX */

extern const uint8_t dsplle_prom_0801[], dsplle_prom_0801_end[], dsplle_drom_0801[], dsplle_drom_0801_end[];
const pmb887x_dsp_config_t *dsplle_pmb8876_config(void);
extern uint32_t *teak_prof_cycles;
extern uint32_t teak_prof_ops[128 * 16];
extern uint64_t teak_prof_blocks;
extern int teak_jit_mode __attribute__((weak));
extern uint64_t teak_jit_stats[12] __attribute__((weak));
extern uint32_t teak_jit_fb_ops[128] __attribute__((weak));
extern void teak_kernels_report(void (*out)(const char *line)) __attribute__((weak));
static void kernel_line(const char *l) { LOGI("dsp-lle", "%s", l); }

/* how far the DSP may fall behind wall time before DSP time is dropped (EL71_DSP_BACKLOG_MS, default 20) */
static uint64_t lle_backlog_ns = 20 * 1000000ull;
#define LLE_MAX_BACKLOG_NS lle_backlog_ns
#define LLE_RUN_CYCLES 16384u
#define LLE_COMM_WAIT_NS (20 * 1000000ull)

void dsplle_fatal(const char *file, int line, const char *what)
{
    die("dsp-lle: assertion failed at %s:%d: %s", file, line, what);
}

static struct {
    bool on;
    dsp_runtime_t *rt;
    uint16_t *shm;
    pthread_mutex_t lock;           /* runtime/bus state */
    pthread_cond_t wake, done, fair;
    volatile int want;              /* ARM side waiting for the lock: the DSP thread yields */
    volatile int kicked;
    pmod_clc_t clc;
    uint32_t clock_hz, ms_clock_hz;
    bool running_clock;             /* clock_hz != 0 (CLC enabled) */
    uint16_t comm_status, comm_pending;  /* under lock */
    volatile uint32_t irq_pend;     /* DSP -> ARM request bits (atomic) */
    uint64_t sync_ns;               /* wall time accounted up to */
    uint64_t pending_cycles, cycle_debt, rem;
    htimer_t *tm;
    /* stats */
    uint64_t cycles_run, cycles_idle, syncs, sleeps, irqs[4], requests[3], resets, comm_waits, comm_timeouts;
    uint64_t audio_frames[4];
    uint64_t busy_ns, raised, status_reads, last_report_ns;
    volatile uint64_t caught_up_ns;   /* wall time up to which the DSP has run (set after a sync with no backlog) */
    uint64_t catchup_waits, run_ns, idle_ns;
    uint64_t dropped_ns, drops;     /* wall time the DSP could not keep up with (backlog > 20 ms dropped) */
    uint64_t adrop_ns, adrops;      /* the same while an audio stream is playing and >= 1 ms each: audible gaps */
    uint64_t report_ns, thread_cpu_ns;   /* report interval (EL71_DSP_REPORT_MS); dsp thread CPU at the last report */
} L;

/* ================================================================ audio sinks */
enum { SRC_I2S1, SRC_I2S2, SRC_AFE_EP, SRC_AFE_EPPA, SRC_N };
static const char *src_name[SRC_N] = { "i2s1", "i2s2", "afe_ep", "afe_eppa" };
static struct sink {
    FILE *f;
    unsigned rate, ch, seg;
    uint64_t frames;        /* in the current file */
    uint64_t last_ns;       /* wall time of the last write: a gap > 0.3 s starts a new file */
    int16_t peak;
} snk[SRC_N];

/* a drop of d ns of DSP time: audible (the speaker sink underruns) when a stream wrote in the last 100 ms */
static void note_drop(uint64_t now, uint64_t d)
{
    if (d < 1000000) return;
    for (int i = 0; i < SRC_N; i++)
        if (snk[i].last_ns && now - snk[i].last_ns < 100000000ull) { L.adrop_ns += d; L.adrops++; return; }
}

static void wav_header(FILE *f, unsigned rate, unsigned ch, uint64_t frames)
{
    uint32_t data = (uint32_t)(frames * ch * 2);
    uint8_t h[44];
    memcpy(h, "RIFF", 4);
    uint32_t v = 36 + data; memcpy(h + 4, &v, 4);
    memcpy(h + 8, "WAVEfmt ", 8);
    v = 16; memcpy(h + 16, &v, 4);
    uint16_t s = 1; memcpy(h + 20, &s, 2);
    s = (uint16_t)ch; memcpy(h + 22, &s, 2);
    v = rate; memcpy(h + 24, &v, 4);
    v = rate * ch * 2; memcpy(h + 28, &v, 4);
    s = (uint16_t)(ch * 2); memcpy(h + 32, &s, 2);
    s = 16; memcpy(h + 34, &s, 2);
    memcpy(h + 36, "data", 4);
    memcpy(h + 40, &data, 4);
    fseek(f, 0, SEEK_SET);
    fwrite(h, 1, 44, f);
    fseek(f, 0, SEEK_END);
}

static void sink_close(struct sink *s)
{
    if (!s->f) return;
    wav_header(s->f, s->rate, s->ch, s->frames);
    fclose(s->f);
    s->f = NULL;
}

static void sink_format(int src, unsigned rate, unsigned ch)
{
    struct sink *s = &snk[src];
    if (ch < 1) ch = 1;
    if (ch > 2) ch = 2;
    if (s->rate == rate && s->ch == ch) return;
    sink_close(s);
    s->rate = rate;
    s->ch = ch;
    LOGI("dsp-lle", "%s: format %u Hz x%u", src_name[src], rate, ch);
}

static void sink_write(int src, const int16_t *pcm, size_t frames)
{
    struct sink *s = &snk[src];
    if (!frames) return;
    /* the time of the current sync step (a few ms at most behind): a clock_gettime per audio frame was ~7 % of the
     * DSP thread on the phone (seccomp-filtered syscall) */
    uint64_t now = L.sync_ns ? L.sync_ns : host_now_ns();
    if (s->last_ns && now - s->last_ns > 300000000ull) {
        LOGI("dsp-lle", "%s: stream resumed after %.2f s (frame %llu)", src_name[src], (now - s->last_ns) / 1e9,
             (unsigned long long)L.audio_frames[src]);
        sink_close(s);
    } else if (!s->last_ns) LOGI("dsp-lle", "%s: stream started", src_name[src]);
    s->last_ns = now;
    L.audio_frames[src] += frames;
    if (dsp_wav_opt && s->rate) {
        if (!s->f) {
            char path[512];
            snprintf(path, sizeof path, "%s.%s.%u.wav", dsp_wav_opt, src_name[src], s->seg++);
            s->f = fopen(path, "wb+");
            if (s->f) { wav_header(s->f, s->rate, s->ch, 0); s->frames = 0; LOGI("dsp-lle", "wav %s", path); }
        }
        if (s->f) {
            fwrite(pcm, 2 * s->ch, frames, s->f);
            s->frames += frames;
            if ((s->frames & 0x3FFF) < frames) wav_header(s->f, s->rate, s->ch, s->frames);   /* keep it readable */
        }
    }
    if (snd_opt && s->rate && (src == SRC_I2S2 || src == SRC_AFE_EPPA)) {
        static int started;
        if (!started) { started = 1; snd_start(); }
        /* own mixer source per output (snd.h): i2s2 and the AFE line can run at once.  i2s2 goes to the PASIC DAC
         * and its loudspeaker amp: the firmware sets the amp per sound (reg 0x50/0x53, the Ringtones / Java / media
         * player volume, dev/dsp_audio.c dsp_audio_amp_gain); the DSP itself plays at full scale.  When the amp is
         * not at a loudspeaker level (mute 0x39 / voiceband 0x99: key tones, AMR) i2s2 stays at unity as before;
         * the last level is held 0.2 s after the amp leaves it: this thread's output lags the ARM by a few ms to
         * tens of ms (bursts), and the tail of a quiet sound must not come out at unity.  Both outputs: x the Java trim. */
        unsigned gain = 32768;
        if (src == SRC_I2S2) {
            static unsigned held = 32768;
            static uint64_t held_ns;
            int g = dsp_audio_amp_gain(pmic_reg(0x50), pmic_reg(0x53));
            if (g >= 0) gain = held = (unsigned)g, held_ns = now;
            else if (held_ns && now - held_ns < 200000000ull) gain = held;
        }
        gain = dsp_audio_java_trim(gain);   /* Nokia volume keys while a Java application is in front */
        snd_push_ch(src == SRC_I2S2 ? SND_CH_MAIN : SND_CH_LLE2, pcm, (unsigned)frames, s->ch, s->rate, gain);
    }
}

static int i2s_src(const void *bus) { return (int)(uintptr_t)bus - 1; }
void i2s_tx_configure(I2STxBus *bus, const I2SFormat *f) { sink_format(i2s_src(bus), f->sample_rate_hz, f->channels); }
void i2s_tx_write(I2STxBus *bus, const int16_t *samples, size_t frames) { sink_write(i2s_src(bus), samples, frames); }
void i2s_rx_configure(I2SRxBus *bus, const I2SFormat *f) {}
void i2s_rx_read(I2SRxBus *bus, int16_t *samples, size_t frames)
{
    memset(samples, 0, frames * 2 * 2);   /* no microphone; at most stereo frames */
}
static int line_src(const void *bus) { return (int)(uintptr_t)bus - 1 + SRC_AFE_EP; }
void audio_line_start(AudioLineBus *bus, int port, const AudioLineFormat *f)
{ sink_format(line_src(bus), f->sample_rate_hz, f->channels); }
void audio_line_stop(AudioLineBus *bus, int port) {}
void audio_line_set_gain(AudioLineBus *bus, int port, int gain_mb) {}
void audio_line_write(AudioLineBus *bus, int port, const int16_t *frames, size_t count)
{ sink_write(line_src(bus), frames, count); }

/* ================================================================ runtime callbacks (DSP thread, lock held) */
static void cb_activity(void *o) { L.kicked = 1; }
static void cb_comm(void *o, uint16_t flags, bool set)
{
    if (set) L.comm_status |= flags;
    else { L.comm_status &= (uint16_t)~flags; L.comm_pending &= (uint16_t)~flags; }
    dsp_runtime_request_reschedule(L.rt);
    pthread_cond_broadcast(&L.done);
}
static int64_t cb_time(void *o) { return (int64_t)host_now_ns(); }
static uint32_t cb_ssc(void *o, uint32_t v) { return 0xFFFF; }

/* ================================================================ DSP thread */
static void lle_publish(void)
{
    uint16_t irqs = dsp_runtime_take_mcu_irqs(L.rt) & 0xF;
    (void)dsp_runtime_take_output_events(L.rt);
    if (irqs) {
        for (int i = 0; i < 4; i++) if (irqs & (1u << i)) L.irqs[i]++;
        __atomic_fetch_or(&L.irq_pend, irqs, __ATOMIC_SEQ_CST);
    }
}

/* one dsp_sync() of pmb887x-emu dsp.c on wall-clock time; lock held */
static void lle_sync_at(uint64_t now);

static void lle_sync_at(uint64_t now)
{
    uint64_t el = now > L.sync_ns ? now - L.sync_ns : 0;
    L.sync_ns = now;
    if (!L.running_clock) return;
    if (el > LLE_MAX_BACKLOG_NS) {
        L.dropped_ns += el - LLE_MAX_BACKLOG_NS; L.drops++;
        note_drop(now, el - LLE_MAX_BACKLOG_NS);
        if (L.drops < 200 && el > LLE_MAX_BACKLOG_NS + 5000000)
            LOGI("dsp-lle", "DSP thread away %.1f ms (DSP time dropped)", el / 1e6);
        el = LLE_MAX_BACKLOG_NS;
    }
    uint64_t scaled = el * L.clock_hz + L.rem;
    uint64_t c = scaled / 1000000000ull;
    L.rem = scaled % 1000000000ull;
    if (L.cycle_debt >= c) L.cycle_debt -= c;
    else { L.pending_cycles += c - L.cycle_debt; L.cycle_debt = 0; }
    uint64_t cap = (uint64_t)L.clock_hz / 1000u * (LLE_MAX_BACKLOG_NS / 1000000u);   /* 20 ms by default */
    if (L.pending_cycles > cap) {
        uint64_t d = (L.pending_cycles - cap) * 1000ull / (L.clock_hz / 1000000u);
        if (L.drops < 200 && d > 1000000)
            LOGI("dsp-lle", "DSP behind real time: %.1f ms dropped", d / 1e6);
        L.dropped_ns += d; L.drops++;
        note_drop(now, d);
        L.pending_cycles = cap;
    }
    L.syncs++;
    dsp_runtime_update_time(L.rt);

    /* an idle core takes the whole backlog at once (peripherals advance event by event, cheap); a running core
     * gets LLE_RUN_CYCLES so that thread F is not kept waiting for the lock */
    size_t chunk = dsp_runtime_is_idle(L.rt) ? (size_t)L.pending_cycles : LLE_RUN_CYCLES;
    size_t remaining = L.pending_cycles > chunk ? chunk : (size_t)L.pending_cycles;
    L.pending_cycles -= remaining;
    while (remaining && dsp_runtime_is_running(L.rt)) {
        /* mask ROM boot wait loop P:204D..2050 polls INT flag 0 (DE00 bit 0, MCU request 0): nothing to do until the MCU raises
         * it, so do not burn host CPU interpreting the spin (el71-native; the loop has no side effects) */
        uint32_t pc = dsp_runtime_get_pc(L.rt);
        if (pc >= 0x204D && pc <= 0x2050 && !(dsp_runtime_get_irq_flags(L.rt, 0) & 1)) {
            dsp_runtime_advance_idle(L.rt, remaining);
            L.cycles_idle += remaining;
            remaining = 0;
            break;
        }
        if (dsp_runtime_is_idle(L.rt)) {
            /* in LLE_RUN_CYCLES steps: the event horizon does not cover I2S TX / timer interrupts, and the core
             * must run soon after one (else the TX ring underruns -> zero gaps in the output) */
            static unsigned itick;
            uint64_t ti = (itick & 15) == 0 ? host_now_ns() : 0;
            size_t a = dsp_runtime_advance_idle_until_event(L.rt, remaining > LLE_RUN_CYCLES ? LLE_RUN_CYCLES : remaining);
            if ((itick++ & 15) == 0) L.idle_ns += (host_now_ns() - ti) * 16;
            L.cycles_idle += a;
            remaining -= a;
            continue;
        }
        bool deferred;
        /* el71-native: no clock_gettime around every chunk (a seccomp-filtered syscall: ~2 % of the DSP thread on
         * the phone); host time of the core is sampled on every 16th chunk and scaled */
        static unsigned tick;
        uint64_t tr = (tick & 15) == 0 ? host_now_ns() : 0;
        size_t ex = dsp_runtime_run(L.rt, remaining > LLE_RUN_CYCLES ? LLE_RUN_CYCLES : remaining, &deferred);
        L.cycles_run += ex;
        if ((tick++ & 15) == 0) L.run_ns += (host_now_ns() - tr) * 16;
        if (ex > remaining) { L.cycle_debt += ex - remaining; remaining = 0; }
        else remaining -= ex;
        if (ex == 0 && !deferred && dsp_runtime_is_idle(L.rt)) continue;
        if (ex == 0 || deferred) { L.pending_cycles += remaining; remaining = 0; break; }
        if (L.want) { L.pending_cycles += remaining; remaining = 0; break; }
    }
    dsp_runtime_advance_idle(L.rt, remaining);
    if (L.pending_cycles == 0 || dsp_runtime_is_idle(L.rt)) L.caught_up_ns = now;
    lle_publish();
    if (dsp_runtime_is_program_warming(L.rt) && dsp_runtime_is_idle(L.rt) && L.comm_status == 0)
        dsp_runtime_finish_program_warmup(L.rt);
}

static void *dsp_thread(void *arg)
{
    /* el71-native: the DSP has 20 ms audio deadlines; optionally give its thread another nice level (EL71_DSP_NICE; a better one than
     * the rest of the runner slowed the ARM side down in tests, so the default is 0) */
    {
        const char *n = getenv("EL71_DSP_NICE");
        int nice_level = n ? atoi(n) : 0;
        if (nice_level != 0 && setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), nice_level) != 0)
            LOGD("dsp-lle", "setpriority(%d) failed: %s", nice_level, strerror(errno));
        /* el71-native round 8 experiments: EL71_DSP_CPU=N pins the thread to core N, EL71_DSP_FIFO=P gives it
         * SCHED_FIFO priority P (both off by default) */
        const char *cpu = getenv("EL71_DSP_CPU");
        if (cpu && *cpu) {
            cpu_set_t set;
            CPU_ZERO(&set);
            CPU_SET(atoi(cpu), &set);
            int r = sched_setaffinity((pid_t)syscall(SYS_gettid), sizeof set, &set);
            LOGI("dsp-lle", "dsp thread pinned to cpu %d: %s", atoi(cpu), r ? strerror(errno) : "ok");
        }
        const char *fifo = getenv("EL71_DSP_FIFO");
        if (fifo && atoi(fifo) > 0) {
            struct sched_param sp = { .sched_priority = atoi(fifo) };
            int r = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
            LOGI("dsp-lle", "dsp thread SCHED_FIFO %d: %s", atoi(fifo), r ? strerror(r) : "ok");
        }
        const char *rep = getenv("EL71_DSP_REPORT_MS");
        if (rep && atoi(rep) >= 100) L.report_ns = (uint64_t)atoi(rep) * 1000000ull;
    }
    if (!L.report_ns) L.report_ns = 5000000000ull;
    pthread_mutex_lock(&L.lock);
    for (;;) {
        while (L.want) pthread_cond_wait(&L.fair, &L.lock);   /* let thread F in (it signals fair) */
        uint64_t t0 = host_now_ns();
        if (t0 - L.last_report_ns > L.report_ns) {     /* liveness report from the DSP thread (F may be stuck) */
            static uint64_t th0, pr0;
            struct timespec a, b;
            clock_gettime(CLOCK_THREAD_CPUTIME_ID, &a);
            clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &b);
            uint64_t th = (uint64_t)a.tv_sec * 1000000000ull + a.tv_nsec, pr = (uint64_t)b.tv_sec * 1000000000ull + b.tv_nsec;
            long rss_pages = 0;
            FILE *sf = fopen("/proc/self/statm", "r");
            if (sf) { long v; if (fscanf(sf, "%ld %ld", &v, &rss_pages) != 2) rss_pages = 0; fclose(sf); }
            L.thread_cpu_ns = th;
            if (L.last_report_ns) {
                static uint64_t drop0, drops0, adrop0, adrops0, run0;
                LOGI("dsp-lle", "cpu: dsp thread %.0f %%, process %.0f %% (of one core), RSS %ld kB; DSP behind: %llu drops, "
                     "%.0f ms dropped; audible: %llu gaps, %.0f ms; run %.1f M", (th - th0) * 100.0 / (t0 - L.last_report_ns),
                     (pr - pr0) * 100.0 / (t0 - L.last_report_ns), rss_pages * 4,
                     (unsigned long long)(L.drops - drops0), (L.dropped_ns - drop0) / 1e6,
                     (unsigned long long)(L.adrops - adrops0), (L.adrop_ns - adrop0) / 1e6, (L.cycles_run - run0) / 1e6);
                run0 = L.cycles_run;
                drop0 = L.dropped_ns; drops0 = L.drops; adrop0 = L.adrop_ns; adrops0 = L.adrops;
            }
            th0 = th; pr0 = pr;
            L.last_report_ns = t0;
            LOGI("dsp-lle", "dsp pc %05x %s, comm %04x/%04x, irq pend %x raised %llu, COM_STATUS reads %llu, "
                 "run %llu idle %llu, busy %.1f s, ARM pc %08x, want %d", dsp_runtime_get_pc(L.rt),
                 dsp_runtime_is_idle(L.rt) ? "idle" : "run", L.comm_status, L.comm_pending, L.irq_pend,
                 (unsigned long long)L.raised, (unsigned long long)L.status_reads,
                 (unsigned long long)L.cycles_run, (unsigned long long)L.cycles_idle, L.busy_ns / 1e9, bus_cur_pc, L.want);
            if (L.comm_status & L.comm_pending & 7) {   /* a handshake the DSP does not take: show why */
                char st[320];
                dsp_runtime_debug_state(L.rt, st, sizeof st);
                LOGI("dsp-lle", "stuck: %s", st);
                dsp_runtime_debug_trace(L.rt);
            }
        }
        /* el71-native: clock_gettime is a seccomp-filtered syscall here (no 32-bit vDSO): one per loop for the
         * sync, the busy time (statistics) sampled every 8th loop */
        lle_sync_at(t0);
        {
            static unsigned btick;
            if ((btick++ & 7) == 0) L.busy_ns += (host_now_ns() - t0) * 8;
        }
        if (L.want) continue;
        /* how long until there is something to do */
        uint64_t sleep_ns;
        if (!L.running_clock || !dsp_runtime_is_running(L.rt)) sleep_ns = 50 * 1000000ull;
        else if (L.pending_cycles > 0) sleep_ns = 0;
        else if (dsp_runtime_is_idle(L.rt) || (dsp_runtime_get_pc(L.rt) >= 0x204D && dsp_runtime_get_pc(L.rt) <= 0x2050)) {
            /* peripheral event horizon in DSP cycles -> ns */
            uint64_t c = dsp_runtime_cycles_until_event(L.rt);
            sleep_ns = c >= (uint64_t)L.clock_hz / 50 ? 20 * 1000000ull : c * 1000000000ull / L.clock_hz;
            if (sleep_ns < 100000) sleep_ns = 100000;
        } else sleep_ns = 200 * 1000;    /* running, caught up: next 0.2 ms slice */
        if (sleep_ns && !L.kicked) {
            struct timespec ts;
            clock_gettime(CLOCK_MONOTONIC, &ts);
            uint64_t t = (uint64_t)ts.tv_sec * 1000000000ull + ts.tv_nsec + sleep_ns;
            ts.tv_sec = t / 1000000000ull;
            ts.tv_nsec = t % 1000000000ull;
            L.sleeps++;
            pthread_cond_timedwait(&L.wake, &L.lock, &ts);
        }
        L.kicked = 0;
    }
    return NULL;
}

/* ================================================================ thread F side */
static void lock_f(void)
{
    __atomic_fetch_add(&L.want, 1, __ATOMIC_SEQ_CST);
    pthread_mutex_lock(&L.lock);
    __atomic_fetch_sub(&L.want, 1, __ATOMIC_SEQ_CST);
}
static void unlock_f(void)
{
    pthread_cond_broadcast(&L.fair);
    pthread_mutex_unlock(&L.lock);
}
static void kick_unlock(void)
{
    L.kicked = 1;
    dsp_runtime_wake(L.rt);
    pthread_cond_signal(&L.wake);
    unlock_f();
}

static void lle_raise_pending(void)
{
    if (L.tm && !htimer_active(L.tm)) htimer_periodic(L.tm, 1000000);   /* (re)armed from thread F */
    uint32_t p = __atomic_exchange_n(&L.irq_pend, 0, __ATOMIC_SEQ_CST);
    for (unsigned i = 0; i < 4; i++)
        if (p & (1u << i)) { scu_dsp_irq(i); L.raised++; LOGT("dsp-lle", "DSP->ARM irq %u", i); }
}
static void lle_tick(void *o) { lle_raise_pending(); }

static void lle_clock_update(void)
{
    uint32_t hz = pmod_clc_enabled(&L.clc) ? L.clock_hz : 0;
    bool run = hz != 0;
    if (run != L.running_clock) {
        L.running_clock = run;
        L.sync_ns = host_now_ns();
        L.pending_cycles = 0;
        dsp_runtime_set_clock_hz(L.rt, hz);
        LOGI("dsp-lle", "DSP clock %s (%u Hz)", run ? "on" : "off", hz);
    }
}

static void lle_reset_locked(void)
{
    dsp_runtime_reset(L.rt);
    L.comm_status = L.comm_pending = 0;
    L.pending_cycles = L.cycle_debt = L.rem = 0;
    L.sync_ns = host_now_ns();
    L.resets++;
}

uint32_t dsp_lle_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v = 0;
    lle_raise_pending();
    switch (a) {
    case DSP_CLC: v = pmod_clc_get(&L.clc); break;
    case DSP_ID: v = 0xF022C031; break;
    case DSP_COM_STATUS: {
        /* A flag the ARM set and the DSP has not taken yet: wait for the DSP (<= 20 ms, pmb887x-emu
         * dsp_wait_comm_clear).  The wait polls WITHOUT the lock (a cond wait would re-take the mutex outside the
         * want/fair handoff and starve behind a DSP thread that is behind real time). */
        /* the ARM sees the DSP as of "now" (pmb887x-emu syncs the DSP before every register access): let the DSP
         * thread catch up to the time of this read first (<= 5 ms) */
        uint64_t t_read = host_now_ns();
        if (L.running_clock && L.caught_up_ns < t_read) {
            L.catchup_waits++;
            L.kicked = 1;
            pthread_cond_signal(&L.wake);
            for (uint64_t dl = t_read + 5000000; L.caught_up_ns < t_read && host_now_ns() < dl;) {
                struct timespec ts = { 0, 50000 };
                nanosleep(&ts, NULL);
            }
        }
        lock_f();
        L.status_reads++;
        bool pend = (L.comm_status & L.comm_pending & 7) != 0;   /* boot / pipe 0..2 handshakes only; bits 3.. are
                                                                  * buffer flags the DSP clears when it consumes them */
        if (pend) {
            L.comm_waits++;
            L.kicked = 1;
            dsp_runtime_wake(L.rt);
            pthread_cond_signal(&L.wake);
        }
        unlock_f();
        if (pend) {
            uint64_t dl = host_now_ns() + LLE_COMM_WAIT_NS;
            for (;;) {
                if (!(__atomic_load_n(&L.comm_status, __ATOMIC_ACQUIRE) &
                      __atomic_load_n(&L.comm_pending, __ATOMIC_ACQUIRE) & 7)) break;
                if (!L.running_clock || host_now_ns() >= dl) { L.comm_timeouts++; break; }
                struct timespec ts = { 0, 100000 };
                nanosleep(&ts, NULL);
            }
        }
        lock_f();
        v = L.comm_status;
        if (log_once(0xD5B0000000ull | v)) LOGD("dsp-lle", "COM_STATUS -> %04x pc=%08x dsp pc %05x", v, bus_cur_pc,
                                              dsp_runtime_get_pc(L.rt));
        unlock_f();
        break;
    }
    case DSP_SEM_STATUS:
        lock_f();
        v = dsp_runtime_get_mcu_semaphores(L.rt);
        unlock_f();
        break;
    default: v = 0; break;
    }
    return pmod_rd_sub(v, off, size);
}

static int cmdlog_stack(int pipe, uint16_t cmd)
{
    static int mode = -1, only = -1;
    if (mode < 0) {
        const char *e = getenv("EL71_DSP_CMDLOG");
        mode = e ? atoi(e) : 0;
        const char *c = e ? strchr(e, ',') : NULL;
        only = c ? atoi(c + 1) : -1;
    }
    (void)pipe;
    return mode >= 2 && (only < 0 || only == (int)cmd);
}

void dsp_lle_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    uint32_t v = pmod_wr_sub(0, off, val, size);
    lle_raise_pending();
    lock_f();
    switch (a) {
    case DSP_CLC:
        pmod_clc_set(&L.clc, pmod_wr_sub(pmod_clc_get(&L.clc), off, val, size));
        lle_clock_update();
        break;
    case DSP_COM_SET:
        LOGD("dsp-lle", "COM_SET %04x (status %04x) shm[2..5] %04x %04x %04x %04x pc=%08x", v, L.comm_status,
             L.shm[2], L.shm[3], L.shm[4], L.shm[5], bus_cur_pc);
        {   /* debug (EL71_DSP_CMDLOG=1): pipe commands (word at F600100A / 1042 / 107A + 6 parameters) */
            static int cmdlog = -1;
            if (cmdlog < 0) cmdlog = getenv("EL71_DSP_CMDLOG") != NULL;
            static const unsigned pw[3] = { 0x0A / 2, 0x42 / 2, 0x7A / 2 };
            for (int p = 0; cmdlog && p < 3; p++)
                if (v & (1u << p)) {
                    const uint16_t *w = &L.shm[pw[p]];
                    LOGI("dsp-lle", "cmd pipe %d: %d par %04x %04x %04x %04x %04x %04x dsp pc %05x pc=%08x", p, (int16_t)w[0],
                         w[1], w[2], w[3], w[4], w[5], w[6], dsp_runtime_get_pc(L.rt), bus_cur_pc);
                    if (cmdlog_stack(p, w[0])) {   /* EL71_DSP_CMDLOG=2[,cmd]: code addresses on the guest stack */
                        extern uint32_t bus_cur_sp;
                        char st[600]; int n = 0;
                        st[0] = 0;
                        for (uint32_t a = bus_cur_sp, k = 0; k < 160 && n < 560; k++, a += 4) {
                            if (!mem_readable(a, 4)) break;
                            uint32_t v = *(volatile uint32_t *)(uintptr_t)a;
                            if (v >= 0xA0000000u && v < 0xA2000000u) n += snprintf(st + n, sizeof st - n, " %08x", v);
                        }
                        LOGI("dsp-lle", "  stack (sp %08x lr %08x):%s", bus_cur_sp, bus_cur_lr, st);
                    }
                }
        }
        {   /* debug (EL71_DSP_DUMP=PREFIX): DSP data RAM at the first COM_SET of every command burst */
            static uint64_t last_set_ns;
            static int ndump;
            const char *pre = getenv("EL71_DSP_DUMP");
            uint64_t now = host_now_ns();
            if (getenv("EL71_DSP_ZERO") && now - last_set_ns > 1000000000ull && ndump == atoi(getenv("EL71_DSP_ZERO_AT"))) {
                unsigned from, to;
                if (sscanf(getenv("EL71_DSP_ZERO"), "%x-%x", &from, &to) == 2) {
                    dsp_runtime_debug_fill_data(L.rt, from, to, 0);
                    LOGI("dsp-lle", "debug: zeroed DSP data %04x-%04x", from, to);
                }
            }
            if (getenv("EL71_DSP_PWLOG") && now - last_set_ns > 1000000000ull) {
                extern uint64_t dsp_program_writes;
                extern uint32_t dsp_program_write_min, dsp_program_write_max;
                LOGI("dsp-lle", "COM_SET %04x burst: PRAM writes so far %llu (%04x..%04x), program ctx %x", v,
                     (unsigned long long)dsp_program_writes, dsp_program_write_min, dsp_program_write_max,
                     dsp_runtime_get_pc(L.rt));
                dsp_program_write_min = 0xFFFFFFFFu; dsp_program_write_max = 0;
            }
            if (pre && now - last_set_ns > 1000000000ull && ndump < 20) {
                char path[512];
                snprintf(path, sizeof path, "%s.%02d.%04x.bin", pre, ndump++, v);
                dsp_runtime_debug_dump_data(L.rt, path, 0xD000);
                snprintf(path, sizeof path, "%s.%02d.%04x.prog.bin", pre, ndump - 1, v);
                dsp_runtime_debug_dump_program(L.rt, path);
                LOGI("dsp-lle", "dumped DSP data to %s", path);
            }
            last_set_ns = now;
        }
        dsp_runtime_set_comm(L.rt, (uint16_t)v);
        L.comm_status |= (uint16_t)v;
        L.comm_pending |= (uint16_t)v;
        break;
    case DSP_COM_CLEAR:
        dsp_runtime_clear_comm(L.rt, (uint16_t)v);
        L.comm_status &= (uint16_t)~v;
        L.comm_pending &= (uint16_t)~v;
        break;
    case DSP_SEM_SET: dsp_runtime_request_mcu_semaphores(L.rt, (uint16_t)v); break;
    case DSP_SEM_CLEAR: dsp_runtime_release_mcu_semaphores(L.rt, (uint16_t)v); break;
    default:
        if (log_once(0xD5A00000000ull | a)) LOGI("dsp-lle", "write of unknown DSP reg +%03x <- %x pc=%08x", a, val, bus_cur_pc);
        break;
    }
    kick_unlock();
}

static void lle_dsp_int(uint32_t bits)
{
    if (!L.on) return;
    lock_f();
    for (unsigned i = 0; i < 3; i++)
        if (bits & (1u << i)) { dsp_runtime_set_request(L.rt, i, true); L.requests[i]++; }
    LOGD("dsp-lle", "DSP_INT %x pc=%08x", bits, bus_cur_pc);
    kick_unlock();
}

static void (*prev_rst_hook)(uint32_t);
static uint32_t last_rst;
static void lle_rst_req(uint32_t v)
{
    if (prev_rst_hook) prev_rst_hook(v);
    if (!L.on) return;
    if ((v & SCU_RST_REQ_DSP) && !(last_rst & SCU_RST_REQ_DSP)) {
        lock_f();
        lle_reset_locked();
        LOGI("dsp-lle", "DSP reset (SCU_RST_REQ) pc=%08x", bus_cur_pc);
        kick_unlock();
    }
    last_rst = v;
}

/* ================================================================ init */
bool dsp_lle_enabled(void) { return dsp_mode_opt && !strcmp(dsp_mode_opt, "lle"); }

int dsp_lle_start(uint16_t *shm)
{
    if (L.on) return 0;
    const char *e = getenv("EL71_DSP_WAV");
    if (e && *e && !dsp_wav_opt) dsp_wav_opt = e;
    const char *mhz = getenv("EL71_DSP_MHZ");
    L.clock_hz = (mhz && atoi(mhz) > 0 ? (uint32_t)atoi(mhz) : 104) * 1000000u;
    L.ms_clock_hz = 104000000u;
    L.shm = shm;
    if (getenv("EL71_DSP_PROF")) teak_prof_cycles = calloc(0x40000, 4);
    if (getenv("EL71_DSP_BACKLOG_MS") && atoi(getenv("EL71_DSP_BACKLOG_MS")) >= 5)
        lle_backlog_ns = (uint64_t)atoi(getenv("EL71_DSP_BACKLOG_MS")) * 1000000ull;
    if (getenv("EL71_DSP_SLICE") && atoi(getenv("EL71_DSP_SLICE")) >= 256) {
        extern size_t dsp_slice_cap;
        dsp_slice_cap = (size_t)atoi(getenv("EL71_DSP_SLICE"));
    }
    if (getenv("EL71_DSP_BANK_LAZY")) {
        extern int dsp_bank_lazy;
        dsp_bank_lazy = atoi(getenv("EL71_DSP_BANK_LAZY")) != 0;
    }
    if (getenv("EL71_DSP_EVENTS_LAZY")) {
        extern int dsp_events_lazy;
        dsp_events_lazy = atoi(getenv("EL71_DSP_EVENTS_LAZY")) != 0;
    }
    if (getenv("EL71_DSP_I2S_BATCH")) {
        extern int dsp_i2s_batch;
        dsp_i2s_batch = atoi(getenv("EL71_DSP_I2S_BATCH")) != 0;
    }
    if (getenv("EL71_DSP_WATCH")) {
        extern uint32_t teak_watch_addr;
        teak_watch_addr = (uint32_t)strtoul(getenv("EL71_DSP_WATCH"), NULL, 16);
    }
    if (getenv("EL71_DSP_TRACE")) {
        extern uint32_t *teak_trace_ring, teak_trace_watch_pc;
        teak_trace_ring = calloc(64, 4);
        if (getenv("EL71_DSP_TRACE_PC")) teak_trace_watch_pc = (uint32_t)strtoul(getenv("EL71_DSP_TRACE_PC"), NULL, 16);
    }
    pthread_mutex_init(&L.lock, NULL);
    pthread_condattr_t ca;
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&L.wake, &ca);
    pthread_cond_init(&L.done, &ca);
    pthread_cond_init(&L.fair, &ca);
    pmod_clc_init(&L.clc);
    pmod_clc_set(&L.clc, MOD_CLC_DISR);

    const pmb887x_dsp_config_t *cfg = dsplle_pmb8876_config();
    size_t pw = (size_t)(dsplle_prom_0801_end - dsplle_prom_0801) / 2, dw = (size_t)(dsplle_drom_0801_end - dsplle_drom_0801) / 2;
    if (pw != 0x20000 || dw != 0x14000) die("dsp-lle: unexpected mask ROM size %zu/%zu words", pw, dw);
    dsp_ports_t ports = {
        .i2s = { { (I2STxBus *)(uintptr_t)(SRC_I2S1 + 1), (I2SRxBus *)(uintptr_t)1 },
                 { (I2STxBus *)(uintptr_t)(SRC_I2S2 + 1), (I2SRxBus *)(uintptr_t)2 } },
        .afe_ep = (AudioLineBus *)(uintptr_t)1,
        .afe_eppa = (AudioLineBus *)(uintptr_t)2,
    };
    static DebugChannel dbg = { "dsp" };
    L.rt = dsp_runtime_create(cfg, dsplle_prom_0801, dsplle_drom_0801, NULL, cb_activity, cb_comm, cb_time, cb_ssc,
                              &ports, &dbg);
    dsp_runtime_set_shared(L.rt, shm);
    dsp_runtime_set_ms_clock_hz(L.rt, L.ms_clock_hz);
    dsp_runtime_set_clock_divider(L.rt, 1);
    dsp_runtime_set_clock_hz(L.rt, 0);
    lle_reset_locked();

    scu_dsp_int_hook = lle_dsp_int;
    prev_rst_hook = scu_rst_req_hook;
    scu_rst_req_hook = lle_rst_req;
    L.tm = htimer_new("dsp-lle-irq", lle_tick, NULL);
    L.on = true;
    if (ipc_spawn("dsp", dsp_thread, NULL)) die("dsp-lle: cannot start the DSP thread");
    const char *jit = getenv("EL71_DSP_JIT");
    LOGI("dsp-lle", "DSP LLE: Teak %s, mask ROM 0801, %u MHz%s%s",
         jit && !strcmp(jit, "0") ? "interpreter" : jit && !strcmp(jit, "diff") ? "JIT diff (interpreter + JIT)" :
         "block JIT (EL71_DSP_JIT=0: interpreter)", L.clock_hz / 1000000,
         dsp_wav_opt ? ", wav prefix " : "", dsp_wav_opt ? dsp_wav_opt : "");
    return 0;
}

static void lle_fini(void)
{
    if (!L.on) return;
    for (int k = 0; k < 200 && pthread_mutex_trylock(&L.lock); k++) usleep(1000);
    for (int i = 0; i < SRC_N; i++) {
        if (L.audio_frames[i])
            LOGI("dsp-lle", "audio %s: %llu frames (%u Hz x%u)", src_name[i], (unsigned long long)L.audio_frames[i],
                 snk[i].rate, snk[i].ch);
        sink_close(&snk[i]);
    }
    LOGI("dsp-lle", "cycles run %llu idle %llu, syncs %llu sleeps %llu, busy %.2f s, resets %llu, pc %05x %s",
         (unsigned long long)L.cycles_run, (unsigned long long)L.cycles_idle, (unsigned long long)L.syncs,
         (unsigned long long)L.sleeps, L.busy_ns / 1e9, (unsigned long long)L.resets, dsp_runtime_get_pc(L.rt),
         dsp_runtime_is_running(L.rt) ? "running" : "HALTED");
    LOGI("dsp-lle", "requests ARM->DSP %llu/%llu/%llu, DSP->ARM irqs %llu/%llu/%llu/%llu, comm waits %llu (timeouts %llu), raised %llu, comm %04x/%04x",
         (unsigned long long)L.requests[0], (unsigned long long)L.requests[1], (unsigned long long)L.requests[2],
         (unsigned long long)L.irqs[0], (unsigned long long)L.irqs[1], (unsigned long long)L.irqs[2],
         (unsigned long long)L.irqs[3], (unsigned long long)L.comm_waits, (unsigned long long)L.comm_timeouts,
         (unsigned long long)L.raised, L.comm_status, L.comm_pending);
    LOGI("dsp-lle", "dsp thread CPU %.2f s (at the last report)", L.thread_cpu_ns / 1e9);
    LOGI("dsp-lle", "COM_STATUS reads %llu, catch-up waits %llu; host time: core %.2f s (%.1f M cycles/s), idle advance %.2f s",
         (unsigned long long)L.status_reads, (unsigned long long)L.catchup_waits, L.run_ns / 1e9,
         L.run_ns ? L.cycles_run * 1e3 / L.run_ns : 0.0, L.idle_ns / 1e9);
    if (teak_kernels_report) teak_kernels_report(kernel_line);
    {
        extern uint64_t teak_interrupts_taken[4] __attribute__((weak));
        if (teak_interrupts_taken)
            LOGI("dsp-lle", "DSP interrupts taken: int0 %llu int1 %llu int2 %llu", (unsigned long long)teak_interrupts_taken[0],
                 (unsigned long long)teak_interrupts_taken[1], (unsigned long long)teak_interrupts_taken[2]);
        extern uint64_t tj_entries_c __attribute__((weak));
        extern uint64_t tj_stop_why[6] __attribute__((weak));
        if (&tj_entries_c) LOGI("dsp-lle", "translated code entered from C: %llu; chains stopped by request %llu, interrupt %llu, "
                                "budget %llu, static link miss %llu, dynamic link miss %llu, other %llu",
                                (unsigned long long)tj_entries_c, (unsigned long long)tj_stop_why[0],
                                (unsigned long long)tj_stop_why[1], (unsigned long long)tj_stop_why[2],
                                (unsigned long long)tj_stop_why[3], (unsigned long long)tj_stop_why[4],
                                (unsigned long long)tj_stop_why[5]);
        extern uint64_t tj_stop_at[7] __attribute__((weak));
        extern uint64_t tj_link_why[3] __attribute__((weak));
        if (&tj_stop_at != NULL && &tj_link_why != NULL)
            LOGI("dsp-lle", "chain stop sites: request %llu, interrupt %llu, budget %llu, key change %llu, dynamic link %llu, "
                 "static link %llu, entry guard %llu; link requests: target not chainable %llu, context slot replaced %llu",
                 (unsigned long long)tj_stop_at[0], (unsigned long long)tj_stop_at[1], (unsigned long long)tj_stop_at[2],
                 (unsigned long long)tj_stop_at[3], (unsigned long long)tj_stop_at[4], (unsigned long long)tj_stop_at[5],
                 (unsigned long long)tj_stop_at[6], (unsigned long long)tj_link_why[0], (unsigned long long)tj_link_why[1]);
        extern uint32_t tj_stop_key[64] __attribute__((weak)), tj_stop_cnt[64] __attribute__((weak));
        if (&tj_stop_key != NULL)
            for (int k = 0; k < 12; k++) {
                int bi = -1;
                for (int i = 0; i < 64; i++)
                    if (tj_stop_cnt[i] && (bi < 0 || tj_stop_cnt[i] > tj_stop_cnt[bi]))
                        bi = i;
                if (bi < 0)
                    break;
                LOGI("dsp-lle", "chain stop at pc %04x lp %u kind %u (%s): %u", tj_stop_key[bi] & 0xFFFF, tj_stop_key[bi] >> 16 & 1,
                     (tj_stop_key[bi] >> 20) >= 8 ? (tj_stop_key[bi] >> 20) - 8 : 9,
                     (tj_stop_key[bi] >> 20) == 3 ? "key" : (tj_stop_key[bi] >> 20) == 4 ? "dynamic" :
                     (tj_stop_key[bi] >> 20) >= 8 ? "no tail (pc = block)" : "static", tj_stop_cnt[bi]);
                tj_stop_cnt[bi] = 0;
            }
    }
    {   /* slow-path data accesses of translated code: by page and by pc (statistics) */
        extern uint32_t teak_jit_slow_pg[2][256] __attribute__((weak));
        extern uint32_t teak_jit_slow_pc[2][1024] __attribute__((weak)), teak_jit_slow_pcv[2][1024] __attribute__((weak));
        if (&teak_jit_slow_pg != NULL)
            for (int w = 0; w < 2; w++) {
                char line[400]; int n = 0; uint64_t tot = 0;
                line[0] = 0;
                for (int i = 0; i < 256; i++) tot += teak_jit_slow_pg[w][i];
                for (int k = 0; k < 8 && n < 300; k++) {
                    int bi = -1;
                    for (int i = 0; i < 256; i++)
                        if (teak_jit_slow_pg[w][i] && (bi < 0 || teak_jit_slow_pg[w][i] > teak_jit_slow_pg[w][bi])) bi = i;
                    if (bi < 0) break;
                    n += snprintf(line + n, sizeof line - n, " %02x00:%u", bi, teak_jit_slow_pg[w][bi]);
                    teak_jit_slow_pg[w][bi] = 0;
                }
                LOGI("dsp-lle", "jit slow %s: %llu, pages%s", w ? "writes" : "reads", (unsigned long long)tot, line);
                n = 0; line[0] = 0;
                for (int k = 0; k < 12 && n < 330; k++) {
                    int bi = -1;
                    for (int i = 0; i < 1024; i++)
                        if (teak_jit_slow_pc[w][i] && (bi < 0 || teak_jit_slow_pc[w][i] > teak_jit_slow_pc[w][bi])) bi = i;
                    if (bi < 0) break;
                    n += snprintf(line + n, sizeof line - n, " %04x[%04x]:%u", teak_jit_slow_pcv[w][bi] & 0xFFFF,
                                  teak_jit_slow_pcv[w][bi] >> 16, teak_jit_slow_pc[w][bi]);
                    teak_jit_slow_pc[w][bi] = 0;
                }
                LOGI("dsp-lle", "jit slow %s by pc[last address]:%s", w ? "writes" : "reads", line);
            }
    }
    LOGI("dsp-lle", "behind real time: %llu drops %.0f ms; audible (stream playing, >= 1 ms): %llu gaps %.0f ms",
         (unsigned long long)L.drops, L.dropped_ns / 1e6, (unsigned long long)L.adrops, L.adrop_ns / 1e6);
    if (&teak_jit_mode != NULL && teak_jit_stats != NULL)
        LOGI("dsp-lle", "jit mode %d: blocks run %llu, translated %llu (fallback insns %llu), flushes %llu, bails %llu, "
             "build failures %llu, diff checks %llu, DIFF MISMATCHES %llu", teak_jit_mode,
             (unsigned long long)teak_jit_stats[0], (unsigned long long)teak_jit_stats[1],
             (unsigned long long)teak_jit_stats[7], (unsigned long long)teak_jit_stats[2],
             (unsigned long long)teak_jit_stats[3], (unsigned long long)teak_jit_stats[4],
             (unsigned long long)teak_jit_stats[5], (unsigned long long)teak_jit_stats[6]);
    {
        extern uint64_t dsp_slice_stats[5];
        LOGI("dsp-lle", "slices %llu, %.0f cycles each on average, %llu cut by a peripheral event; bank switches: "
             "program %llu, data %llu",
             (unsigned long long)dsp_slice_stats[0], dsp_slice_stats[0] ? (double)dsp_slice_stats[1] / dsp_slice_stats[0] : 0.0,
             (unsigned long long)dsp_slice_stats[2], (unsigned long long)dsp_slice_stats[3],
             (unsigned long long)dsp_slice_stats[4]);
    }
    {
        extern uint64_t teak_jit_rc_stats[8] __attribute__((weak));
        extern uint64_t teak_ic_invalidations __attribute__((weak));
        if (&teak_jit_rc_stats != NULL && &teak_ic_invalidations != NULL)
            teak_jit_rc_stats[5] = teak_ic_invalidations;
        if (&teak_jit_rc_stats != NULL)
            LOGI("dsp-lle", "jit register cache (static): loads forwarded %llu, dead stores %llu, write-backs %llu, "
                 "fails %llu; unlink passes %llu, program word invalidations %llu; products forwarded %llu (used %llu)",
                 (unsigned long long)teak_jit_rc_stats[0], (unsigned long long)teak_jit_rc_stats[1],
                 (unsigned long long)teak_jit_rc_stats[2], (unsigned long long)teak_jit_rc_stats[3],
                 (unsigned long long)teak_jit_rc_stats[4], (unsigned long long)teak_jit_rc_stats[5],
                 (unsigned long long)teak_jit_rc_stats[6], (unsigned long long)teak_jit_rc_stats[7]);
    }
    if (teak_jit_stats != NULL)
        LOGI("dsp-lle", "jit cache: stale drops %llu, hash conflicts %llu; blocks run inside bkrep %llu, rep %llu",
             (unsigned long long)teak_jit_stats[8], (unsigned long long)teak_jit_stats[9],
             (unsigned long long)teak_jit_stats[10], (unsigned long long)teak_jit_stats[11]);
    {
        extern uint64_t teak_jit_interp_blocks __attribute__((weak));
        extern uint32_t teak_jit_interp_pcs[1024] __attribute__((weak)), teak_jit_interp_hist[1024] __attribute__((weak));
        if (&teak_jit_interp_blocks != NULL && teak_jit_interp_blocks) {
            LOGI("dsp-lle", "jit: %llu blocks still interpreted", (unsigned long long)teak_jit_interp_blocks);
            for (int k = 0; k < 10; k++) {
                uint32_t best = 0; int bi = 0;
                for (int i = 0; i < 1024; i++) if (teak_jit_interp_hist[i] > best) { best = teak_jit_interp_hist[i]; bi = i; }
                if (!best) break;
                LOGI("dsp-lle", "jit interp block pc %04x simple %u kind %u: %u", teak_jit_interp_pcs[bi] & 0xFFFF,
                     teak_jit_interp_pcs[bi] >> 20 & 1, teak_jit_interp_pcs[bi] >> 24, best);
                teak_jit_interp_hist[bi] = 0;
            }
        }
    }
    {
        extern uint32_t teak_jit_fb_regs[2][64] __attribute__((weak));
        if (&teak_jit_fb_regs != NULL)
            for (int t = 0; t < 2; t++)
                for (int k = 0; k < 6; k++) {
                    uint32_t best = 0; int bi = 0;
                    for (int i = 0; i < 64; i++) if (teak_jit_fb_regs[t][i] > best) { best = teak_jit_fb_regs[t][i]; bi = i; }
                    if (!best) break;
                    LOGI("dsp-lle", "jit fallback %s register %d: %u", t ? "alb" : "mov #imm,", bi, best);
                    teak_jit_fb_regs[t][bi] = 0;
                }
    }
    if (teak_jit_fb_ops != NULL)
        for (int k = 0; k < 12; k++) {
            uint32_t best = 0; int bi = 0;
            for (int i = 0; i < 128; i++) if (teak_jit_fb_ops[i] > best) { best = teak_jit_fb_ops[i]; bi = i; }
            if (!best) break;
            LOGI("dsp-lle", "jit fallback op %3d: %u", bi, best);
            teak_jit_fb_ops[bi] = 0;
        }
    if (teak_prof_cycles) {
        uint64_t tot = 0;
        for (int i = 0; i < 0x40000; i++) tot += teak_prof_cycles[i];
        for (int k = 0; k < 40; k++) {
            uint32_t best = 0; int bi = 0;
            for (int i = 0; i < 0x40000; i++) if (teak_prof_cycles[i] > best) { best = teak_prof_cycles[i]; bi = i; }
            if (!best) break;
            LOGI("dsp-lle", "prof %05x %5.1f %% %u cycles", bi, best * 100.0 / tot, best);
            teak_prof_cycles[bi] = 0;
        }
        uint64_t ops = 0;
        for (int i = 0; i < 128 * 16; i++) ops += teak_prof_ops[i];
        LOGI("dsp-lle", "prof: %llu instructions in %llu blocks (%.1f per block)", (unsigned long long)ops,
             (unsigned long long)teak_prof_blocks, teak_prof_blocks ? (double)ops / teak_prof_blocks : 0.0);
        for (int k = 0; k < 50; k++) {
            uint32_t best = 0; int bi = 0;
            for (int i = 0; i < 128 * 16; i++) if (teak_prof_ops[i] > best) { best = teak_prof_ops[i]; bi = i; }
            if (!best) break;
            LOGI("dsp-lle", "prof op %3d.%-2d %5.1f %%", bi / 16, bi % 16, best * 100.0 / ops);
            teak_prof_ops[bi] = 0;
        }
    }
    /* the DSP thread keeps the lock-free audio files closed now; leave the lock held: we are exiting */
}

EL71_DEVICE(dsp_lle, .fini = lle_fini, .prio = 151);
