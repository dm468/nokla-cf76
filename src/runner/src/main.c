/* main.c — el71run: run EL71 sw45 firmware natively (DESIGN.md).
 * Keep this file small: modules register themselves (EL71_DEVICE, HLE_STUB, trap_register_*), main only wires
 * the core in order: log -> traps -> memory -> HLE slots -> devices -> frontends -> enter guest. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <getopt.h>
#include <signal.h>
#include <unistd.h>
#include <errno.h>
#include <stddef.h>
#include <sys/personality.h>
#include <sys/prctl.h>
#include <sys/syscall.h>
#include <linux/seccomp.h>
#include <linux/filter.h>
#include "el71.h"
#include "log.h"
#include "prof.h"
#include "mem.h"
#include "trap.h"
#include "hle.h"
#include "dev.h"
#include "ipc.h"
#include "flash.h"
#include "fb.h"
#include "evdev.h"
#include "hwlink.h"
#include "snd.h"
#include "baseband.h"
#include "fsimport.h"
#include "bootmode.h"
#include "sublcd.h"
#include "flashview.h"
#include "mmc.h"
#include "simcard.h"
#include "modem.h"
#include "rtpatch.h"
#include "crash.h"

static void usage(void)
{
    fprintf(stderr,
            "usage: el71run --image FILE [options]\n"
            "  --image FILE      flash image (el71-native.bin from tools/mkimage.py)\n"
            "  --hle FILE        HLE slot table (default: patches/hle.tsv if present)\n"
            "  --sites FILE      trap-site table patches.bin (default: next to the image)\n"
            "  --entry ADDR      guest entry (default A0090000)\n"
            "  --png DIR         dump frames (DIR/last.png); --png-all: every frame\n"
            "  --ipc [HOST:]PORT IpcProto server (elfloader3-linux GUI / tools/ipc-client.py)\n"
            "  --scn FILE        play a key/screenshot scenario (scn/*.scn), exit at its end\n"
            "  --headless        no local display backend\n"
            "  --fb[=DEV]        show the screen on a Linux framebuffer (default /dev/graphics/fb0; phone, see fb.h)\n"
            "  --fb-bl PATH      backlight file (default /sys/class/leds/lcd-backlight/brightness, '' = none)\n"
            "  --fb-bl-max N     backlight value at full firmware PWM level (default 210)\n"
            "  --fb-bl-min N     backlight floor (default 0: follow the firmware PMIC light registers)\n"
            "  --fb-hz N         max frame pushes per second (default 30; the panel takes ~16-17);  --fb-rot 0|180\n"
            "  --fb-pan          push frames with FBIOPAN_DISPLAY (old path, ~11 fps) instead of MSMFB_ATOMIC_COMMIT\n"
            "  --evdev           phone keys from /dev/input (grab keypad/pon/gpio_keys, hall flip -> slider; see evdev.h)\n"
            "  --evdev-emergency also exit on red END held 3 s or '*'+'#' held 1 s (debug; normal exit = EL71 switch-off)\n"
            "  --evdev-nograb    read the input devices without EVIOCGRAB (tests with sendevent)\n"
            "  --evdev-dir DIR   input device directory (default /dev/input)\n"
            "  --hw LIST         Nokia battery/charger/vibrator/flashlight <-> EL71 (sys,pct=N,chg=0|1,flash=PATH,noflash,dump; hwlink.h)\n"
            "  --snd SPEC        EL71 sound sink: alsa[:/dev/snd/pcmC0D0p] | wav:PATH | file:PATH (s16le 48k stereo) | null (default)\n"
            "  --dsp=stub|lle    DSP model: stub (default) or low-level Teak emulation on its own thread (dev/dsp_lle.c)\n"
            "  --mic SPEC        EL71 microphone (--dsp=lle): alsa[:/dev/snd/pcmC0D0c] | file:PATH (s16le 8 kHz) | none\n"
            "  --dsp-wav PREFIX  --dsp=lle: write the DSP audio outputs to PREFIX.<i2s2|afe_eppa|..>.<n>.wav\n"
            "  --import H=0:\\D[,exit] copy host dir/file H into the EL71 FS as 0:\\D through the firmware (repeatable;\n"
            "                    ',exit': quit when done; see src/fsimport.c)\n"
            "  --sim SPEC        virtual SIM card: off (default) | on | imsi=..,iccid=..,msisdn=..,spn=..,pin=..,file=PATH (simcard.h)\n"
            "  --modem SPEC      Nokia modem bridge (QMI): off (default) | on[,log] (modem.h; read-only status/events)\n"
            "  --cell SPEC       ignored (the old virtual cell was removed 2026-12-11; GSM = gsm/gsmhle.c, docs/GSM-HLE.md)\n"
            "  --log FILE        log file (default stderr)\n"
            "  --sexit=warn      continue after SExit (udf) instead of stopping\n"
            "  --seccomp         trap svc executed outside the runner (phone)\n"
            "  --top N           trap PC counters to dump at exit (default 50)\n"
            "  --prof[=HZ[:S]]   sample CPU time (SIGPROF, default 997 Hz; from S seconds on), top PCs at exit\n"
            "  --flash-work FILE working copy of the image the firmware writes (default IMAGE.work)\n"
            "  --flash-reset     recreate the working copy from the image (drops EEPROM/FFS writes)\n"
            "  --esn FILE        ESN/IMEI for the flash OTP (pmb887x-emu .esn; default IMAGE.esn, fwsrc)\n"
            "  --vtime           virtual time: advances with thread F CPU time, idle skips to the next deadline\n"
            "  --sync-irq-only   deliver IRQs only at safe points (no async SIGRTMIN entry; bisecting R1)\n"
            "  --bootmode[=PORT] flash mode (\"Режим прошивки\"): BROM serial boot + Chaos loader on tcp 127.0.0.1:PORT\n"
            "                    (default $EL71_CABLE or 2771) for siepatcher / V_Klay, on the working copy (bootmode.h)\n"
            "  --rtpatch-check LIST  dry run of the runtime patches ($EL71_PATCHES, rtpatch.h): LIST = comma-separated VKP\n"
            "                    names in $EL71_PATCHES/vkp or '-' (= enabled.txt); status lines on stdout, nothing written\n"
            "  --mmc FILE        memory card 4:\\ = raw disk image FILE (MBR + FAT16/FAT32, <= 32 GB; > 2 GB = SDHC; see mmc.h)\n"
            "                    or a raw block device (the Nokia's microSD /dev/block/mmcblk1, unmounted)\n"
            "  --mmc-format MB   with --mmc: create FILE as an empty formatted card of MB megabytes and exit\n"
            "                    (FAT16 up to 2048 MB; FAT32 above, sparse file)\n"
            "                    (refuses an existing file; --mmc-format MB,force overwrites)\n"
            "  --crash-screen[=S] on a firmware crash: report + screen with Restart (exit 75) / Exit; Exit after S s\n"
            "                    without a key (default 60; crash.h; env EL71_CRASH_SCREEN=S, EL71_HANG_S, EL71_CRASH_TEST)\n"
            "  -v / -vv          debug / trace logging\n"
            "  --list-devices    print registered devices and exit\n");
    exit(1);
}

static void exit_stats(void)
{
    pc_counters_dump(g_opts.top_n);
    mmio_dump_stats(LOG_INFO);
    hle_dump_counts(LOG_INFO);
    if (g_opts.seccomp) LOGI("main", "seccomp: %u guest svc trapped", trap_sys_count);
}

static void on_term(int sig)
{
    LOGW("main", "signal %d: stopping", sig);
    runner_exit(128 + sig);
}

int main(int argc, char **argv)
{
    static const struct option lo[] = {
        { "image", 1, 0, 'i' }, { "hle", 1, 0, 'H' }, { "entry", 1, 0, 'e' }, { "png", 1, 0, 'p' },
        { "png-all", 0, 0, 'A' }, { "ipc", 1, 0, 'c' }, { "headless", 0, 0, 'h' }, { "log", 1, 0, 'l' },
        { "sexit", 1, 0, 's' }, { "seccomp", 0, 0, 'S' }, { "top", 1, 0, 't' }, { "list-devices", 0, 0, 'L' },
        { "sites", 1, 0, 'T' }, { "help", 0, 0, '?' },
        { "flash-work", 1, 0, 'W' }, { "flash-reset", 0, 0, 'R' }, { "esn", 1, 0, 'E' },
        { "vtime", 0, 0, 'V' }, { "sync-irq-only", 0, 0, 'Y' }, { "scn", 1, 0, 'n' }, { "prof", 2, 0, 'P' },
        { "fb", 2, 0, 'F' }, { "fb-bl", 1, 0, 'B' }, { "fb-bl-max", 1, 0, 'M' }, { "fb-hz", 1, 0, 'Z' }, { "fb-bl-min", 1, 0, 'N' },
        { "fb-rot", 1, 0, 'O' }, { "fb-pan", 0, 0, 0x1701 }, { "evdev", 0, 0, 'K' }, { "evdev-nograb", 0, 0, 'G' }, { "evdev-dir", 1, 0, 'D' },
        { "evdev-emergency", 0, 0, 'X' },
        { "hw", 1, 0, 0x1001 },
        { "snd", 1, 0, 0x1201 },
        { "mic", 1, 0, 0x1403 }, { "dsp", 1, 0, 0x1401 }, { "dsp-wav", 1, 0, 0x1402 },
        { "import", 1, 0, 0x1301 },
        { "bootmode", 2, 0, 0x1501 },
        { "mmc", 1, 0, 0x1601 }, { "mmc-format", 1, 0, 0x1602 },
        { "rtpatch-check", 1, 0, 0x1901 },
        { "crash-screen", 2, 0, 0x1A01 },
        { "sim", 1, 0, 0x1801 }, { "modem", 1, 0, 0x1802 }, { "cell", 1, 0, 0x1803 },
        { 0, 0, 0, 0 },
    };
    int verbose = 0, list = 0, c, prof_hz = 0, prof_start_s = 0;
    const char *sites_path = NULL, *mmc_fmt = NULL, *sim_opt = NULL, *rtp_check_list = NULL;
    while ((c = getopt_long(argc, argv, "v", lo, NULL)) != -1) {
        switch (c) {
        case 'i': g_opts.image = optarg; break;
        case 'H': g_opts.hle_tsv = optarg; break;
        case 'e': g_opts.entry = strtoul(optarg, NULL, 16); break;
        case 'p': g_opts.png_dir = optarg; break;
        case 'A': ipc_png_all = 1; break;
        case 'c': g_opts.ipc_addr = optarg; break;
        case 'h': g_opts.headless = 1; break;
        case 'l': g_opts.log_path = optarg; break;
        case 's': g_opts.sexit_warn = !strcmp(optarg, "warn"); break;
        case 'S': g_opts.seccomp = 1; break;
        case 't': g_opts.top_n = atoi(optarg); break;
        case 'L': list = 1; break;
        case 'T': sites_path = optarg; break;
        case 'v': verbose++; break;
        case 'W': flash_opt_work = optarg; break;
        case 'R': flash_opt_reset = 1; break;
        case 'E': flash_opt_esn = optarg; break;
        case 'V': g_opts.vtime = 1; break;
        case 'Y': g_opts.sync_irq_only = 1; break;
        case 'n': ipc_scn_path = optarg; break;
        case 'P': prof_hz = optarg ? atoi(optarg) : 997; prof_start_s = optarg && strchr(optarg, ':') ? atoi(strchr(optarg, ':') + 1) : 0; break;
        case 'F': fb_opt_dev = optarg ? optarg : "/dev/graphics/fb0"; break;
        case 'B': fb_opt_bl = optarg; break;
        case 'M': fb_opt_bl_max = atoi(optarg); break;
        case 'N': fb_opt_bl_min = atoi(optarg); break;
        case 'Z': fb_opt_hz = atoi(optarg); break;
        case 'O': fb_opt_rot = atoi(optarg); break;
        case 0x1701: fb_opt_pan = 1; break;
        case 'K': evdev_opt = 1; break;
        case 'G': evdev_opt = 1; evdev_opt_nograb = 1; break;
        case 'D': evdev_opt_dir = optarg; break;
        case 'X': evdev_opt = 1; evdev_opt_emergency = 1; break;
        case 0x1001: hwlink_opt = optarg; break;
        case 0x1201: snd_opt = optarg; break;
        case 0x1401: dsp_mode_opt = optarg; break;
        case 0x1402: dsp_wav_opt = optarg; break;
        case 0x1403: mic_opt = optarg; break;
        case 0x1301: fsimport_add(optarg); break;
        case 0x1501: bootmode_opt = optarg ? optarg : ""; break;
        case 0x1601: mmc_opt_path = optarg; break;
        case 0x1602: mmc_fmt = optarg; break;
        case 0x1801: sim_opt = optarg; break;
        case 0x1901: rtp_check_list = optarg; break;
        case 0x1A01: crash_opt_screen = optarg ? atoi(optarg) : 60; if (crash_opt_screen <= 0) crash_opt_screen = 0; break;
        case 0x1802: modem_opt = optarg; break;
        case 0x1803: LOGW("main", "--cell %s ignored: the virtual cell was removed (GSM runs at the RR SAP, docs/GSM-HLE.md)", optarg); break;
        default: usage();
        }
    }
    g_opts.ptimer = 1;
    log_level = LOG_INFO + verbose;
    log_init(g_opts.log_path);
    if (simcard_configure(sim_opt) < 0) usage();
    if (mmc_fmt) {                                   /* card image tool mode: no firmware */
        if (!mmc_opt_path) usage();
        int rc = mmc_format(mmc_opt_path, (unsigned)atoi(mmc_fmt), strstr(mmc_fmt, "force") != NULL);
        log_flush();
        return rc ? 1 : 0;
    }
    if (!g_opts.image && !list) usage();
    if (rtp_check_list) {                            /* app: dry run of the runtime patches, nothing written */
        static char wdef[1024], pdef[1024];
        snprintf(wdef, sizeof wdef, "%s.work", g_opts.image);
        const char *sl = strrchr(g_opts.image, '/');
        snprintf(pdef, sizeof pdef, "%.*spatches.bin", sl ? (int)(sl - g_opts.image + 1) : 0, g_opts.image);
        int rc = rtp_check(flash_opt_work ? flash_opt_work : wdef, sites_path ? sites_path : pdef, g_opts.image,
                           rtp_check_list);
        log_flush();
        return rc;
    }
    mic_init();
    personality(ADDR_NO_RANDOMIZE);   /* repeatable layout for children; our own layout is checked below */
    signal(SIGINT, on_term);
    signal(SIGTERM, on_term);

    trap_init();
    if (!sites_path && g_opts.image) {               /* default: patches.bin next to the image */
        static char def[1024];
        const char *sl = strrchr(g_opts.image, '/');
        snprintf(def, sizeof def, "%.*spatches.bin", sl ? (int)(sl - g_opts.image + 1) : 0, g_opts.image);
        if (access(def, R_OK) == 0) sites_path = def;
    }
    const char *work = g_opts.image && !list ? flash_prepare_image(g_opts.image) : g_opts.image;
    if (bootmode_opt && g_opts.image && !list) {
        rtp_startup(flash_work_path(), sites_path, g_opts.image, false);   /* V_Klay sees the image without them */
        bootmode_run(work, sites_path);              /* flash mode: never returns */
    }
    if (g_opts.image && !list) fv_startup(flash_work_path(), sites_path);   /* check code written by the flash mode */
    if (g_opts.image && !list) rtp_startup(flash_work_path(), sites_path, g_opts.image, true);   /* app «Патчи» */
    mem_init(work);                                  /* maps the working copy */
    hle_init();
    if (g_opts.hle_tsv) {
        if (hle_load_tsv(g_opts.hle_tsv) < 0) die("cannot read %s", g_opts.hle_tsv);
    } else if (access("patches/hle.tsv", R_OK) == 0) hle_load_tsv("patches/hle.tsv");
    else LOGW("main", "no HLE table (--hle): image HLE entries will stop at the first call");
    if (sites_path) { if (trap_load_sites(sites_path) < 0) die("cannot load trap sites %s", sites_path); }
    if (g_opts.image && !list) { fv_register_sites(); rtp_register_sites(); }
    else LOGW("main", "no trap-site table (--sites patches.bin): udf sites are reported by imm only");
    fb_init();          /* before the devices: opening fb0 powers the panel on (~160 ms + first PAN ~85 ms) */
    dev_init_all();
    if (list) { dev_list(LOG_INFO); return 0; }
    ipc_init(g_opts.png_dir, g_opts.ipc_addr);
    evdev_init();       /* after ipc_init (SIGUSR2 exit path); sets the slider pin from the flip state */
    if (fb_opt_dev) sublcd_init();   /* Nokia outer display: EL71 screen / status screen (EL71 mode only; EL71_SUBLCD) */
    at_exit_hook(dev_fini_all);
    at_exit_hook(exit_stats);
    if (log_level >= LOG_DBG) mem_dump_maps(LOG_DBG);

    if (!mem_readable(g_opts.entry & ~1u, 4)) die("entry %08x is not mapped", g_opts.entry);
    if (g_opts.seccomp) trap_install_seccomp();
    if (prof_hz) prof_start((unsigned)prof_hz, (unsigned)prof_start_s);
    crash_init();       /* after seccomp is fine (no guest-range syscalls); before the guest: crash screen, hang watchdog */

    cpu_regs_t r;
    memset(&r, 0, sizeof r);
    r.r[13] = 0x00083A4C;          /* top of the mode-stack area; reset code sets its own sp anyway */
    r.r[15] = g_opts.entry & ~1u;
    r.cpsr = (g_opts.entry & 1) ? CPSR_T : 0;
    LOGI("main", "entering guest at %08x", g_opts.entry);
    log_flush();
    hle_enter_guest(&r);
}
