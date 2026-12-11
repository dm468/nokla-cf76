/* tests/test_ovl.c — the game overlay services (dev/rsvc_ovl.c, rsvc 0x700): Xbox-button trigger through the input
 * queue (never the keypad model), frozen frame, grab, screenshot PNG (decoded with rsvc_inflate and compared),
 * FRAME dimming, master volume steps, screen recording (AVI structure, MJPEG frames, sound track length,
 * free-space refusal), files straight onto 4:\\ in Linux file mode (Pictures, Videos) or the Nokia folder, retired
 * ops, PAD_PAIR without a pad, the JPEG encoder's tables.  `make test TESTS=ovl` */
#define _GNU_SOURCE
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "test.h"
#include "display.h"
#include "input.h"
#include "jpeg_enc.h"
#include "rsvc.h"
#include "mmc_fs.h"

#define REQ  0xA8C00000u
#define BUF  0xA8C10000u               /* 512 KB */
#define P(a) ((void *)(uintptr_t)(a))

static int32_t call(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3)
{
    cpu_regs_t r;
    memset(&r, 0, sizeof r);
    r.r[0] = op, r.r[1] = a1, r.r[2] = a2, r.r[3] = a3;
    rsvc_call(&r);
    return (int32_t)r.r[0];
}

static void sleep_ms(unsigned ms)
{
    struct timespec t0, t;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    do { usleep(1000); clock_gettime(CLOCK_MONOTONIC, &t); }
    while ((uint64_t)((t.tv_sec - t0.tv_sec) * 1000ll + (t.tv_nsec - t0.tv_nsec) / 1000000) < ms);
}

static char tmpdir[128];
static void setup_dir(void)
{
    snprintf(tmpdir, sizeof tmpdir, "/tmp/el71test-ovl-%d", (int)getpid());
    mkdir(tmpdir, 0700);
    setenv("EL71_OVL_DIR", tmpdir, 1);
}
static void cleanup_dir(void)
{
    char cmd[200];
    snprintf(cmd, sizeof cmd, "rm -rf %s", tmpdir);
    if (system(cmd)) { }
}

static uint8_t *read_file(const char *path, size_t *n)
{
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long l = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *b = malloc((size_t)l + 1);
    if (fread(b, 1, (size_t)l, f) != (size_t)l) { free(b); fclose(f); return NULL; }
    fclose(f);
    *n = (size_t)l;
    return b;
}
static uint32_t be(const uint8_t *p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }
static uint32_t le(const uint8_t *p) { return (uint32_t)p[3] << 24 | p[2] << 16 | p[1] << 8 | p[0]; }

static int sink_hits, sink_last;
static void spy_sink(int code, int down) { (void)down; sink_hits++; sink_last = code; }
void keypad_attach(void);

static void paint(uint16_t seed)
{
    display_t *d = display_get();
    for (int y = 0; y < LCD_H; y++)
        for (int x = 0; x < LCD_W; x++) d->pix[y * d->stride + x] = (uint16_t)(x * 31 + y * 7 + seed);
    display_mark_dirty(0, 0, LCD_W, LCD_H);
    display_frame_done();
}

TEST(ovl_trigger_grab_frame)
{
    rsvc_ovl_test_reset();
    rsvc_info_t *inf = P(REQ);
    memset(inf, 0, sizeof *inf);
    inf->size = sizeof *inf;
    call(RSVC_PROBE, REQ, 0, 0);
    CHECK(inf->features & RSVC_F_OVL);
    CHECK_EQ(key_from_name("XBOX"), EKEY_XBOX);

    /* the pseudo key never reaches the keypad model; other keys do */
    key_sink_fn saved = NULL;
    (void)saved;
    input_set_sink(spy_sink);
    sink_hits = 0;
    paint(1);
    key_event(EKEY_XBOX, 1); key_event(EKEY_XBOX, 0);
    input_poll();
    CHECK_EQ(sink_hits, 0);
    CHECK_EQ(call(RSVC_OVL_POLL, 0, 0, 0), 0);              /* no daemon polled yet at the press: not counted */
    key_event(EKEY_XBOX, 1); key_event(EKEY_XBOX, 0); key_event(EKEY_5, 1);
    input_poll();
    CHECK_EQ(sink_hits, 1);
    CHECK_EQ(sink_last, EKEY_5);
    paint(2);                                               /* after the press: the frozen frame is the old one */
    CHECK_EQ(call(RSVC_OVL_POLL, 0, 0, 0), 1);
    CHECK_EQ(call(RSVC_OVL_POLL, 0, 0, 0), 0);
    keypad_attach();                                        /* the keypad model as sink again */

    /* FRAME: the frame of the press (seed 1), plain and dimmed */
    uint16_t *f = P(BUF);
    CHECK_EQ(call(RSVC_OVL_FRAME, BUF, 0, 0), 0);
    int bad = 0;
    for (int y = 0; y < LCD_H; y++)
        for (int x = 0; x < LCD_W; x++) if (f[y * LCD_W + x] != (uint16_t)(x * 31 + y * 7 + 1)) bad++;
    CHECK_EQ(bad, 0);
    CHECK_EQ(call(RSVC_OVL_FRAME, BUF, RSVC_OVLF_DIM, 0), 0);
    CHECK_EQ(f[5], (uint16_t)(((5 * 31 + 1) >> 1) & 0x7BEF));
    CHECK_EQ(call(RSVC_OVL_FRAME, BUF, 2, 0), -RSVC_EINVAL);
    CHECK_EQ(call(RSVC_OVL_FRAME, 0x1000, 0, 0), -RSVC_EFAULT);

    /* grab: a press while open closes (the frozen frame stays) */
    CHECK_EQ(call(RSVC_OVL_GRAB, 1, 0, 0), 0);
    CHECK(rsvc_ovl_grabbed());
    paint(3);
    key_event(EKEY_XBOX, 1);
    input_poll();
    CHECK_EQ(call(RSVC_OVL_POLL, 0, 0, 0), 1);
    CHECK_EQ(call(RSVC_OVL_FRAME, BUF, 0, 0), 0);
    CHECK_EQ(f[0], 1);
    CHECK_EQ(call(RSVC_OVL_GRAB, 0, 0, 0), 0);
    CHECK(!rsvc_ovl_grabbed());

    /* INFO */
    rsvc_ovl_info_t *in = P(REQ);
    memset(in, 0, sizeof *in);
    in->size = sizeof *in;
    CHECK_EQ(call(RSVC_OVL_INFO, REQ, 0, 0), 0);
    CHECK_EQ(in->presses, 3);
    CHECK_EQ(in->rec, RSVC_REC_OFF);
    CHECK(in->host_mem_kb > 0);
    CHECK_EQ(in->volume_db, 0);
    CHECK_EQ(call(0x7FFu, 0, 0, 0), -RSVC_ENOSYS);
}

/* the Nokia Menu key (EKEY_MENU_OVL): the overlay trigger while a daemon polls, else the EL71 left soft key */
TEST(ovl_menu_key)
{
    rsvc_ovl_test_reset();
    rsvc_info_t *inf = P(REQ);
    memset(inf, 0, sizeof *inf);
    inf->size = sizeof *inf;
    call(RSVC_PROBE, REQ, 0, 0);
    CHECK_EQ(key_from_name("MENU"), EKEY_MENU_OVL);
    input_set_sink(spy_sink);
    sink_hits = 0;
    paint(21);
    /* no daemon polled: the left soft key, down and up */
    key_event(EKEY_MENU_OVL, 1); key_event(EKEY_MENU_OVL, 0);
    input_poll();
    CHECK_EQ(sink_hits, 2);
    CHECK_EQ(sink_last, EKEY_SOFT_LEFT);
    CHECK_EQ(call(RSVC_OVL_POLL, 0, 0, 0), 0);              /* the press was not counted for the overlay */
    /* daemon polling: open (counted; press and release never reach the keypad) */
    sink_hits = 0;
    key_event(EKEY_MENU_OVL, 1);
    input_poll();
    CHECK_EQ(call(RSVC_OVL_POLL, 0, 0, 0), 1);
    CHECK_EQ(call(RSVC_OVL_GRAB, 1, 0, 0), 0);
    key_event(EKEY_MENU_OVL, 0);
    input_poll();
    CHECK_EQ(sink_hits, 0);
    /* while open: Menu again = close */
    key_event(EKEY_MENU_OVL, 1); key_event(EKEY_MENU_OVL, 0);
    input_poll();
    CHECK_EQ(sink_hits, 0);
    CHECK_EQ(call(RSVC_OVL_POLL, 0, 0, 0), 1);
    CHECK_EQ(call(RSVC_OVL_GRAB, 0, 0, 0), 0);
    /* a stray release without its press: dropped */
    key_event(EKEY_MENU_OVL, 0);
    input_poll();
    CHECK_EQ(sink_hits, 0);
    keypad_attach();
}

TEST(ovl_volume)
{
    rsvc_ovl_test_reset();
    CHECK_EQ(call(RSVC_OVL_VOLUME, 0, 0, 0), 0);
    CHECK_EQ(call(RSVC_OVL_VOLUME, 1, 0, 0), 0);            /* never above full */
    CHECK_EQ(call(RSVC_OVL_VOLUME, (uint32_t)-1, 0, 0), -3);
    CHECK_EQ(call(RSVC_OVL_VOLUME, (uint32_t)-14, 0, 0), -45);
    CHECK_EQ(call(RSVC_OVL_VOLUME, (uint32_t)-1, 0, 0), -99);
    CHECK_EQ(call(RSVC_OVL_VOLUME, (uint32_t)-1, 0, 0), -99);
    CHECK_EQ(call(RSVC_OVL_VOLUME, 1, 0, 0), -45);
    CHECK_EQ(call(RSVC_OVL_VOLUME, 100, 0, 0), 0);
}

/* PNG: one IDAT with a zlib stream -> RGB8 rows with filter 0 */
static int png_check(const uint8_t *b, size_t n, const uint16_t *want)
{
    static const uint8_t sig[8] = { 0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n' };
    if (n < 33 || memcmp(b, sig, 8) || memcmp(b + 12, "IHDR", 4)) return 1;
    if (be(b + 16) != LCD_W || be(b + 20) != LCD_H) return 2;
    size_t p = 33;
    if (memcmp(b + p + 4, "IDAT", 4)) return 3;
    uint32_t zl = be(b + p);
    static uint8_t raw[(1 + LCD_W * 3) * LCD_H];
    uint32_t out_len = 0, used = 0;
    if (rsvc_inflate(b + p + 8, zl, raw, sizeof raw, RSVC_INFLATE_ZLIB, &out_len, &used) || out_len != sizeof raw) return 4;
    for (int y = 0; y < LCD_H; y++) {
        const uint8_t *r = raw + y * (1 + LCD_W * 3);
        if (r[0]) return 5;
        for (int x = 0; x < LCD_W; x++) {
            uint16_t v = want[y * LCD_W + x];
            if (r[1 + 3 * x] >> 3 != v >> 11 || r[2 + 3 * x] >> 2 != ((v >> 5) & 63) || r[3 + 3 * x] >> 3 != (v & 31)) return 6;
        }
    }
    return 0;
}

TEST(ovl_screenshot)
{
    rsvc_ovl_test_reset();
    setup_dir();
    CHECK_EQ(call(0x703, BUF, 100, 0), -RSVC_ENOSYS);            /* retired: SHOT_READ */
    for (uint32_t op = 0x708; op <= 0x70B; op++) CHECK_EQ(call(op, 0, 0, 0), -RSVC_ENOSYS);   /* PEND*, CARD_WRITE */
    CHECK_EQ(call(RSVC_OVL_POLL, 0, 0, 0), 0);
    paint(11);
    key_event(EKEY_XBOX, 1);
    input_poll();
    CHECK_EQ(call(RSVC_OVL_POLL, 0, 0, 0), 1);
    paint(12);                                              /* the overlay drew: not in the frozen shot */
    rsvc_ovl_file_t *fi = P(REQ);
    memset(fi, 0, sizeof *fi);
    fi->size = sizeof *fi;
    CHECK_EQ(call(RSVC_OVL_SHOT, REQ, RSVC_SHOT_FROZEN, 0), 0);
    CHECK(!strncmp(fi->name, "EL71_", 5));
    CHECK(strstr(fi->name, ".png") != NULL);
    CHECK(!strcmp(fi->dir, tmpdir));
    char path[300];
    snprintf(path, sizeof path, "%s/Screenshots/%s", tmpdir, fi->name);
    size_t n = 0;
    uint8_t *b = read_file(path, &n);
    CHECK(b != NULL);
    CHECK_EQ(n, fi->bytes);
    static uint16_t want[LCD_W * LCD_H];
    for (int y = 0; y < LCD_H; y++) for (int x = 0; x < LCD_W; x++) want[y * LCD_W + x] = (uint16_t)(x * 31 + y * 7 + 11);
    CHECK_EQ(b ? png_check(b, n, want) : -1, 0);
    free(b);
    /* the current frame; a second shot in the same second gets another name */
    char first[48];
    snprintf(first, sizeof first, "%s", fi->name);
    CHECK_EQ(call(RSVC_OVL_SHOT, REQ, RSVC_SHOT_NOW, 0), 0);
    CHECK(strcmp(first, fi->name) != 0);
    snprintf(path, sizeof path, "%s/Screenshots/%s", tmpdir, fi->name);
    b = read_file(path, &n);
    for (int y = 0; y < LCD_H; y++) for (int x = 0; x < LCD_W; x++) want[y * LCD_W + x] = (uint16_t)(x * 31 + y * 7 + 12);
    CHECK_EQ(b ? png_check(b, n, want) : -1, 0);
    free(b);
    {                                                       /* no card in Linux file mode: the Nokia folder */
        rsvc_ovl_info_t *in = P(REQ + 0x400);
        memset(in, 0, sizeof *in);
        in->size = sizeof *in;
        CHECK_EQ(call(RSVC_OVL_INFO, REQ + 0x400, 0, 0), 0);
        CHECK_EQ(in->size, sizeof *in);
        CHECK_EQ(in->files_to, RSVC_FILES_HOST);
        CHECK(in->disk_free_mb > 0);
        CHECK(in->battery >= -1 && in->battery <= 100);
        CHECK_EQ(in->retired0[0], 0);
        CHECK_EQ(in->pad_pair_s, 0);
        CHECK_EQ(in->ext_size_kb, 0);                       /* no ext heap in the tests */
        CHECK_EQ(in->ext_free_kb, 0);
        CHECK_EQ(call(RSVC_OVL_PAD_PAIR, 60, 0, 0), -RSVC_ENODEV);   /* no gamepad support in the tests */
        CHECK_EQ(call(RSVC_OVL_PAD_PAIR, RSVC_PAIR_FORGET, 0, 0), -RSVC_ENODEV);
        /* an older ELF's smaller struct: nothing written past its size */
        memset(in, 0xEE, sizeof *in);
        in->size = 19 * 4;
        CHECK_EQ(call(RSVC_OVL_INFO, REQ + 0x400, 0, 0), 0);
        CHECK_EQ(in->files_to, 0xEEEEEEEEu);
    }
    CHECK_EQ(call(RSVC_OVL_SHOT, REQ, 7, 0), -RSVC_EINVAL);
    CHECK_EQ(call(RSVC_OVL_SHOT, 0x1000, RSVC_SHOT_NOW, 0), -RSVC_EFAULT);
    cleanup_dir();
    unsetenv("EL71_OVL_DIR");
    rsvc_ovl_test_reset();
}

TEST(ovl_record_avi)
{
    rsvc_ovl_test_reset();
    setup_dir();
    setenv("EL71_REC_MINFREE_MB", "100000000", 1);
    CHECK_EQ(call(RSVC_OVL_REC, 1, 0, 0), -RSVC_ENOSPC);
    setenv("EL71_REC_MINFREE_MB", "0", 1);
    rsvc_ovl_file_t *fi = P(REQ);
    memset(fi, 0, sizeof *fi);
    fi->size = sizeof *fi;
    paint(21);
    CHECK_EQ(call(RSVC_OVL_REC, 1, 0, REQ), 0);
    CHECK(rsvc_ovl_rec_active());
    CHECK_EQ(call(RSVC_OVL_REC, 1, 0, 0), -RSVC_EALREADY);
    char name[48];
    snprintf(name, sizeof name, "%s", fi->name);
    CHECK(strstr(name, ".avi") != NULL);
    for (int i = 0; i < 12; i++) { sleep_ms(100); paint((uint16_t)(30 + i)); }
    rsvc_ovl_info_t *in = P(REQ + 0x400);
    memset(in, 0, sizeof *in);
    in->size = sizeof *in;
    CHECK_EQ(call(RSVC_OVL_INFO, REQ + 0x400, 0, 0), 0);
    CHECK_EQ(in->rec, RSVC_REC_ON);
    CHECK(in->rec_frames >= 10);
    CHECK_EQ(call(RSVC_OVL_REC, 0, 0, REQ), 0);
    CHECK(!rsvc_ovl_rec_active());
    CHECK_EQ(call(RSVC_OVL_INFO, REQ + 0x400, 0, 0), 0);
    CHECK_EQ(in->rec, RSVC_REC_OFF);
    CHECK_EQ(in->rec_end, 0);
    char path[300];
    snprintf(path, sizeof path, "%s/Videos/%s", tmpdir, name);
    size_t n = 0;
    uint8_t *b = read_file(path, &n);
    CHECK(b != NULL);
    if (b) {
        CHECK(!memcmp(b, "RIFF", 4) && !memcmp(b + 8, "AVI ", 4));
        CHECK_EQ(le(b + 4), n - 8);
        CHECK(!memcmp(b + 12, "LIST", 4) && !memcmp(b + 20, "hdrl", 4));
        uint32_t frames = le(b + 32 + 16), fps_us = le(b + 32);
        CHECK_EQ(fps_us, 50000);
        CHECK(frames >= 20 && frames <= 40);                 /* ~1.2 s at 20 fps (qemu may be slow: repeats) */
        CHECK(!memcmp(b + 314, "LIST", 4) && !memcmp(b + 322, "movi", 4));
        uint32_t movi_end = 322 + le(b + 318);
        unsigned nv = 0, na = 0, bad = 0;
        uint64_t abytes = 0;
        size_t p = 326;
        while (p + 8 <= movi_end) {
            uint32_t sz = le(b + p + 4);
            if (!memcmp(b + p, "00dc", 4)) { nv++; if (b[p + 8] != 0xFF || b[p + 9] != 0xD8 || b[p + 8 + sz - 2] != 0xFF || b[p + 8 + sz - 1] != 0xD9) bad++; }
            else if (!memcmp(b + p, "01wb", 4)) { na++; abytes += sz; }
            else bad++;
            p += 8 + sz + (sz & 1);
        }
        CHECK_EQ(p, movi_end);
        CHECK_EQ(bad, 0);
        CHECK_EQ(nv, frames);
        CHECK(na > 0);
        /* video stream header length, audio stream length (stereo frames) = bytes / 4, about 100 ms short of video */
        CHECK_EQ(le(b + 140), frames);
        uint32_t alen = le(b + 264);
        CHECK_EQ(alen, abytes / 4);
        CHECK(alen + 2400 + 1200 >= frames * 1200u && alen <= frames * 1200u);
        CHECK(!memcmp(b + movi_end, "idx1", 4));
        CHECK_EQ(le(b + movi_end + 4), (nv + na) * 16);
        CHECK_EQ(movi_end + 8 + (nv + na) * 16, n);
        /* first index entry: a key frame at the start of the movi list */
        CHECK(!memcmp(b + movi_end + 8, "00dc", 4));
        CHECK_EQ(le(b + movi_end + 8 + 4), 0x10);
        CHECK_EQ(le(b + movi_end + 8 + 8), 4);
        free(b);
    }
    unsetenv("EL71_REC_MINFREE_MB");
    cleanup_dir();
    unsetenv("EL71_OVL_DIR");
    rsvc_ovl_test_reset();
}

/* 4:\\ in Linux file mode (mmc_fs_test_attach: a host folder as the card): shots -> Pictures, videos -> Videos */
TEST(ovl_files_to_card)
{
    rsvc_ovl_test_reset();
    setup_dir();
    char card[200], path[320];
    snprintf(card, sizeof card, "%s/card", tmpdir);
    mkdir(card, 0700);
    CHECK_EQ(mmc_fs_test_attach(card), 0);
    rsvc_ovl_info_t *in = P(REQ + 0x400);
    memset(in, 0, sizeof *in);
    in->size = sizeof *in;
    CHECK_EQ(call(RSVC_OVL_INFO, REQ + 0x400, 0, 0), 0);
    CHECK_EQ(in->files_to, RSVC_FILES_CARD);
    rsvc_ovl_file_t *fi = P(REQ);
    memset(fi, 0, sizeof *fi);
    fi->size = sizeof *fi;
    paint(41);
    CHECK_EQ(call(RSVC_OVL_SHOT, REQ, RSVC_SHOT_NOW, 0), 0);
    CHECK(!strcmp(fi->dir, "4:\\Pictures"));
    snprintf(path, sizeof path, "%s/Pictures/%s", card, fi->name);
    struct stat sb;
    CHECK(!stat(path, &sb) && (uint32_t)sb.st_size == fi->bytes && sb.st_size > 100);
    snprintf(path, sizeof path, "%s/Screenshots", tmpdir);
    CHECK(access(path, F_OK) != 0);                         /* nothing on the Nokia */
    setenv("EL71_REC_MINFREE_MB", "0", 1);
    CHECK_EQ(call(RSVC_OVL_REC, 1, 0, REQ), 0);
    CHECK(!strcmp(fi->dir, "4:\\Videos"));
    char name[48];
    snprintf(name, sizeof name, "%s", fi->name);
    sleep_ms(300);
    CHECK_EQ(call(RSVC_OVL_REC, 0, 0, REQ), 0);
    snprintf(path, sizeof path, "%s/Videos/%s", card, name);
    CHECK(!stat(path, &sb) && sb.st_size > 326);
    /* the card full (the free space below the limit): refused, nothing made */
    setenv("EL71_REC_MINFREE_MB", "100000000", 1);
    CHECK_EQ(call(RSVC_OVL_REC, 1, 0, 0), -RSVC_ENOSPC);
    unsetenv("EL71_REC_MINFREE_MB");
    /* EL71_OVL_CARD=0: the Nokia folder even with the card */
    setenv("EL71_OVL_CARD", "0", 1);
    CHECK_EQ(call(RSVC_OVL_SHOT, REQ, RSVC_SHOT_NOW, 0), 0);
    CHECK(!strcmp(fi->dir, tmpdir));
    snprintf(path, sizeof path, "%s/Screenshots/%s", tmpdir, fi->name);
    CHECK(access(path, F_OK) == 0);
    unsetenv("EL71_OVL_CARD");
    mmc_fs_test_attach(NULL);
    CHECK_EQ(call(RSVC_OVL_INFO, REQ + 0x400, 0, 0), 0);
    CHECK_EQ(in->files_to, RSVC_FILES_HOST);
    cleanup_dir();
    unsetenv("EL71_OVL_DIR");
    rsvc_ovl_test_reset();
}

TEST(ovl_jpeg_tables)
{
    /* the AC value lists hold exactly the 162 baseline symbols: EOB, ZRL, run 0..15 x size 1..10 */
    const uint8_t *v[2] = { jpeg_ac_lum_val, jpeg_ac_chr_val };
    const uint8_t *bits[2] = { jpeg_ac_lum_bits, jpeg_ac_chr_bits };
    for (int t = 0; t < 2; t++) {
        int seen[256] = { 0 }, sum = 0;
        for (int i = 0; i < 16; i++) sum += bits[t][i];
        CHECK_EQ(sum, 162);
        for (int i = 0; i < 162; i++) seen[v[t][i]]++;
        int bad = 0;
        for (int s = 0; s < 256; s++) {
            int want = s == 0x00 || s == 0xF0 || ((s & 15) >= 1 && (s & 15) <= 10);
            if (seen[s] != want) bad++;
        }
        CHECK_EQ(bad, 0);
    }
    static uint16_t img[LCD_W * LCD_H];
    for (int i = 0; i < LCD_W * LCD_H; i++) img[i] = (uint16_t)(i * 2654435761u >> 16);   /* noise: worst case */
    size_t cap = jpeg_enc_bound(LCD_W, LCD_H);
    uint8_t *o = malloc(cap);
    size_t n = jpeg_enc_rgb565(img, LCD_W, LCD_H, LCD_W, 95, o, cap);
    CHECK(n > 1000 && n < cap);
    CHECK(o[0] == 0xFF && o[1] == 0xD8 && o[n - 2] == 0xFF && o[n - 1] == 0xD9);
    CHECK_EQ(jpeg_enc_rgb565(img, LCD_W, LCD_H, LCD_W, 95, o, 2000), 0);   /* too small: refused, no overrun */
    free(o);
}
