/* tests/test_ipc.c — M1-T9: KEYPAD model (PORTn, INT0/INT3 SRC, IRQ 108/111), IpcProto server (SCREEN, REDRAW,
 * KEY_EVENT), key name tables.  `make test TESTS=ipc` */
#define _GNU_SOURCE
#include <string.h>
#include <unistd.h>
#include <poll.h>
#include <errno.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include "test.h"
#include "decode.h"
#include "input.h"
#include "ipc.h"
#include "irq.h"
#include "display.h"
#include "cpu_regs.h"

uint32_t keypad_port(int n);
void keypad_attach(void);
void keypad_poll_stop(void);

static uint32_t rd(uint32_t a) { uint32_t v = 0; bus_read(a, 4, &v); return v; }
static void wr(uint32_t a, uint32_t v) { bus_write(a, 4, v); }

TEST(ipc_keypad_model)
{
    const uint32_t KP = 0xF4D00000;
    keypad_attach();
    CHECK_EQ(rd(KP + KEYPAD_ID) >> 16, 0xF046);
    CHECK_EQ(rd(KP + KEYPAD_PORT0), 0xFFFFFFFF);
    /* firmware init A0518158: CON = 0x101, INT0/INT3 SRC = SRE | CLRR */
    wr(KP + KEYPAD_CON, 0x101);
    CHECK_EQ(rd(KP + KEYPAD_CON), 0x101);
    wr(KP + KEYPAD_INT0_SRC, MOD_SRC_SRE | MOD_SRC_CLRR);
    wr(KP + 0xFC, MOD_SRC_SRE | MOD_SRC_CLRR);
    CHECK(!irq_level(108));

    key_event(EKEY_NAV_CENTER, 1);          /* [2,3] = IN 2, OUT 3: PORT0 byte 3 bit 2 */
    input_poll();
    CHECK_EQ(rd(KP + KEYPAD_PORT0), 0xFFFFFFFF & ~(1u << (24 + 2)));
    CHECK(rd(KP + KEYPAD_INT0_SRC) & MOD_SRC_SRR);
    CHECK(irq_level(108));
    CHECK(rd(KP + KEYPAD_ISR) & KEYPAD_ISR_KEY_PRESSED);
    /* ISR: SRE off, read ports, CLRR */
    wr(KP + KEYPAD_INT0_SRC, MOD_SRC_CLRR);
    CHECK(!irq_level(108));
    CHECK(!(rd(KP + KEYPAD_INT0_SRC) & MOD_SRC_SRR));
    wr(KP + KEYPAD_INT0_SRC, MOD_SRC_SRE | MOD_SRC_CLRR);

    key_event(EKEY_NAV_CENTER, 0);
    input_poll();
    CHECK_EQ(rd(KP + KEYPAD_PORT0), 0xFFFFFFFF);
    CHECK(rd(KP + 0xFC) & MOD_SRC_SRR);
    CHECK(irq_level(111));
    wr(KP + 0xFC, MOD_SRC_SRE | MOD_SRC_CLRR);
    CHECK(!irq_level(111));

    /* whole-row key END_CALL = [0, 0..8]: IN 0 on OUT 0..8; SEND [0,6] (IN 0, OUT 6 = PORT1 byte 2) overlaps
     * and stays pressed after END is released */
    key_event(EKEY_SEND, 1);
    key_event(EKEY_END_CALL, 1);
    input_poll();
    CHECK_EQ(keypad_port(0), 0xFEFEFEFEu);
    CHECK_EQ(keypad_port(1), 0xFEFEFEFEu);
    CHECK_EQ(keypad_port(2), 0xFFFFFFFEu);
    key_event(EKEY_END_CALL, 0);
    input_poll();
    CHECK_EQ(keypad_port(0), 0xFFFFFFFFu);
    CHECK_EQ(keypad_port(1), 0xFFFFFFFFu & ~(1u << 16));
    CHECK_EQ(keypad_port(2), 0xFFFFFFFFu);
    key_event(EKEY_SEND, 0);
    /* '9' [3,2] = IN 3, OUT 2 = PORT0 byte 2 bit 3 */
    key_event(EKEY_9, 1);
    input_poll();
    CHECK_EQ(keypad_port(0), 0xFFFFFFFF & ~(1u << (16 + 3)));
    key_event(EKEY_9, 0);
    /* SOFT_RIGHT [4,6] = IN 4, OUT 6 = PORT1 byte 2 bit 4 */
    key_event(EKEY_SOFT_RIGHT, 1);
    input_poll();
    CHECK_EQ(keypad_port(1), 0xFFFFFFFF & ~(1u << (16 + 4)));
    key_event(EKEY_SOFT_RIGHT, 0);
    input_poll();
    CHECK_EQ(keypad_port(0), 0xFFFFFFFF);
    CHECK_EQ(keypad_port(1), 0xFFFFFFFF);
    wr(KP + KEYPAD_INT0_SRC, MOD_SRC_CLRR);
    wr(KP + 0xFC, MOD_SRC_CLRR);
}

TEST(ipc_key_names)
{
    CHECK_EQ(scn_key_from_name("f1"), EKEY_SOFT_LEFT);
    CHECK_EQ(scn_key_from_name("ret"), EKEY_NAV_CENTER);
    CHECK_EQ(scn_key_from_name("f4"), EKEY_END_CALL);
    CHECK_EQ(scn_key_from_name("lsoft"), EKEY_SOFT_LEFT);
    CHECK_EQ(scn_key_from_name("hash"), EKEY_HASH);
    CHECK_EQ(scn_key_from_name("NAV_UP"), EKEY_NAV_UP);
    CHECK_EQ(scn_key_from_name("7"), EKEY_7);
    CHECK_EQ(scn_key_from_name("bogus"), -1);
    CHECK_EQ(ipc_key_to_el71(28, 1), EKEY_SOFT_LEFT);      /* IPC_KEY_F1 */
    CHECK_EQ(ipc_key_to_el71(4, 1), EKEY_NAV_CENTER);      /* IPC_KEY_RETURN */
    CHECK_EQ(ipc_key_to_el71(15, 1), EKEY_NAV_UP);
    CHECK_EQ(ipc_key_to_el71(88, 1), EKEY_1);              /* IPC_KEY_1 */
    CHECK_EQ(ipc_key_to_el71(88, 1 << 5), EKEY_7);         /* numeric keypad 1 = phone 7 */
    CHECK_EQ(ipc_key_to_el71(86, 1), EKEY_HASH);           /* SLASH (elfloader3-linux) */
    CHECK_EQ(ipc_key_to_el71(1000, 1), -1);
}

static int rd_full(int s, void *buf, size_t n, int ms)
{
    uint8_t *p = buf;
    while (n) {
        struct pollfd pf = { s, POLLIN, 0 };
        int r = poll(&pf, 1, ms);
        if (r < 0 && errno == EINTR) continue;    /* SIGRTMIN from thread H hits this (main = F) thread */
        if (r <= 0) return -1;
        ssize_t k = recv(s, p, n, 0);
        if (k < 0 && errno == EINTR) continue;
        if (k <= 0) return -1;
        p += k;
        n -= k;
    }
    return 0;
}

static uint32_t le32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

static uint8_t pkt[21 + LCD_W * LCD_H * 4];

TEST(ipc_server)
{
    keypad_attach();
    ipc_init(NULL, "127.0.0.1:0");
    int port = ipc_port();
    CHECK(port > 0);
    int s = socket(AF_INET, SOCK_STREAM, 0);
    struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(port) };
    inet_pton(AF_INET, "127.0.0.1", &sa.sin_addr);
    CHECK_EQ(connect(s, (struct sockaddr *)&sa, sizeof sa), 0);

    /* SCREEN 240x320 */
    uint8_t scr[13];
    CHECK_EQ(rd_full(s, scr, 13, 2000), 0);
    CHECK_EQ(scr[0], 0);
    CHECK_EQ(le32(scr + 1), 13);
    CHECK_EQ(le32(scr + 5), 240);
    CHECK_EQ(le32(scr + 9), 320);
    /* initial full REDRAW */
    CHECK_EQ(rd_full(s, pkt, 21, 2000), 0);
    CHECK_EQ(pkt[0], 1);
    CHECK_EQ(le32(pkt + 1), sizeof pkt);
    CHECK_EQ(le32(pkt + 13), 239);
    CHECK_EQ(le32(pkt + 17), 319);
    CHECK_EQ(rd_full(s, pkt + 21, sizeof pkt - 21, 2000), 0);

    /* a frame: red pixel at (10,20), blue at (239,319) -> REDRAW with the dirty hint and BGRA pixels */
    display_t *d = display_get();
    d->pix[20 * d->stride + 10] = 0xF800;
    d->pix[319 * d->stride + 239] = 0x001F;
    display_mark_dirty(10, 20, 240, 320);
    display_frame_done();
    CHECK_EQ(rd_full(s, pkt, sizeof pkt, 3000), 0);
    CHECK_EQ(pkt[0], 1);
    CHECK_EQ(le32(pkt + 5), 10);
    CHECK_EQ(le32(pkt + 9), 20);
    CHECK_EQ(le32(pkt + 13), 239);
    CHECK_EQ(le32(pkt + 17), 319);
    const uint8_t *px = pkt + 21 + (20 * 240 + 10) * 4;
    CHECK_EQ(px[0], 0); CHECK_EQ(px[1], 0); CHECK_EQ(px[2], 0xFF); CHECK_EQ(px[3], 0xFF);
    px = pkt + 21 + (319 * 240 + 239) * 4;
    CHECK_EQ(px[0], 0xFF); CHECK_EQ(px[2], 0);
    uint16_t snap[LCD_W * LCD_H];
    CHECK(ipc_snapshot(snap) >= 1);
    CHECK_EQ(snap[20 * LCD_W + 10], 0xF800);

    /* KEY_EVENT press/release IPC_KEY_F2 -> SOFT_RIGHT [4,6] = PORT1 bit 20 */
    uint8_t ke[30] = { 2, 30, 0, 0, 0, 0 /* PRESS */, 29, 0, 0, 0, 1, 0, 0, 0 };
    CHECK_EQ(send(s, ke, 30, 0), 30);
    int ok = 0;
    for (int i = 0; i < 200 && !ok; i++) { usleep(5000); input_poll(); ok = keypad_port(1) == (0xFFFFFFFFu & ~(1u << 20)); }
    CHECK(ok);
    ke[5] = 1;                              /* RELEASE */
    CHECK_EQ(send(s, ke, 30, 0), 30);
    ok = 0;
    for (int i = 0; i < 200 && !ok; i++) { usleep(5000); input_poll(); ok = keypad_port(1) == 0xFFFFFFFFu; }
    CHECK(ok);
    /* a held key is released when the client goes away */
    ke[5] = 0;
    send(s, ke, 30, 0);
    for (int i = 0; i < 200 && keypad_port(1) == 0xFFFFFFFFu; i++) { usleep(5000); input_poll(); }
    CHECK_EQ(keypad_port(1), 0xFFFFFFFFu & ~(1u << 20));
    close(s);
    ok = 0;
    for (int i = 0; i < 200 && !ok; i++) { usleep(5000); input_poll(); ok = keypad_port(1) == 0xFFFFFFFFu; }
    CHECK(ok);
    CHECK_EQ(ipc_clients(), 1);
    /* leave the device clean for other tests (no 10 ms input timer: it interrupts their usleep) */
    keypad_poll_stop();
    wr(0xF4D00000 + KEYPAD_INT0_SRC, MOD_SRC_CLRR);
    wr(0xF4D00000 + 0xFC, MOD_SRC_CLRR);
    d->pix[20 * d->stride + 10] = 0;
    d->pix[319 * d->stride + 239] = 0;
}
