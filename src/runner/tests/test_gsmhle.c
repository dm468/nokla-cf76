/* tests/test_gsmhle.c — EL71_GSM=hle (docs/GSM-HLE.md): the host RR's routing/encoding helpers and the L3 network
 * (gsmnet.c = vnet.inc without LAPDm) driven the way gsmrr.c drives it at the RR SAP. */
#include <string.h>
#include "test.h"
#include "gsmhle.h"
#include "modem.h"

TEST(gsmhle_replaced_processes)
{
    static const unsigned rep[] = { 0x4040, 0x400A, 0x4065, 0x4066, 0x4067, 0x4068, 0x4069, 0x406A, 0x4002, 0x40C1 };
    static const unsigned keep[] = { 0x4064, 0x4046, 0x4056, 0x405D, 0x4062, 0x4070, 0x4074, 0x406E, 0x40C5, 0x4209,
                                     0x4029, 0x402E, 0x40B4, 0x4100 };
    for (unsigned i = 0; i < sizeof rep / sizeof rep[0]; i++) CHECK(gsmhle_is_replaced(rep[i]));
    for (unsigned i = 0; i < sizeof keep / sizeof keep[0]; i++) CHECK(!gsmhle_is_replaced(keep[i]));
}

TEST(gsmhle_cc_instance)
{
    CHECK_EQ(gsmrr_cc_cepid(0x83), 0x4046);   /* answer to EL71's call, TI 0 */
    CHECK_EQ(gsmrr_cc_cepid(0x93), 0x4047);   /* EL71's second call, TI 1 */
    CHECK_EQ(gsmrr_cc_cepid(0x03), 0x404E);   /* network's call (MT), TI 0: stock trace 406A>404E */
    CHECK_EQ(gsmrr_cc_cepid(0x13), 0x404F);
}

TEST(gsmhle_lai)
{
    uint8_t lai[5];
    gsmrr_lai(lai);                           /* default cell 999-99 LAC 1 (PC tests) */
    static const uint8_t want[5] = { 0x99, 0xF9, 0x99, 0x00, 0x01 };
    CHECK(!memcmp(lai, want, 5));
}

static unsigned take_all(uint8_t out[][64], unsigned *lens, unsigned max)
{
    unsigned n = 0, len, sapi;
    uint8_t m[256];
    while (n < max && gsmnet_take_dl(m, &len, &sapi)) { memcpy(out[n], m, len < 64 ? len : 64); lens[n++] = len; }
    return n;
}

TEST(gsmhle_l3_lu_and_cm_service)
{
    uint8_t dl[8][64]; unsigned len[8];
    gsmnet_init(255, 6, 2);
    /* LOCATION UPDATING REQUEST (IMSI attach, IMSI 255069999999990): accept + MM INFORMATION + CHANNEL RELEASE */
    static const uint8_t lu[] = { 0x05, 0x08, 0x72, 0x52, 0xF5, 0x60, 0x00, 0x01, 0x32,
                                  0x08, 0x29, 0x55, 0x60, 0x99, 0x99, 0x99, 0x99, 0x09 };
    gsmnet_channel_start();
    gsmnet_l3_up(0, lu, sizeof lu);
    unsigned n = take_all(dl, len, 8);
    CHECK(n >= 2);
    CHECK_EQ(dl[0][0], 0x05); CHECK_EQ(dl[0][1], 0x02);                 /* LOCATION UPDATING ACCEPT */
    static const uint8_t lai[5] = { 0x52, 0xF5, 0x60, 0x00, 0x01 };
    CHECK(!memcmp(&dl[0][2], lai, 5));
    CHECK_EQ(dl[n - 1][0], 0x06); CHECK_EQ(dl[n - 1][1], 0x0D);         /* CHANNEL RELEASE last */
    uint8_t mi[9];
    CHECK(gsmnet_mi(mi));                                               /* IMSI kept for paging */
    CHECK_EQ(mi[0], 8);
    gsmnet_channel_end();
    /* CM SERVICE REQUEST (SS) -> CM SERVICE ACCEPT */
    static const uint8_t cm[] = { 0x05, 0x24, 0x78, 0x03, 0x32, 0x18, 0x84,
                                  0x08, 0x29, 0x55, 0x60, 0x99, 0x99, 0x99, 0x99, 0x09 };
    gsmnet_channel_start();
    gsmnet_l3_up(0, cm, sizeof cm);
    n = take_all(dl, len, 8);
    CHECK(n >= 1);
    CHECK_EQ(dl[0][0], 0x05); CHECK_EQ(dl[0][1], 0x21);
    CHECK(gsmnet_active());
    gsmnet_channel_end();
    CHECK(!gsmnet_active());
}

TEST(gsmhle_signal_filter)
{
    gsmrr_sig_t s = { 0 };
    CHECK_EQ(gsmrr_sig_step(&s, true, true, -75, 4), 4);          /* first reading taken as is */
    for (int i = 0; i < 5; i++) CHECK_EQ(gsmrr_sig_step(&s, true, true, -125, 0), 4);   /* no measurement: kept */
    CHECK_EQ(gsmrr_sig_step(&s, true, true, -62, 5), 4);           /* a one-off jump: not shown */
    CHECK_EQ(gsmrr_sig_step(&s, true, true, -80, 4), 4);
    /* a real drop to 1 bar: after 3 updates, one bar per update */
    int v[8];
    for (int i = 0; i < 8; i++) v[i] = gsmrr_sig_step(&s, true, true, -105, 1);
    CHECK_EQ(v[0], 4); CHECK_EQ(v[1], 4); CHECK_EQ(v[2], 3); CHECK_EQ(v[3], 2); CHECK_EQ(v[4], 1); CHECK_EQ(v[7], 1);
    /* unregistered: kept for 9 s, then 0 */
    for (int i = 0; i < 9; i++) CHECK_EQ(gsmrr_sig_step(&s, true, false, -128, 0), 1);
    CHECK_EQ(gsmrr_sig_step(&s, true, false, -128, 0), 1);         /* target 0 starts holding */
    CHECK_EQ(gsmrr_sig_step(&s, true, false, -128, 0), 1);
    CHECK_EQ(gsmrr_sig_step(&s, true, false, -128, 0), 0);
    gsmrr_sig_t pc = { 0 };
    CHECK_EQ(gsmrr_sig_step(&pc, false, false, 0, 0), 5);          /* no modem (PC) */
}

TEST(gsmhle_qmi_sig_info)
{
    /* NAS GET_SIG_INFO response: result TLV 02, LTE TLV 14 {rssi -68, rsrq -9, rsrp -97, snr 120} */
    static const uint8_t r[] = { 0x02, 0x04, 0x00, 0, 0, 0, 0,
                                 0x14, 0x06, 0x00, 0xBC, 0xF7, 0x9F, 0xFF, 0x78, 0x00 };
    modem_status_t st = { 0 };
    st.rssi_dbm = -125;
    CHECK_EQ(qmi_parse_sig_info(r, sizeof r, &st), 1);
    CHECK_EQ(st.rssi_dbm, -68);
    CHECK_EQ(st.bars, 3);                                           /* RSRP -97 */
    static const uint8_t g[] = { 0x02, 0x04, 0x00, 0, 0, 0, 0, 0x12, 0x01, 0x00, 0xB5 };   /* GSM rssi -75 */
    modem_status_t s2 = { 0 };
    CHECK_EQ(qmi_parse_sig_info(g, sizeof g, &s2), 1);
    CHECK_EQ(s2.rssi_dbm, -75);
    CHECK_EQ(s2.bars, 4);
}
