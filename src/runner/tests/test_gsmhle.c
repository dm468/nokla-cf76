/* tests/test_gsmhle.c — EL71_GSM=hle (docs/GSM-HLE.md): the host RR's routing/encoding helpers and the L3 network
 * (gsmnet.c = vnet.inc without LAPDm) driven the way gsmrr.c drives it at the RR SAP. */
#include <string.h>
#include "test.h"
#include "gsmhle.h"
#include "modem.h"
#include "netrat.h"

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

TEST(netrat_qmi_data_type)
{
    static const uint8_t gsm[] = { 4 }, umts[] = { 5 }, lte[] = { 8 }, tds[] = { 9 };
    static const uint8_t c_gprs[] = { 1, 9 }, c_edge[] = { 1, 2, 9 }, c_hs[] = { 5, 3, 4 }, c_lte[] = { 11 };
    CHECK_EQ(qmi_data_type(2, lte, 1, c_lte, 1), MODEM_DATA_NONE);          /* detached */
    CHECK_EQ(qmi_data_type(0, gsm, 1, c_gprs, 2), MODEM_DATA_NONE);         /* unknown */
    CHECK_EQ(qmi_data_type(1, gsm, 1, c_gprs, 2), MODEM_DATA_G);
    CHECK_EQ(qmi_data_type(1, gsm, 1, NULL, 0), MODEM_DATA_G);
    CHECK_EQ(qmi_data_type(1, gsm, 1, c_edge, 3), MODEM_DATA_E);
    CHECK_EQ(qmi_data_type(1, umts, 1, c_hs, 3), MODEM_DATA_3G);
    CHECK_EQ(qmi_data_type(1, tds, 1, NULL, 0), MODEM_DATA_3G);
    CHECK_EQ(qmi_data_type(1, lte, 1, c_lte, 1), MODEM_DATA_4G);
    CHECK_EQ(qmi_data_type(1, NULL, 0, c_hs, 3), MODEM_DATA_3G);             /* no radio interface: by capability */
    CHECK_EQ(qmi_data_type(1, NULL, 0, NULL, 0), MODEM_DATA_NONE);
}

TEST(netrat_serving_system)
{
    /* NAS GET_SERVING_SYSTEM response: result, TLV 01 {registered, cs attached, ps attached, 3GPP, 1 x LTE},
     * TLV 11 {1, LTE} */
    static const uint8_t lte[] = { 0x02, 0x04, 0x00, 0, 0, 0, 0,
                                   0x01, 0x06, 0x00, 1, 1, 1, 2, 1, 8,
                                   0x11, 0x02, 0x00, 1, 11 };
    modem_status_t st = { 0 };
    qmi_parse_serving_system(lte, sizeof lte, &st);
    CHECK_EQ(st.reg, MODEM_REG_HOME); CHECK_EQ(st.rat, 8); CHECK_EQ(st.ps, 1); CHECK_EQ(st.data, MODEM_DATA_4G);
    /* GSM, EDGE cell, PS detached -> none; attached -> E */
    uint8_t g[] = { 0x02, 0x04, 0x00, 0, 0, 0, 0,
                    0x01, 0x06, 0x00, 1, 1, 2, 2, 1, 4,
                    0x11, 0x04, 0x00, 3, 1, 2, 9 };
    qmi_parse_serving_system(g, sizeof g, &st);
    CHECK_EQ(st.ps, 2); CHECK_EQ(st.data, MODEM_DATA_NONE);
    g[12] = 1;
    qmi_parse_serving_system(g, sizeof g, &st);
    CHECK_EQ(st.data, MODEM_DATA_E);
    g[21] = 9;                                                            /* no EDGE in the list: G */
    qmi_parse_serving_system(g, sizeof g, &st);
    CHECK_EQ(st.data, MODEM_DATA_G);
    /* malformed capability TLV (count beyond the TLV): ignored, GSM -> G */
    uint8_t bad[] = { 0x02, 0x04, 0x00, 0, 0, 0, 0, 0x01, 0x06, 0x00, 1, 1, 1, 2, 1, 4, 0x11, 0x02, 0x00, 5, 2 };
    qmi_parse_serving_system(bad, sizeof bad, &st);
    CHECK_EQ(st.data, MODEM_DATA_G);
}

TEST(netrat_hold_filter)
{
    netrat_filter_t f = { 0 };
    CHECK_EQ(netrat_filter_step(&f, MODEM_DATA_4G), MODEM_DATA_4G);         /* first reading as is */
    /* a short drop to 3G (less than NETRAT_HOLD_S updates) is not shown */
    for (int i = 0; i < NETRAT_HOLD_S - 1; i++) CHECK_EQ(netrat_filter_step(&f, MODEM_DATA_3G), MODEM_DATA_4G);
    CHECK_EQ(netrat_filter_step(&f, MODEM_DATA_4G), MODEM_DATA_4G);
    /* alternating readings never settle */
    for (int i = 0; i < 20; i++) CHECK_EQ(netrat_filter_step(&f, i & 1 ? MODEM_DATA_G : MODEM_DATA_NONE), MODEM_DATA_4G);
    /* a lasting change: shown after NETRAT_HOLD_S updates */
    int v = 0;
    for (int i = 0; i < NETRAT_HOLD_S; i++) v = netrat_filter_step(&f, MODEM_DATA_E);
    CHECK_EQ(v, MODEM_DATA_E);
    for (int i = 0; i < NETRAT_HOLD_S - 1; i++) CHECK_EQ(netrat_filter_step(&f, MODEM_DATA_NONE), MODEM_DATA_E);
    CHECK_EQ(netrat_filter_step(&f, MODEM_DATA_NONE), MODEM_DATA_NONE);
}
