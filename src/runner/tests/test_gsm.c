/* tests/test_gsm.c — virtual SIM card (src/gsm/simcard.c, port of gsmnet/vsim host test) and the QMI message
 * parsers of the modem bridge (src/gsm/modem.c), fed with responses captured from the Nokia 2780 modem
 * (2026-12-09, identities replaced). */
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "test.h"
#include "simcard.h"
#include "modem.h"
#include "../src/gsm/gsm-test-algorithm.h"

static uint16_t cmd(uint8_t ins, uint8_t p1, uint8_t p2, uint8_t p3, const uint8_t *in, uint8_t *out, unsigned *n)
{
    uint8_t h[5] = { 0xA0, ins, p1, p2, p3 };
    unsigned dummy;
    return simcard_apdu(h, in, out, n ? n : &dummy);
}
static uint16_t sel(uint16_t id)
{
    uint8_t d[2] = { (uint8_t)(id >> 8), (uint8_t)id };
    return cmd(0xA4, 0, 0, 2, d, NULL, NULL);
}

TEST(gsm_simcard)
{
    uint8_t atr[33], buf[256];
    unsigned n;
    char path[] = "/tmp/el71-simtest-XXXXXX";
    int fd = mkstemp(path);
    CHECK(fd >= 0);
    close(fd);
    unlink(path);
    char spec[200];
    snprintf(spec, sizeof spec, "imsi=001019876543210,iccid=8999000000000000001,msisdn=+380001112233,spn=Test,file=%s", path);
    CHECK_EQ(simcard_configure(spec), 0);
    CHECK(simcard_present());
    n = simcard_reset(atr, sizeof atr);
    CHECK(n == 3 && atr[0] == 0x3B && atr[1] == 0x10 && atr[2] == 0x95);

    /* EL71 power-on sequence (pmb887x-emu trace, gsmnet vsim test) */
    CHECK_EQ(sel(0x3F00), 0x9F17);
    uint16_t sw = cmd(0xF2, 0, 0, 0x17, NULL, buf, &n);
    CHECK(sw == 0x9000 && n == 0x17 && buf[4] == 0x3F && buf[5] == 0x00);
    CHECK_EQ(sel(0x2FE2), 0x9F0F);
    CHECK_EQ(cmd(0xB0, 0, 0, 10, NULL, buf, &n), 0x9000);
    CHECK(buf[0] == 0x98 && buf[1] == 0x99 && buf[9] == 0xF1);          /* 89 99 00 .. 1 swapped + F pad */
    CHECK_EQ(sel(0x6FB7), 0x9404);

    CHECK_EQ(sel(0x7F20) & 0xFF00, 0x9F00);
    CHECK_EQ(sel(0x6F07), 0x9F0F);
    sw = cmd(0xB0, 0, 0, 9, NULL, buf, &n);
    static const uint8_t imsi[9] = { 0x08, 0x09, 0x10, 0x10, 0x89, 0x67, 0x45, 0x23, 0x01 };
    CHECK(sw == 0x9000 && n == 9 && !memcmp(buf, imsi, 9));
    char digits[16];
    modem_imsi_from_ef(buf, 9, digits);
    CHECK(!strcmp(digits, "001019876543210"));
    char m[32];
    CHECK(!strcmp(simcard_mask(digits, m, sizeof m), "00101xxxxxx3210"));

    CHECK_EQ(sel(0x6FAD), 0x9F0F);
    sw = cmd(0xB0, 0, 0, 4, NULL, buf, &n);
    CHECK(sw == 0x9000 && buf[3] == 2);
    CHECK_EQ(sel(0x6F46), 0x9F0F);                                   /* EF SPN */
    sw = cmd(0xB0, 0, 0, 17, NULL, buf, &n);
    CHECK(sw == 0x9000 && buf[0] == 0 && !memcmp(buf + 1, "Test", 4) && buf[5] == 0xFF);

    uint8_t rnd[16], sres[4], kc[8], ki[16];
    for (int i = 0; i < 16; i++) { rnd[i] = (uint8_t)(0x11 * i); ki[i] = (uint8_t)i; }
    CHECK_EQ(cmd(0x88, 0, 0, 16, rnd, NULL, NULL), 0x9F0C);
    sw = cmd(0xC0, 0, 0, 12, NULL, buf, &n);
    gsm_test_algorithm_run(ki, rnd, sres, kc);
    CHECK(sw == 0x9000 && n == 12 && !memcmp(buf, sres, 4) && !memcmp(buf + 4, kc, 8));

    /* LOCI written by a location update, read back */
    sel(0x6F7E);
    uint8_t loci[11] = { 1, 2, 3, 4, 0x52, 0xF5, 0x30, 0x00, 0x01, 0xFF, 0x00 };
    CHECK_EQ(cmd(0xD6, 0, 0, 11, loci, NULL, NULL), 0x9000);
    CHECK_EQ(cmd(0xB0, 0, 0, 11, NULL, buf, &n), 0x9000);
    CHECK(!memcmp(buf, loci, 11));

    /* MSISDN record: +380001112233 -> len 7, TON 91, BCD */
    sel(0x7F10);
    CHECK_EQ(sel(0x6F40), 0x9F0F);
    sw = cmd(0xB2, 1, 4, 28, NULL, buf, &n);
    CHECK(sw == 0x9000 && buf[14] == 7 && buf[15] == 0x91 && buf[16] == 0x83 && buf[17] == 0x00);

    /* SMS: 20 records, free at start, write/read record 3 */
    sel(0x6F3C);
    CHECK_EQ(cmd(0xB2, 1, 4, 176, NULL, buf, &n), 0x9000);
    CHECK_EQ(buf[0], 0x00);
    memset(buf, 0xAB, 176); buf[0] = 1;
    CHECK_EQ(cmd(0xDC, 3, 4, 176, buf, NULL, NULL), 0x9000);
    uint8_t rec[176];
    CHECK_EQ(cmd(0xB2, 3, 4, 176, NULL, rec, &n), 0x9000);
    CHECK(n == 176 && rec[0] == 1 && rec[175] == 0xAB);
    CHECK_EQ(cmd(0xB2, 21, 4, 176, NULL, rec, &n), 0x9402);

    /* ADN import */
    CHECK_EQ(simcard_set_adn(2, "Mama", "+380501234567"), 0);
    sel(0x6F3A);
    CHECK_EQ(cmd(0xB2, 2, 4, 28, NULL, buf, &n), 0x9000);
    CHECK(!memcmp(buf, "Mama", 4) && buf[4] == 0xFF && buf[14] == 7 && buf[15] == 0x91 && buf[16] == 0x83);

    CHECK_EQ(cmd(0x10, 0, 0, 0x11, buf, NULL, NULL), 0x9000);
    uint8_t h[5] = { 0xA1, 0xA4, 0, 0, 2 };
    CHECK_EQ(simcard_apdu(h, buf, NULL, &n), 0x6E00);

    /* persistence: a new card from the same file keeps SMS + LOCI, identity comes from the spec */
    simcard_save();
    CHECK_EQ(simcard_configure(spec), 0);
    simcard_reset(atr, sizeof atr);
    sel(0x7F10); sel(0x6F3C);
    CHECK_EQ(cmd(0xB2, 3, 4, 176, NULL, rec, &n), 0x9000);
    CHECK(rec[0] == 1 && rec[175] == 0xAB);
    sel(0x7F20); sel(0x6F7E);
    CHECK_EQ(cmd(0xB0, 0, 0, 11, NULL, buf, &n), 0x9000);
    CHECK(!memcmp(buf, loci, 11));
    unlink(path);

    /* PIN on: IMSI needs CHV1 */
    CHECK_EQ(simcard_configure("pin=4321"), 0);
    simcard_reset(atr, sizeof atr);
    sel(0x7F20); sel(0x6F07);
    CHECK_EQ(cmd(0xB0, 0, 0, 9, NULL, buf, &n), 0x9804);
    uint8_t pin[8] = { '4', '3', '2', '1', 0xFF, 0xFF, 0xFF, 0xFF };
    CHECK_EQ(cmd(0x20, 0, 1, 8, pin, NULL, NULL), 0x9000);
    CHECK_EQ(cmd(0xB0, 0, 0, 9, NULL, buf, &n), 0x9000);

    CHECK_EQ(simcard_configure("bogus=1"), -1);
    CHECK_EQ(simcard_configure("off"), 0);
    CHECK(!simcard_present());
    CHECK_EQ(simcard_reset(atr, sizeof atr), 0);
}

TEST(gsm_qmi_parse)
{
    modem_status_t s;
    memset(&s, 0, sizeof s);
    /* NAS GET_SERVING_SYSTEM, Nokia 2780 2026-12-09 (searching, GSM, 255-03) */
    static const uint8_t ss[] = {
        0x02, 4, 0, 0, 0, 0, 0,
        0x01, 6, 0, 0x02, 0x02, 0x02, 0x02, 0x01, 0x04,
        0x10, 1, 0, 0x00,
        0x11, 1, 0, 0x00,
        0x12, 5, 0, 0xff, 0x00, 0x03, 0x00, 0x00,
        0x15, 3, 0, 0x01, 0x04, 0x00,
    };
    CHECK_EQ(qmi_result(ss, sizeof ss), 0);
    qmi_parse_serving_system(ss, sizeof ss, &s);
    CHECK_EQ(s.reg, MODEM_REG_SEARCHING);
    CHECK_EQ(s.rat, 4);
    CHECK_EQ(s.mcc, 255);
    CHECK_EQ(s.mnc, 3);
    CHECK_EQ(s.mnc_len, 2);
    static const uint8_t ss_home[] = { 0x02, 4, 0, 0, 0, 0, 0, 0x01, 6, 0, 0x01, 0x01, 0x01, 0x01, 0x01, 0x04 };
    qmi_parse_serving_system(ss_home, sizeof ss_home, &s);
    CHECK_EQ(s.reg, MODEM_REG_HOME);

    /* NAS GET_PLMN_NAME 255-03 */
    static const uint8_t pn[] = {
        0x02, 4, 0, 0, 0, 0, 0,
        0x10, 32, 0, 0x00, 0x06, 'Y', 'e', 'z', 'z', 'z', '!', 0x00, 0x00, 0x00, 0x05, 'U', 'A', '-', 'K', 'S',
        0x00, 0x00, 0x00, 0x0b, 'U', 'A', '-', 'K', 'Y', 'I', 'V', 'S', 'T', 'A', 'R',
    };
    qmi_parse_plmn_name(pn, sizeof pn, &s);
    CHECK(!strcmp(s.spn, "Yezzz!"));
    CHECK(!strcmp(s.short_name, "UA-KS"));
    CHECK(!strcmp(s.long_name, "UA-KYIVSTAR"));

    /* UIM GET_CARD_STATUS: USIM, PIN1 enabled not verified, 3 tries (AID bytes replaced) */
    static const uint8_t cs[] = {
        0x02, 4, 0, 0, 0, 0, 0,
        0x10, 41, 0, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x02, 0x02, 0x00, 0x0b, 0x00, 0x00, 0x0c, 0xa0, 0x00, 0x00, 0x00, 0x87, 0x10, 0x02, 0xff, 0xff, 0xff, 0xff, 0x89,
        0x00, 0x01, 0x03, 0x0a, 0x01, 0x03, 0x0a,
    };
    qmi_parse_card_status(cs, sizeof cs, &s);
    CHECK_EQ(s.sim, MODEM_SIM_PIN);
    CHECK_EQ(s.pin_retries, 3);
    uint8_t cs2[sizeof cs];
    memcpy(cs2, cs, sizeof cs);
    cs2[26] = 0x07;                               /* app state ready */
    qmi_parse_card_status(cs2, sizeof cs2, &s);
    CHECK_EQ(s.sim, MODEM_SIM_READY);

    /* VOICE ALL_CALL_STATUS_IND: one incoming call with a number */
    static const uint8_t ind[] = {
        0x01, 8, 0, 1, 0x01, MC_INCOMING, 0x00, 0x02, 0x03, 0x00, 0x00,
        0x10, 17, 0, 1, 0x01, 0x00, 13, '+', '3', '8', '0', '0', '0', '1', '1', '1', '2', '2', '3', '3',
    };
    modem_call_t c[4];
    CHECK_EQ(qmi_parse_calls(ind, sizeof ind, 0x01, 0x10, c, 4), 1);
    CHECK_EQ(c[0].id, 1);
    CHECK_EQ(c[0].state, MC_INCOMING);
    CHECK_EQ(c[0].dir, 2);
    CHECK(!strcmp(c[0].number, "+380001112233"));

    /* WMS transfer-route MT message */
    static const uint8_t mt[] = { 0x11, 12, 0, 0x00, 0x78, 0x56, 0x34, 0x12, 0x06, 0x04, 0x00, 0x00, 0x04, 0x81, 0x00 };
    uint32_t tid; uint8_t ack, pdu[255]; unsigned pl;
    CHECK_EQ(qmi_parse_mt_sms(mt, sizeof mt, &tid, &ack, pdu, &pl), 0);
    CHECK_EQ(tid, 0x12345678);
    CHECK_EQ(ack, 1);
    CHECK_EQ(pl, 4);

    /* malformed TLV length does not run past the buffer */
    static const uint8_t bad[] = { 0x02, 40, 0, 0, 0 };
    CHECK_EQ(qmi_result(bad, sizeof bad), -1);
    CHECK_EQ(modem_bars(-65), 5);
    CHECK_EQ(modem_bars(-100), 2);
    CHECK_EQ(modem_bars(0), 0);
    uint8_t t[8];
    CHECK_EQ(qmi_put_tlv(t, 0x01, "\x05", 1), 4);
    CHECK(t[0] == 1 && t[1] == 1 && t[2] == 0 && t[3] == 5);
}

TEST(gsm_sms_tpdu_shape)
{
    /* synthetic SMS-DELIVER, UCS2 "Привет" (6 chars) from an 11-digit international number */
    static const uint8_t d[] = { 0x04, 11, 0x91, 0x21, 0x43, 0x65, 0x87, 0x09, 0xF1, 0x00, 0x08,
        0x62, 0x21, 0x90, 0x12, 0x00, 0x00, 0x00, 12,
        0x04, 0x1F, 0x04, 0x40, 0x04, 0x38, 0x04, 0x32, 0x04, 0x35, 0x04, 0x42 };
    CHECK_EQ(sms_tpdu_is_deliver(d, sizeof d), 1);
    CHECK_EQ(sms_tpdu_is_deliver(d, sizeof d - 1), 0);
    uint8_t w[64] = { 0x05, 0x91, 0x21, 0x43, 0x65, 0xF7 };      /* SMSC + the same DELIVER */
    memcpy(w + 6, d, sizeof d);
    CHECK_EQ(sms_tpdu_is_deliver(w, 6 + sizeof d), 0);
    CHECK_EQ(sms_tpdu_is_deliver(w + 6, sizeof d), 1);
    /* GSM 7-bit "hi" */
    static const uint8_t g[] = { 0x04, 4, 0x81, 0x21, 0x43, 0x00, 0x00, 0x62, 0x21, 0x90, 0x12, 0x00, 0x00, 0x00, 2, 0xE8, 0x34 };
    CHECK_EQ(sms_tpdu_is_deliver(g, sizeof g), 1);
}

TEST(gsm_qmi_ussd_text)
{
    uint16_t t[40];
    /* USSD_IND: 01 notification type 2, 10 USS info ASCII "1 Bal", 11 UTF-16 "Бал" */
    static const uint8_t ind[] = { 0x01, 1, 0, 2,
        0x10, 7, 0, 1, 5, '1', ' ', 'B', 'a', 'l',
        0x11, 7, 0, 3, 0x11, 0x04, 0x30, 0x04, 0x3B, 0x04 };
    CHECK_EQ(qmi_ussd_text(ind, sizeof ind, 0x10, t, 40), 3);
    CHECK_EQ(t[0], 0x0411);
    CHECK_EQ(t[2], 0x043B);
    /* only the USS info, UCS2 big-endian */
    static const uint8_t r1[] = { 0x02, 4, 0, 0, 0, 0, 0, 0x12, 6, 0, 3, 4, 0x04, 0x11, 0x00, 0x31 };
    CHECK_EQ(qmi_ussd_text(r1, sizeof r1, 0x12, t, 40), 2);
    CHECK_EQ(t[0], 0x0411);
    CHECK_EQ(t[1], 0x0031);
    /* ASCII */
    static const uint8_t r2[] = { 0x12, 5, 0, 1, 3, 'a', 'b', 'c' };
    CHECK_EQ(qmi_ussd_text(r2, sizeof r2, 0x12, t, 40), 3);
    CHECK_EQ(t[2], 'c');
    /* none: failure cause only */
    static const uint8_t r3[] = { 0x02, 4, 0, 1, 0, 0x0E, 0, 0x10, 2, 0, 0x22, 0 };
    CHECK_EQ(qmi_ussd_text(r3, sizeof r3, 0x12, t, 40), -1);
}

TEST(gsm_call_end_causes)
{
    const char *n;
    CHECK_EQ(qmi_end_reason_cause(0x19, &n), 16);
    CHECK_EQ(qmi_end_reason_cause(0x91, &n), 16);
    CHECK_EQ(qmi_end_reason_cause(0x86, &n), 17);      /* busy */
    CHECK_EQ(qmi_end_reason_cause(0x81, &n), 1);       /* unassigned number */
    CHECK_EQ(qmi_end_reason_cause(0x88, &n), 19);      /* no answer */
    CHECK_EQ(qmi_end_reason_cause(0x16, &n), 41);      /* radio link lost */
    CHECK_EQ(qmi_end_reason_cause(0x7777, &n), 31);
    CHECK(!strcmp(n, "(unknown)"));
}

TEST(gsm_simcard_adn_import)
{
    CHECK_EQ(simcard_configure("on"), 0);
    uint8_t atr[33];
    simcard_reset(atr, sizeof atr);
    /* a real-SIM record: 18-byte UCS2 alpha (0x80, 4 Cyrillic letters, padding) + number part */
    uint8_t r[32];
    memset(r, 0xFF, sizeof r);
    static const uint8_t alpha[] = { 0x80, 0x04, 0x1C, 0x04, 0x30, 0x04, 0x3C, 0x04, 0x30, 0x04, 0x30, 0x04, 0x30, 0x04, 0x30 };
    memcpy(r, alpha, sizeof alpha);
    static const uint8_t num[] = { 0x06, 0x81, 0x10, 0x32, 0x54, 0x76, 0x98 };
    memcpy(r + 18, num, sizeof num);
    CHECK_EQ(simcard_import_adn(r, sizeof r), 1);
    CHECK_EQ(simcard_import_adn(r, sizeof r), 2);          /* same number: not twice */
    uint8_t e[32];
    memset(e, 0xFF, sizeof e);
    CHECK_EQ(simcard_import_adn(e, sizeof e), 0);          /* empty record */
    uint8_t out[64];
    unsigned n = 0;
    CHECK_EQ(sel(0x3F00), 0x9F17);
    sel(0x7F10);
    sel(0x6F3A);
    CHECK_EQ(cmd(0xB2, 1, 4, 28, NULL, out, &n), 0x9000);
    CHECK_EQ(n, 28);
    CHECK_EQ(out[0], 0x80);
    CHECK_EQ(out[13], 0xFF);                               /* a cut half UCS2 pair is not kept */
    CHECK_EQ(out[12], 0x30);
    CHECK_EQ(out[14], 0x06);
    CHECK_EQ(out[16], 0x10);
}

int voice_volume_for_level(int level, bool speaker);
int voice_volume_bar(int level);
TEST(gsm_call_volume_map)
{
    /* EL71's 5 bars = levels 2 / 5 / 9 / 13 / 16 (cmd 52 earpiece, cmd 40 hands-free; PC runs 2026-12-11) */
    static const int lv[5] = { 2, 5, 9, 13, 16 };
    static const int ear[5] = { 76, 80, 84, 88, 92 }, spk[5] = { 82, 85, 88, 91, 94 };
    for (int i = 0; i < 5; i++) {
        CHECK_EQ(voice_volume_bar(lv[i]), i);
        CHECK_EQ(voice_volume_for_level(lv[i], false), ear[i]);
        CHECK_EQ(voice_volume_for_level(lv[i], true), spk[i]);
    }
    CHECK_EQ(voice_volume_for_level(9, false), 84);      /* a call starts at level 9: earpiece 0 dB as before */
    /* every bar is louder than the one below, on both devices; the full range is used */
    for (int l = 1; l < 31; l++) {
        CHECK(voice_volume_for_level(l + 1, false) >= voice_volume_for_level(l, false));
        CHECK(voice_volume_for_level(l + 1, true) >= voice_volume_for_level(l, true));
    }
    CHECK_EQ(voice_volume_for_level(16, false) - voice_volume_for_level(2, false), 16);
    /* loudspeaker at max: above the stock codec setting (RX3 84) — our calls have no ACDB volume step */
    CHECK(voice_volume_for_level(16, true) >= 84 + 6);
    /* out-of-range levels stay inside the tables; voice.sh clamps to 66..96 as well */
    CHECK_EQ(voice_volume_for_level(1, false), 76);
    CHECK_EQ(voice_volume_for_level(17, true), 94);
    CHECK_EQ(voice_volume_for_level(31, true), 94);
    CHECK_EQ(voice_volume_for_level(0, true), 82);
}

/* EL71's DSP audio commands -> call audio state (dev/dsp_audio.c filters, gsm/voicepath.c): the earpiece level comes
 * in cmd 52, the hands-free level only in cmd 40 (sequences from the PC runs of 2026-12-11, EL71_DSPA_CMDLOG) */
void dsp_audio_cmd(int pipe, int16_t cmd, const uint16_t *par);
void voice_path_wanted(bool *hf, int *ear, int *spk);
void modem_voice_path(bool on);
TEST(gsm_call_volume_commands)
{
    bool hf; int ear, spk;
    static const uint16_t handset[6] = { 0x0060, 0x8004, 0, 0x0023, 0x4000, 0x0042 };
    static const uint16_t handsfree[6] = { 0x0060, 0x8004, 0, 0x0023, 0x4a80, 0x0022 };
    dsp_audio_cmd(1, 37, handset);
    dsp_audio_cmd(1, 52, (const uint16_t[6]){ 0x0003, 0x00ff, 0x0180, 0x0005, 0, 0 });
    dsp_audio_cmd(1, 40, (const uint16_t[6]){ 0x2d41, 0x2ab8, 0x0010, 0x0005, 0, 0 });   /* earpiece: ignored */
    voice_path_wanted(&hf, &ear, &spk);
    CHECK(!hf);
    CHECK_EQ(ear, 5);
    int spk0 = spk;
    CHECK(spk0 != 2);
    dsp_audio_cmd(1, 37, handsfree);                                                    /* Options -> Handsfree */
    dsp_audio_cmd(1, 40, (const uint16_t[6]){ 0x2666, 0, 0x0010, 0x0009, 0, 0 });
    voice_path_wanted(&hf, &ear, &spk);
    CHECK(hf);
    CHECK_EQ(spk, 9);
    dsp_audio_cmd(1, 40, (const uint16_t[6]){ 0x2666, 0, 0x0010, 0x0002, 0, 0 });       /* volume dialog: 1 bar */
    dsp_audio_cmd(1, 40, (const uint16_t[6]){ 0x4000, 0, 0x0010, 0x000d, 0x1010, 0x0659 }); /* a tone: ignored */
    dsp_audio_cmd(1, 40, (const uint16_t[6]){ 0, 0, 0x0010, 0x0001, 0, 0 });            /* "off": ignored */
    voice_path_wanted(&hf, &ear, &spk);
    CHECK_EQ(spk, 2);
    CHECK_EQ(ear, 5);                                                                   /* kept for the switch back */
    dsp_audio_cmd(1, 37, handset);
    dsp_audio_cmd(1, 52, (const uint16_t[6]){ 0x0003, 0x0000, 0x0180, 0x0010, 0, 0 });
    voice_path_wanted(&hf, &ear, &spk);
    CHECK(!hf);
    CHECK_EQ(ear, 16);
    CHECK_EQ(spk, 2);
    /* hands-free left on at the end of a call: the next call starts on the earpiece */
    dsp_audio_cmd(1, 37, handsfree);
    modem_voice_path(false);
    voice_path_wanted(&hf, &ear, &spk);
    CHECK(!hf);
}

/* type of number through the cell (src/gsm/vnet.inc, gsmnet.c): '+' <-> BCD TON 0x91, else 0x81 unchanged, any
 * country, up to 20 digits (GSM 04.08 called/calling party BCD number), no prefix rewriting */
unsigned vn_bcd_number_encode(const char *num, unsigned len, uint8_t *out, unsigned max);
unsigned vn_bcd_number_decode(const uint8_t *v, unsigned l, char *out, unsigned max);
unsigned gsmnet_number_for_cell(const char *in, char *out);
TEST(gsm_number_ton_round_trip)
{
    static const struct { const char *txt; unsigned len; uint8_t ie[12]; } v[] = {
        { "+12125550123", 7, { 0x91, 0x21, 0x21, 0x55, 0x05, 0x21, 0xF3 } },              /* US, 11 digits */
        { "+447911123456", 7, { 0x91, 0x44, 0x97, 0x11, 0x21, 0x43, 0x65 } },             /* UK mobile */
        { "+8613800138000", 8, { 0x91, 0x68, 0x31, 0x08, 0x10, 0x83, 0x00, 0xF0 } },      /* China, 13 digits */
        { "+380441234567", 7, { 0x91, 0x83, 0x40, 0x14, 0x32, 0x54, 0x76 } },             /* Ukraine */
        { "+12345678901234567890", 11, { 0x91, 0x21, 0x43, 0x65, 0x87, 0x09, 0x21, 0x43, 0x65, 0x87, 0x09 } },  /* 20 */
        { "0441234567", 6, { 0x81, 0x40, 0x14, 0x32, 0x54, 0x76 } },                       /* national: as is */
        { "00447911123456", 8, { 0x81, 0x00, 0x44, 0x97, 0x11, 0x21, 0x43, 0x65 } },       /* 00 prefix: as is */
        { "112", 3, { 0x81, 0x11, 0xF2 } },
        { "*100#", 4, { 0x81, 0x1A, 0x00, 0xFB } },
        { "5", 2, { 0x81, 0xF5 } },
    };
    for (unsigned i = 0; i < sizeof v / sizeof v[0]; i++) {
        uint8_t ie[16];
        char back[24];
        unsigned tl = (unsigned)strlen(v[i].txt);
        CHECK_EQ(vn_bcd_number_encode(v[i].txt, tl, ie, sizeof ie), v[i].len);
        CHECK(!memcmp(ie, v[i].ie, v[i].len));
        CHECK_EQ(vn_bcd_number_decode(ie, v[i].len, back, sizeof back), tl);
        CHECK(!memcmp(back, v[i].txt, tl));
        CHECK_EQ(gsmnet_number_for_cell(v[i].txt, back), tl);       /* modem number -> VnBox: '+' kept */
        CHECK(!memcmp(back, v[i].txt, tl));
    }
    uint8_t ie[16];
    char t[24];
    /* 21 digits: cut at the GSM maximum of 20 */
    CHECK_EQ(vn_bcd_number_encode("+123456789012345678901", 22, ie, sizeof ie), 11);
    CHECK_EQ(gsmnet_number_for_cell("+123456789012345678901", t), 21);
    CHECK_EQ(gsmnet_number_for_cell("", t), 0);
    CHECK_EQ(gsmnet_number_for_cell("+", t), 0);
    /* calling party with octet 3a (ext bit 0): international, presentation allowed */
    static const uint8_t c3a[] = { 0x11, 0x80, 0x44, 0x97, 0x11, 0x21, 0x43, 0x65 };
    CHECK_EQ(vn_bcd_number_decode(c3a, sizeof c3a, t, sizeof t), 13);
    CHECK(!memcmp(t, "+447911123456", 13));
    /* national type (0xA1) and unknown (0x81): no '+' */
    static const uint8_t nat[] = { 0xA1, 0x10, 0x32 };
    CHECK_EQ(vn_bcd_number_decode(nat, sizeof nat, t, sizeof t), 4);
    CHECK(!memcmp(t, "0123", 4));
    static const uint8_t bare[] = { 0x91 };
    CHECK_EQ(vn_bcd_number_decode(bare, sizeof bare, t, sizeof t), 0);
    /* small output buffer never overrun */
    CHECK_EQ(vn_bcd_number_decode(v[2].ie, v[2].len, t, 5), 5);
    CHECK(!memcmp(t, "+8613", 5));
    CHECK_EQ(vn_bcd_number_encode("+8613800138000", 14, ie, 4), 4);
}

/* VOICE ALL_CALL_STATUS_IND: alerting type TLV 0x12 {n, {id, 0 local / 1 remote}} */
TEST(gsm_qmi_alerting_type)
{
    static const uint8_t ind[] = {
        0x01, 0x08, 0x00, 0x01, 0x01, 0x05, 0x00, 0x01, 0x02, 0x00, 0x00,   /* call 1 ALERTING voice MO (GSM) */
        0x10, 0x07, 0x00, 0x01, 0x01, 0x00, 0x03, '1', '1', '2',
        0x12, 0x03, 0x00, 0x01, 0x01, 0x01,                                    /* call 1: remote */
    };
    modem_call_t c[4];
    CHECK_EQ(qmi_parse_calls(ind, sizeof ind, 0x01, 0x10, c, 4), 1);
    CHECK_EQ(c[0].state, 5);
    CHECK_EQ(c[0].alerting, 2);
    CHECK(!strcmp(c[0].number, "112"));
    CHECK_EQ(qmi_parse_calls(ind, sizeof ind - 6, 0x01, 0x10, c, 4), 1);
    CHECK_EQ(c[0].alerting, 0);
}
