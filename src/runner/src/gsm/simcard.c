/* SPDX-License-Identifier: GPL-2.0-or-later */
/* simcard.c — virtual GSM 11.11 SIM card (simcard.h).
 * Card file system and commands: qemu pmb887x-emu hw/smartcard/gsm-sim.c + gsm-sim-fs.c (copied unchanged into
 * src/gsm/), file table and command dispatch taken from gsmnet/vsim/src/vsim.c (ran on a real EL71, 2026-11-20).
 * Changes against vsim: identity from --sim (not IMEI-derived 001-01), EF SPN added, ADN 100 / SMS 20 records,
 * optional persistence of the writable files (file=PATH), host heap. */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "qemu/osdep.h"
#include "hw/smartcard/gsm11.h"
#include "hw/smartcard/iso7816.h"
#include "gsm-sim-fs.h"
#include "gsm-test-algorithm.h"
#include "simcard.h"
#include "log.h"

#define ADN_RECORDS 100
#define SMS_RECORDS 20
#define DIAL_REC 28           /* 14 alpha + 14 number part */
#define DIAL_ALPHA 14
#define SMS_REC 176
#define SMSP_REC 42

#define ACC_RA_UC1   { 0x01, 0xF0, 0x44 }
#define ACC_RA_UADM  { 0x04, 0xF0, 0x44 }
#define ACC_R1_U1    { 0x11, 0xF0, 0x44 }
#define ACC_R1_U2    { 0x12, 0xF0, 0x44 }
#define ACC_R1_UADM  { 0x14, 0xF0, 0x44 }
#define ACC_R1_U2_I1 { 0x12, 0x10, 0x44 }
#define ACC_ADN      { 0x11, 0xF0, 0x22 }
#define ACC_LOCI     { 0x11, 0xF0, 0x14 }
#define ACC_IMSI     { 0x14, 0xF0, 0x14 }

enum {
    EF_ICCID = 0x2FE2, DF_TELECOM = 0x7F10, DF_GSM = 0x7F20,
    EF_ADN = 0x6F3A, EF_FDN = 0x6F3B, EF_SMS = 0x6F3C, EF_CCP = 0x6F3D, EF_MSISDN = 0x6F40, EF_SMSP = 0x6F42,
    EF_SMSS = 0x6F43, EF_LND = 0x6F44, EF_EXT1 = 0x6F4A, EF_EXT2 = 0x6F4B,
    EF_LP = 0x6F05, EF_IMSI = 0x6F07, EF_KC = 0x6F20, EF_PLMNSEL = 0x6F30, EF_HPLMN = 0x6F31, EF_ACMMAX = 0x6F37,
    EF_SST = 0x6F38, EF_ACM = 0x6F39, EF_PUCT = 0x6F41, EF_CBMI = 0x6F45, EF_SPN = 0x6F46, EF_KCGPRS = 0x6F52,
    EF_LOCIGPRS = 0x6F53, EF_BCCH = 0x6F74, EF_ACC = 0x6F78, EF_FPLMN = 0x6F7B, EF_LOCI = 0x6F7E, EF_AD = 0x6FAD,
    EF_PHASE = 0x6FAE,
};

static const uint8_t ATR[] = { 0x3B, 0x10, 0x95 };
static const uint8_t KC[] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x07 };
static const uint8_t ACMMAX[] = { 0, 0, 0 };
/* GSM 11.11 SST (qemu card): CHV1 disable, ADN, FDN, SMS, AoC, CCP, PLMNsel, MSISDN, EXT1, EXT2, SMSP, LND, CBMI,
 * GPRS; service 17 (SPN, byte 5 bits 1-2) added */
static const uint8_t SST[] = { 0xFF, 0x3F, 0xFF, 0x0F, 0x03, 0x00, 0x30, 0x03, 0x00, 0x0C };
static const uint8_t ACC[] = { 0x00, 0x01 };
static const uint8_t LOCI[] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x01 };
static const uint8_t LOCIGPRS[] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x01 };
static const uint8_t PHASE[] = { 0x03 };
/* SMSP: no parameters but an empty SC address (EL71 asks the user for the centre number; the modem bridge sends
 * with the real SIM's own SMSC anyway) */
static const uint8_t SMSP[SMSP_REC] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFD,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0x03, 0x91, 0x21, 0x43, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

#define F(i, p, st, ...) { .id = (i), .parent_id = (p), .structure = (st), __VA_ARGS__ }
static const GSMSimFileDefinition FILES[] = {
    { .id = GSM_SIM_FS_MF_ID, .structure = GSM_SIM_FILE_MF },
    F(EF_ICCID, GSM_SIM_FS_MF_ID, GSM_SIM_FILE_TRANSPARENT, .size = 10, .fill = 0xFF, .access = ACC_RA_UADM, .generated = true),
    F(DF_GSM, GSM_SIM_FS_MF_ID, GSM_SIM_FILE_DF),
    F(DF_TELECOM, GSM_SIM_FS_MF_ID, GSM_SIM_FILE_DF),

    F(EF_LP, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = 7, .fill = 0xFF, .access = ACC_RA_UC1),
    F(EF_IMSI, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = 9, .fill = 0xFF, .access = ACC_IMSI, .generated = true),
    F(EF_KC, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = sizeof KC, .content = KC, .access = ACC_R1_U1),
    F(EF_PLMNSEL, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = 48, .fill = 0xFF, .access = ACC_RA_UC1),
    F(EF_HPLMN, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = 1, .fill = 0xFF, .access = ACC_R1_UADM),
    F(EF_ACMMAX, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = sizeof ACMMAX, .content = ACMMAX, .access = ACC_R1_U2),
    F(EF_SST, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = sizeof SST, .content = SST, .access = ACC_R1_UADM),
    F(EF_ACM, DF_GSM, GSM_SIM_FILE_CYCLIC, .size = 10 * 3, .record_size = 3, .access = ACC_R1_U2_I1),
    F(EF_PUCT, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = 5, .fill = 0xFF, .access = ACC_R1_U2),
    F(EF_CBMI, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = 20, .fill = 0xFF, .access = ACC_R1_U1),
    F(EF_SPN, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = 17, .fill = 0xFF, .access = ACC_RA_UADM, .generated = true),
    F(EF_KCGPRS, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = sizeof KC, .content = KC, .access = ACC_R1_U1),
    F(EF_LOCIGPRS, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = sizeof LOCIGPRS, .content = LOCIGPRS, .access = ACC_R1_U1),
    F(EF_BCCH, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = 16, .fill = 0xFF, .access = ACC_R1_U1),
    F(EF_ACC, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = sizeof ACC, .content = ACC, .access = ACC_R1_UADM),
    F(EF_FPLMN, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = 12, .fill = 0xFF, .access = ACC_R1_U1),
    F(EF_LOCI, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = sizeof LOCI, .content = LOCI, .access = ACC_LOCI),
    F(EF_AD, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = 4, .access = ACC_RA_UADM, .generated = true),
    F(EF_PHASE, DF_GSM, GSM_SIM_FILE_TRANSPARENT, .size = sizeof PHASE, .content = PHASE, .access = ACC_RA_UADM),

    F(EF_ADN, DF_TELECOM, GSM_SIM_FILE_LINEAR_FIXED, .size = ADN_RECORDS * DIAL_REC, .record_size = DIAL_REC, .fill = 0xFF, .access = ACC_ADN),
    F(EF_FDN, DF_TELECOM, GSM_SIM_FILE_LINEAR_FIXED, .size = 10 * DIAL_REC, .record_size = DIAL_REC, .fill = 0xFF, .access = ACC_R1_U2),
    F(EF_SMS, DF_TELECOM, GSM_SIM_FILE_LINEAR_FIXED, .size = SMS_RECORDS * SMS_REC, .record_size = SMS_REC, .fill = 0xFF, .access = ACC_R1_U1),
    F(EF_CCP, DF_TELECOM, GSM_SIM_FILE_LINEAR_FIXED, .size = 10 * 14, .record_size = 14, .fill = 0xFF, .access = ACC_R1_U1),
    F(EF_MSISDN, DF_TELECOM, GSM_SIM_FILE_LINEAR_FIXED, .size = DIAL_REC, .record_size = DIAL_REC, .fill = 0xFF, .access = ACC_R1_U1, .generated = true),
    F(EF_SMSP, DF_TELECOM, GSM_SIM_FILE_LINEAR_FIXED, .size = SMSP_REC, .record_size = SMSP_REC, .content = SMSP, .access = ACC_R1_U1),
    F(EF_SMSS, DF_TELECOM, GSM_SIM_FILE_TRANSPARENT, .size = 2, .fill = 0xFF, .access = ACC_R1_U1),
    F(EF_LND, DF_TELECOM, GSM_SIM_FILE_CYCLIC, .size = 10 * DIAL_REC, .record_size = DIAL_REC, .fill = 0xFF, .access = ACC_R1_U1),
    F(EF_EXT1, DF_TELECOM, GSM_SIM_FILE_LINEAR_FIXED, .size = 10 * 13, .record_size = 13, .fill = 0xFF, .access = ACC_R1_U1),
    F(EF_EXT2, DF_TELECOM, GSM_SIM_FILE_LINEAR_FIXED, .size = 5 * 13, .record_size = 13, .fill = 0xFF, .access = ACC_R1_U2),
};
#define NFILES (sizeof FILES / sizeof FILES[0])

static struct {
    bool configured, present, dirty;
    bool imsi_from_modem;       /* imsi=modem: MCC/MNC of the Nokia's network + test MSIN 0000000001 */
    bool adn_from_modem;        /* adn=modem: copy the real SIM's phonebook (read only) into empty ADN records */
    GSMSimFS fs;
    uint8_t ki[16];
    char imsi[16], iccid[21], msisdn[21], spn[17], pin[9], file[256];
    unsigned mnc_len;
    ISO7816Response rsp;
    uint8_t cmd[ISO7816_MAX_COMMAND_SIZE];
    unsigned apdus, updates;
} sc;

static GSMSimFile *ef(uint16_t id, uint16_t parent) { return gsm_sim_fs_find(&sc.fs, id, parent); }

const char *simcard_mask(const char *d, char *buf, unsigned size)
{
    unsigned n = strlen(d);
    snprintf(buf, size, "%s", d);
    if (n > 9)
        for (unsigned i = 5; i + 4 < n && i < size - 1; i++) buf[i] = 'x';
    return buf;
}

static bool all_digits(const char *s, unsigned lo, unsigned hi)
{
    unsigned n = strlen(s);
    if (n < lo || n > hi) return false;
    for (unsigned i = 0; i < n; i++) if (s[i] < '0' || s[i] > '9') return false;
    return true;
}

/* BCD number into a dialling-number record tail: len, TON/NPI, 10 bytes BCD, CCP FF, EXT FF */
static void encode_number(uint8_t *p, const char *num)
{
    uint8_t ton = 0x81;
    memset(p, 0xFF, 14);
    if (*num == '+') { ton = 0x91; num++; }
    unsigned n = 0;
    uint8_t bcd[10];
    memset(bcd, 0xFF, sizeof bcd);
    for (; *num && n < 20; num++) {
        int v;
        if (*num >= '0' && *num <= '9') v = *num - '0';
        else if (*num == '*') v = 0xA;
        else if (*num == '#') v = 0xB;
        else continue;
        bcd[n / 2] = (n & 1) ? (uint8_t)((bcd[n / 2] & 0x0F) | v << 4) : (uint8_t)(0xF0 | v);
        n++;
    }
    if (!n) return;
    p[0] = 1 + (n + 1) / 2;
    p[1] = ton;
    memcpy(p + 2, bcd, 10);
}

static void put_identity(void)
{
    /* IMSI: length 8, first byte = digit1 << 4 | 9 (odd, IMSI) */
    GSMSimFile *f = ef(EF_IMSI, DF_GSM);
    uint8_t *e = f->data;
    e[0] = 8;
    e[1] = (uint8_t)((sc.imsi[0] - '0') << 4 | 0x09);
    for (int d = 1; d < 15; d += 2) e[2 + d / 2] = (uint8_t)((sc.imsi[d] - '0') | (sc.imsi[d + 1] - '0') << 4);
    f = ef(EF_AD, DF_GSM);
    memset(f->data, 0, 4);
    f->data[3] = (uint8_t)sc.mnc_len;
    /* ICCID: swapped-nibble BCD, F padding */
    f = ef(EF_ICCID, GSM_SIM_FS_MF_ID);
    memset(f->data, 0xFF, 10);
    for (unsigned i = 0; sc.iccid[i] && i < 20; i++) {
        uint8_t v = (uint8_t)(sc.iccid[i] - '0');
        f->data[i / 2] = (i & 1) ? (uint8_t)((f->data[i / 2] & 0x0F) | v << 4) : (uint8_t)(0xF0 | v);
    }
    f = ef(EF_SPN, DF_GSM);
    memset(f->data, 0xFF, 17);
    if (sc.spn[0]) { f->data[0] = 0x00; memcpy(f->data + 1, sc.spn, strlen(sc.spn)); }   /* SPN only, as the Nokia shows */
    f = ef(EF_MSISDN, DF_TELECOM);
    memset(f->data, 0xFF, DIAL_REC);
    if (sc.msisdn[0]) encode_number(f->data + DIAL_ALPHA, sc.msisdn);
}

/* ---------------------------------------------------------------- persistence (file=PATH) */
#define SAVE_MAGIC "EL71SIM1"
static bool persistent(const GSMSimFile *f)
{
    const GSMSimFileDefinition *d = f->definition;
    return f->data && d->size && !d->generated && (d->access[0] & 0x0F) < 4;   /* updatable by the phone */
}
void simcard_save(void)
{
    if (!sc.file[0] || !sc.dirty) return;
    char tmp[300];
    snprintf(tmp, sizeof tmp, "%s.tmp", sc.file);
    FILE *o = fopen(tmp, "wb");
    if (!o) { LOGW("sim", "card file %s: %s", tmp, strerror(errno)); return; }
    fwrite(SAVE_MAGIC, 1, 8, o);
    for (size_t i = 0; i < sc.fs.files_count; i++) {
        GSMSimFile *f = &sc.fs.files[i];
        if (!persistent(f)) continue;
        uint16_t h[3] = { f->definition->id, f->definition->parent_id, f->size };
        fwrite(h, sizeof h, 1, o);
        fwrite(f->data, 1, f->size, o);
    }
    if (fclose(o) == 0 && rename(tmp, sc.file) == 0) sc.dirty = false;
    else LOGW("sim", "card file %s not saved", sc.file);
}
static void load(void)
{
    FILE *in = fopen(sc.file, "rb");
    if (!in) return;
    char m[8];
    unsigned n = 0;
    if (fread(m, 1, 8, in) == 8 && !memcmp(m, SAVE_MAGIC, 8)) {
        uint16_t h[3];
        while (fread(h, sizeof h, 1, in) == 1) {
            GSMSimFile *f = ef(h[0], h[1]);
            uint8_t buf[0x10000];
            if (fread(buf, 1, h[2], in) != h[2]) break;
            if (f && persistent(f) && f->size == h[2]) { memcpy(f->data, buf, h[2]); n++; }
        }
    }
    fclose(in);
    LOGI("sim", "card file %s: %u files restored", sc.file, n);
}

/* ---------------------------------------------------------------- configuration */
static int build(void)
{
    if (sc.fs.files) gsm_sim_fs_destroy(&sc.fs);
    gsm_sim_fs_init(&sc.fs, FILES, NFILES);
    GSMSimFile *sms = ef(EF_SMS, DF_TELECOM);
    for (unsigned off = 0; off < sms->size; off += SMS_REC) sms->data[off] = 0x00;   /* free records */
    put_identity();
    if (sc.file[0]) load();
    GSMSimCHV *c[2] = { &sc.fs.chv1, &sc.fs.chv2 };
    const char *pin = sc.pin[0] ? sc.pin : "0000";
    for (int i = 0; i < 2; i++) {
        memset(c[i]->value, 0xFF, GSM_SIM_FS_CHV_SIZE);
        memcpy(c[i]->value, pin, strlen(pin));
        memset(c[i]->unblock_value, 0xFF, GSM_SIM_FS_CHV_SIZE);
        memcpy(c[i]->unblock_value, "12345678", 8);
        c[i]->attempts = GSM_SIM_FS_CHV_ATTEMPTS;
        c[i]->unblock_attempts = GSM_SIM_FS_UNBLOCK_CHV_ATTEMPTS;
    }
    sc.fs.chv1_enabled = sc.pin[0] != 0;
    for (int i = 0; i < 16; i++) sc.ki[i] = (uint8_t)i;    /* qemu test key (our virtual cell does no auth) */
    return 0;
}

int simcard_configure(const char *spec)
{
    char buf[512], *save = NULL;
    if (!sc.configured) {
        snprintf(sc.imsi, sizeof sc.imsi, "999990000000001");
        snprintf(sc.iccid, sizeof sc.iccid, "98881201000000000020");
        sc.mnc_len = 2;
    }
    if (!spec || !strcmp(spec, "off")) { sc.present = false; sc.configured = true; return 0; }
    snprintf(buf, sizeof buf, "%s", spec);
    for (char *t = strtok_r(buf, ",", &save); t; t = strtok_r(NULL, ",", &save)) {
        char *v = strchr(t, '=');
        if (!v) { if (strcmp(t, "on")) { LOGE("sim", "--sim: bad item '%s'", t); return -1; } continue; }
        *v++ = 0;
        if (!strcmp(t, "imsi") && !strcmp(v, "modem")) sc.imsi_from_modem = true;
        else if (!strcmp(t, "adn") && !strcmp(v, "modem")) sc.adn_from_modem = true;
        else if (!strcmp(t, "imsi") && all_digits(v, 15, 15)) snprintf(sc.imsi, sizeof sc.imsi, "%s", v);
        else if (!strcmp(t, "mnclen") && (!strcmp(v, "2") || !strcmp(v, "3"))) sc.mnc_len = (unsigned)atoi(v);
        else if (!strcmp(t, "iccid") && all_digits(v, 10, 20)) snprintf(sc.iccid, sizeof sc.iccid, "%s", v);
        else if (!strcmp(t, "msisdn") && all_digits(v[0] == '+' ? v + 1 : v, 1, 20)) snprintf(sc.msisdn, sizeof sc.msisdn, "%s", v);
        else if (!strcmp(t, "spn") && strlen(v) <= 16) snprintf(sc.spn, sizeof sc.spn, "%s", v);
        else if (!strcmp(t, "pin") && all_digits(v, 4, 8)) snprintf(sc.pin, sizeof sc.pin, "%s", v);
        else if (!strcmp(t, "file") && *v) snprintf(sc.file, sizeof sc.file, "%s", v);
        else { LOGE("sim", "--sim: bad value for '%s'", t); return -1; }
    }
    sc.configured = sc.present = true;
    build();
    char m1[32], m2[32];
    LOGI("sim", "virtual SIM: IMSI %s (MNC %u digits), ICCID %s, PIN %s%s%s", simcard_mask(sc.imsi, m1, sizeof m1), sc.mnc_len,
         simcard_mask(sc.iccid, m2, sizeof m2), sc.pin[0] ? "on" : "off", sc.file[0] ? ", file " : "", sc.file);
    return 0;
}

bool simcard_present(void) { return sc.present; }

int simcard_set_imsi(const char *imsi, unsigned mnc_len)
{
    if (!all_digits(imsi, 15, 15) || (mnc_len != 2 && mnc_len != 3)) return -1;
    snprintf(sc.imsi, sizeof sc.imsi, "%s", imsi);
    sc.mnc_len = mnc_len;
    if (sc.present) put_identity();
    return 0;
}

int simcard_set_spn(const char *spn)
{
    if (strlen(spn) > 16) return -1;
    snprintf(sc.spn, sizeof sc.spn, "%s", spn);
    if (sc.present) put_identity();
    return 0;
}

unsigned simcard_adn_records(void) { return ADN_RECORDS; }
/* EL71_GSM=hle (gsmrr.c): EF LOCI = {TMSI, LAI, TMSI time FF, update status 00 = updated}, so MM camps in normal
 * service on a cell with this LAI without a location update.  Must run before the card is read (power-on). */
int simcard_set_loci(const uint8_t lai[5], uint32_t tmsi)
{
    if (!sc.present) return -1;
    uint8_t *p = ef(EF_LOCI, DF_GSM)->data;
    p[0] = (uint8_t)(tmsi >> 24); p[1] = (uint8_t)(tmsi >> 16); p[2] = (uint8_t)(tmsi >> 8); p[3] = (uint8_t)tmsi;
    memcpy(p + 4, lai, 5);
    p[9] = 0xFF;
    p[10] = 0x00;
    sc.dirty = true;
    return 0;
}


int simcard_set_adn(unsigned rec, const char *name, const char *number)
{
    if (!sc.present || rec < 1 || rec > ADN_RECORDS) return -1;
    uint8_t *p = ef(EF_ADN, DF_TELECOM)->data + (rec - 1) * DIAL_REC;
    memset(p, 0xFF, DIAL_REC);
    for (unsigned i = 0; name[i] && i < DIAL_ALPHA; i++) {
        unsigned char ch = (unsigned char)name[i];
        p[i] = ch < 0x80 ? ch : '?';       /* GSM default alphabet ~ ASCII for letters/digits */
        if (ch == '@') p[i] = 0x00;
    }
    encode_number(p + DIAL_ALPHA, number);
    sc.dirty = true;
    return 0;
}

void simcard_stats(unsigned *apdus, unsigned *updates)
{
    if (apdus) *apdus = sc.apdus;
    if (updates) *updates = sc.updates;
}

/* ---------------------------------------------------------------- commands */
bool simcard_wants_modem_plmn(void) { return sc.present && sc.imsi_from_modem; }
bool simcard_wants_modem_adn(void) { return sc.present && sc.adn_from_modem; }

/* one ADN record of the real SIM (alpha + 14 bytes number part, any alpha length): into the first empty record of
 * the virtual card unless that number is already there; the alpha identifier is cut to this card's 14 bytes
 * keeping its coding (GSM 7-bit, or UCS2 0x80/0x81/0x82).  1 = imported, 0 = empty record, 2 = number already
 * there, -1 = card full */
int simcard_import_adn(const uint8_t *r, unsigned len)
{
    if (!sc.present || len < 14) return 0;
    const uint8_t *num = r + len - 14;
    unsigned alen = len - 14;
    if (num[0] == 0xFF || num[0] == 0 || num[0] > 11) return 0;           /* empty record */
    GSMSimFile *f = ef(EF_ADN, DF_TELECOM);
    int empty = -1;
    for (unsigned i = 0; i < ADN_RECORDS; i++) {
        uint8_t *p = f->data + i * DIAL_REC;
        if (p[DIAL_ALPHA] == 0xFF || p[DIAL_ALPHA] == 0) { if (empty < 0) empty = (int)i; continue; }
        if (!memcmp(p + DIAL_ALPHA, num, 1u + num[0])) return 2;           /* same number already there */
    }
    if (empty < 0) return -1;
    uint8_t *p = f->data + (unsigned)empty * DIAL_REC, a[DIAL_ALPHA];
    memset(a, 0xFF, sizeof a);
    unsigned n = alen < DIAL_ALPHA ? alen : DIAL_ALPHA;
    memcpy(a, r, n);
    if (alen && r[0] == 0x80) {                                            /* UCS2 pairs: drop a cut half pair */
        if (n % 2 == 0) a[n - 1] = 0xFF;
    } else if (alen >= 3 && r[0] == 0x81) {
        if (a[1] > DIAL_ALPHA - 3) a[1] = DIAL_ALPHA - 3;
    } else if (alen >= 4 && r[0] == 0x82) {
        if (a[1] > DIAL_ALPHA - 4) a[1] = DIAL_ALPHA - 4;
    }
    memcpy(p, a, DIAL_ALPHA);
    memcpy(p + DIAL_ALPHA, num, 14);
    sc.dirty = true;
    return 1;
}

unsigned simcard_reset(uint8_t *atr, unsigned max)
{
    if (!sc.present) return 0;
    GSMSimFile *adn = ef(EF_ADN, DF_TELECOM);
    bool fdn = adn->invalidated;
    gsm_sim_fs_reset(&sc.fs);
    sc.fs.chv1.fulfilled = sc.fs.chv2.fulfilled = false;
    if (fdn) { ef(EF_IMSI, DF_GSM)->invalidated = true; ef(EF_LOCI, DF_GSM)->invalidated = true; }
    unsigned n = sizeof ATR < max ? sizeof ATR : max;
    memcpy(atr, ATR, n);
    return n;
}

static void run_gsm_algorithm(const uint8_t *c, ISO7816Response *r)
{
    uint8_t out[GSM_TEST_ALGORITHM_SRES_SIZE + GSM_TEST_ALGORITHM_KC_SIZE];
    if (c[ISO7816_OFFSET_P3] != GSM_TEST_ALGORITHM_RAND_SIZE) { iso7816_response_set_status(r, GSM11_STATUS_WRONG_LENGTH | 16); return; }
    if (sc.fs.current_directory->definition->id != DF_GSM) { iso7816_response_set_status(r, GSM11_STATUS_FILE_INCONSISTENT); return; }
    if (!gsm_sim_fs_is_chv1_granted(&sc.fs)) { iso7816_response_set_status(r, GSM11_STATUS_ACCESS_DENIED); return; }
    gsm_test_algorithm_run(sc.ki, c + ISO7816_HEADER_SIZE, out, out + GSM_TEST_ALGORITHM_SRES_SIZE);
    gsm_sim_fs_offer_response(&sc.fs, out, sizeof out, r);
}

static void execute(const uint8_t *c, ISO7816Response *r)
{
    uint8_t p1 = c[ISO7816_OFFSET_P1], p2 = c[ISO7816_OFFSET_P2], p3 = c[ISO7816_OFFSET_P3];
    uint16_t size = p3 ? p3 : ISO7816_MAX_DATA_SIZE;
    const uint8_t *d = c + ISO7816_HEADER_SIZE;
    GSMSimFS *fs = &sc.fs;
    switch (c[ISO7816_OFFSET_INS]) {
    case GSM11_INS_SELECT:
        if (p3 != 2) iso7816_response_set_status(r, GSM11_STATUS_WRONG_LENGTH);
        else gsm_sim_fs_select(fs, (uint16_t)(d[0] << 8 | d[1]), r);
        break;
    case GSM11_INS_GET_RESPONSE: gsm_sim_fs_get_response(fs, p3, r); break;
    case GSM11_INS_STATUS: gsm_sim_fs_status(fs, p3, r); break;
    case GSM11_INS_READ_BINARY: gsm_sim_fs_read_binary(fs, (uint16_t)(p1 << 8 | p2), size, r); break;
    case GSM11_INS_UPDATE_BINARY: gsm_sim_fs_update_binary(fs, (uint16_t)(p1 << 8 | p2), d, size, r); break;
    case GSM11_INS_READ_RECORD: gsm_sim_fs_read_record(fs, p1, p2, size, r); break;
    case GSM11_INS_UPDATE_RECORD: gsm_sim_fs_update_record(fs, p1, p2, d, size, r); break;
    case GSM11_INS_SEEK: gsm_sim_fs_seek(fs, p2, d, size, r); break;
    case GSM11_INS_INCREASE: gsm_sim_fs_increase(fs, d, size, r); break;
    case GSM11_INS_INVALIDATE: gsm_sim_fs_invalidate(fs, r); break;
    case GSM11_INS_REHABILITATE: gsm_sim_fs_rehabilitate(fs, r); break;
    case GSM11_INS_RUN_GSM_ALGORITHM: run_gsm_algorithm(c, r); break;
    case GSM11_INS_VERIFY_CHV: gsm_sim_fs_verify_chv(fs, p2, d, size, r); break;
    case GSM11_INS_CHANGE_CHV: gsm_sim_fs_change_chv(fs, p2, d, size, r); break;
    case GSM11_INS_DISABLE_CHV: gsm_sim_fs_disable_chv(fs, p2, d, size, r); break;
    case GSM11_INS_ENABLE_CHV: gsm_sim_fs_enable_chv(fs, p2, d, size, r); break;
    case GSM11_INS_UNBLOCK_CHV: gsm_sim_fs_unblock_chv(fs, p2, d, size, r); break;
    case GSM11_INS_TERMINAL_PROFILE: case GSM11_INS_TERMINAL_RESPONSE: case GSM11_INS_ENVELOPE:
        iso7816_response_set_status(r, GSM11_STATUS_SUCCESS);
        break;
    default:
        iso7816_response_set_status(r, GSM11_STATUS_INS_NOT_SUPPORTED);
        break;
    }
}

uint16_t simcard_apdu(const uint8_t hdr[5], const uint8_t *in, uint8_t *out, unsigned *out_len)
{
    if (out_len) *out_len = 0;
    if (!sc.present) return GSM11_STATUS_TECHNICAL_PROBLEM;
    ISO7816Response *r = &sc.rsp;
    memcpy(sc.cmd, hdr, ISO7816_HEADER_SIZE);
    memset(r, 0, sizeof *r);
    uint8_t ins = hdr[ISO7816_OFFSET_INS];
    if (in && gsm11_command_has_data(ins))
        memcpy(sc.cmd + ISO7816_HEADER_SIZE, in, hdr[ISO7816_OFFSET_P3] ? hdr[ISO7816_OFFSET_P3] : 256);
    sc.apdus++;
    if (sc.cmd[ISO7816_OFFSET_CLA] != GSM11_CLASS) iso7816_response_set_status(r, GSM11_STATUS_CLASS_NOT_SUPPORTED);
    else execute(sc.cmd, r);
    uint16_t sw = (uint16_t)(r->sw1 << 8 | r->sw2);
    if ((ins == GSM11_INS_UPDATE_BINARY || ins == GSM11_INS_UPDATE_RECORD || ins == GSM11_INS_INCREASE ||
         ins == GSM11_INS_INVALIDATE || ins == GSM11_INS_REHABILITATE) && sw == 0x9000) {
        sc.updates++;
        sc.dirty = true;
        simcard_save();
    }
    if (out && r->size) memcpy(out, r->data, r->size);
    if (out_len) *out_len = (unsigned)r->size;
    return sw;
}
