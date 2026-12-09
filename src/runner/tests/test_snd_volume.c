/* tests/test_snd_volume.c — the stub DSP's volume model (dev/dsp_audio.c) and the Java volume on the Nokia volume
 * keys: PASIC loudspeaker amp code -> gain (Settings > Ringtones > Volume 1..5 = OBS steps 1/4/8/12/15 = PASIC
 * 98/92/8a/85/82 must give five different levels, 1.2 dB per step; before 2026-12-09 every step >= 4 was full scale), the same curve
 * for the DSP cmd 40 level, and the trim of VOL+/VOL- while a Java application's CSM is on top (fake CSM list and
 * midlet manager table in SDRAM).  `make test TESTS=snd_volume` */
#include <math.h>
#include <string.h>
#include "test.h"
#include "input.h"
#include "baseband.h"

uint32_t keypad_port(int n);
void keypad_attach(void);

static double db(int g) { return 20.0 * log10(g / 32768.0); }
#define CHECK_DB(g, want) do { double d_ = db(g); test_checks++; if (fabs(d_ - (want)) > 0.1) { test_failures++; \
    printf("  FAIL %s:%d: %s = %.2f dB, want %.2f dB\n", __FILE__, __LINE__, #g, d_, (double)(want)); } } while (0)

TEST(snd_volume_pasic_curve)
{
    /* not a loudspeaker level: mute code, voiceband 0x99, bit 7 clear */
    CHECK_EQ(dsp_audio_amp_gain(0x39, 0x39), -1);
    CHECK_EQ(dsp_audio_amp_gain(0xB9, 0xB9), -1);
    CHECK_EQ(dsp_audio_amp_gain(0x99, 0x39), -1);
    CHECK_EQ(dsp_audio_amp_gain(0x18, 0x00), -1);
    /* Ringtones > Volume 1..5 (what the firmware writes to reg 0x50) */
    static const uint8_t ui[5] = { 0x98, 0x92, 0x8A, 0x85, 0x82 };
    static const double want[5] = { -16.8, -13.2, -8.4, -3.6, 0.0 };
    int prev = 0;
    for (int i = 0; i < 5; i++) {
        int g = dsp_audio_amp_gain(ui[i], 0xB9);
        CHECK_DB(g, want[i]);
        CHECK(g > prev);                       /* every level louder than the one below */
        prev = g;
    }
    CHECK_EQ(dsp_audio_amp_gain(0x82, 0xB9), 32768);
    /* the louder of the two loudspeaker paths */
    CHECK_EQ(dsp_audio_amp_gain(0xB9, 0x92), dsp_audio_amp_gain(0x92, 0x39));
    CHECK_EQ(dsp_audio_amp_gain(0x98, 0x8A), dsp_audio_amp_gain(0x8A, 0x98));
    /* codes beyond the table end (0x00/0x01) are full scale, not louder; codes between entries in between */
    CHECK_EQ(dsp_audio_amp_gain(0x80, 0x39), 32768);
    CHECK(dsp_audio_amp_gain(0x91, 0x39) > dsp_audio_amp_gain(0x92, 0x39));
    CHECK(dsp_audio_amp_gain(0x91, 0x39) < dsp_audio_amp_gain(0x90, 0x39));
    CHECK_DB(dsp_audio_amp_gain(0x87, 0x39), -6.0);     /* step 10 */
}

TEST(snd_volume_obs_steps)
{
    /* DSP cmd 40 level = OBS step + 1; same curve as the amp: step n <-> SPEAKER_GAIN_CODES[n] */
    CHECK_EQ(dsp_audio_step_gain(0), 0);
    CHECK_EQ(dsp_audio_step_gain(-3), 0);
    CHECK_EQ(dsp_audio_step_gain(1), (unsigned)dsp_audio_amp_gain(0x98, 0x39));
    CHECK_EQ(dsp_audio_step_gain(4), (unsigned)dsp_audio_amp_gain(0x92, 0x39));
    CHECK_EQ(dsp_audio_step_gain(8), (unsigned)dsp_audio_amp_gain(0x8A, 0x39));
    CHECK_EQ(dsp_audio_step_gain(15), 32768);
    CHECK_EQ(dsp_audio_step_gain(20), 32768);
    for (int s = 2; s <= 15; s++) CHECK(dsp_audio_step_gain(s) > dsp_audio_step_gain(s - 1));
}

/* fake firmware state: CSM_root A8E90098 -> CSMQ -> csm.last = top CSM {.., constr +8, id +12};
 * midlet manager A8EBC4F8: +4 = menu isolate, +0x14 -> CSM id per isolate */
#define CSM_ROOT 0xA8E90098u
#define MIDMGR 0xA8EBC4F8u
#define FAKE 0xA8F70000u                /* free SDRAM for the fake objects */
#define W(a) (*(volatile uint32_t *)(uintptr_t)(a))
static uint32_t saved[4];
static void fake_csm(uint32_t desc, uint32_t id)
{
    uint32_t q = FAKE, csm = FAKE + 0x40, tab = FAKE + 0x80;
    memset((void *)(uintptr_t)FAKE, 0, 0xC0);
    W(q + 8) = csm; W(q + 12) = csm;       /* csm.first / csm.last */
    W(csm + 8) = desc; W(csm + 12) = id;
    W(tab + 2 * 4) = 0x0E;                 /* isolate 2: the menu (MenuContainer), CSM 0x0E */
    W(tab + 3 * 4) = 0x12;                 /* isolate 3: a game, CSM 0x12 */
    W(CSM_ROOT + 8) = q;
    W(MIDMGR + 4) = 2;
    W(MIDMGR + 0x14) = tab;
}
static int ports_idle(void) { return keypad_port(0) == 0xFFFFFFFF && keypad_port(1) == 0xFFFFFFFF && keypad_port(2) == 0xFFFFFFFF; }
static void press(int key) { key_event(key, 1); input_poll(); }
static void release(int key) { key_event(key, 0); input_poll(); }

TEST(snd_volume_java_keys)
{
    saved[0] = W(CSM_ROOT + 8); saved[1] = W(MIDMGR + 4); saved[2] = W(MIDMGR + 0x14);
    keypad_attach();
    /* the menu (a MIDlet with the Java CSM descriptor, but the menu's isolate): keys go to the firmware */
    fake_csm(0xA0C5DA40u, 0x0E);
    CHECK(!dsp_audio_java_front());
    press(EKEY_VOL_DOWN);
    CHECK(!ports_idle());
    release(EKEY_VOL_DOWN);
    CHECK(ports_idle());
    CHECK_EQ(dsp_audio_java_trim_db(), 0);
    /* a native screen with some other CSM id: also not Java */
    fake_csm(0xA0855520u, 0x12);
    CHECK(!dsp_audio_java_front());
    /* a game in front: VOL-/VOL+ are taken (the keypad never sees them) and change the trim by 3 dB */
    fake_csm(0xA0C5DA40u, 0x12);
    CHECK(dsp_audio_java_front());
    press(EKEY_VOL_DOWN);
    CHECK(ports_idle());
    release(EKEY_VOL_DOWN);
    CHECK(ports_idle());
    CHECK_EQ(dsp_audio_java_trim_db(), -3);
    CHECK_DB(dsp_audio_java_trim(32768), -3.0);
    CHECK_DB(dsp_audio_java_trim(dsp_audio_amp_gain(0x92, 0x39)), -16.2);
    CHECK_EQ(dsp_audio_java_trim(0), 0);        /* the firmware's "off" stays off */
    for (int i = 0; i < 3; i++) { press(EKEY_VOL_DOWN); release(EKEY_VOL_DOWN); }
    CHECK_EQ(dsp_audio_java_trim_db(), -12);
    /* down to the floor: -30 dB, then muted, then it stays muted */
    for (int i = 0; i < 10; i++) { press(EKEY_VOL_DOWN); release(EKEY_VOL_DOWN); }
    CHECK_EQ(dsp_audio_java_trim_db(), -99);
    CHECK_EQ(dsp_audio_java_trim(32768), 0);
    press(EKEY_VOL_UP); release(EKEY_VOL_UP);
    CHECK_EQ(dsp_audio_java_trim_db(), -30);
    /* up past 0: boosts a quiet firmware level, never above full scale, at most +12 dB */
    for (int i = 0; i < 20; i++) { press(EKEY_VOL_UP); release(EKEY_VOL_UP); }
    CHECK_EQ(dsp_audio_java_trim_db(), 12);
    CHECK_EQ(dsp_audio_java_trim(32768), 32768);
    CHECK_DB(dsp_audio_java_trim(dsp_audio_amp_gain(0x92, 0x39)), -1.2);  /* Volume 2 (-13.2 dB) + 12 dB */
    CHECK_DB(dsp_audio_java_trim(dsp_audio_amp_gain(0x98, 0x39)), -4.8);  /* Volume 1 (-16.8 dB) + 12 dB */
    CHECK_EQ(dsp_audio_java_trim(dsp_audio_amp_gain(0x8A, 0x39)), 32768);   /* Volume 3 (-8.4 dB) + 12 dB: capped */
    CHECK(ports_idle());
    /* a key pressed while Java is in front and released after it left: the release is taken too */
    press(EKEY_VOL_UP);
    fake_csm(0xA0C5DA40u, 0x0E);
    release(EKEY_VOL_UP);
    CHECK(ports_idle());
    /* back to 0 dB for the other tests */
    fake_csm(0xA0C5DA40u, 0x12);
    for (int i = 0; i < 4; i++) { press(EKEY_VOL_DOWN); release(EKEY_VOL_DOWN); }
    CHECK_EQ(dsp_audio_java_trim_db(), 0);
    CHECK_EQ(dsp_audio_java_trim(12345), 12345);
    W(CSM_ROOT + 8) = saved[0]; W(MIDMGR + 4) = saved[1]; W(MIDMGR + 0x14) = saved[2];
    memset((void *)(uintptr_t)FAKE, 0, 0xC0);
    CHECK(!dsp_audio_java_front());
}
