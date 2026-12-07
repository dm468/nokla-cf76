/* p_gsmstubs.c — el71-native: the GSM-only DSP peripherals (baseband, cipher, channel decoder, equalizer, modulator)
 * of pmb887x-emu are not ported (no RF on the Nokia).  They become plain register files (unknown_create) that never
 * take cycles or raise interrupts.  The rest of the bus code is unchanged. */
#include "dsp_compat.h"
#include "p_internal.h"

dsp_device_t *baseband_create(const pmb887x_dsp_peripheral_config_t *c, const DebugChannel *p, dsp_device_t *i,
                              const dsp_host_t *h) { return unknown_create(c, p); }
void baseband_set_signal(dsp_device_t *d, pmb887x_dsp_gsm_signal_t s, bool l, int64_t t) {}
void baseband_set_iq_bus(dsp_device_t *d, IQBus *b) {}
void baseband_advance(dsp_device_t *d) {}
bool baseband_is_active(const dsp_device_t *d) { return false; }

dsp_device_t *chdec_create(const pmb887x_dsp_peripheral_config_t *c, const DebugChannel *p, dsp_device_t *i)
{ return unknown_create(c, p); }
void chdec_advance(dsp_device_t *d, size_t n) {}
bool chdec_is_active(const dsp_device_t *d) { return false; }
uint16_t chdec_external_read(dsp_device_t *d) { return 0; }
void chdec_external_write(dsp_device_t *d, uint16_t v) {}

dsp_device_t *cipher_create(const pmb887x_dsp_peripheral_config_t *c, const DebugChannel *p, dsp_device_t *i,
                            const dsp_host_t *h) { return unknown_create(c, p); }
void cipher_set_clock_hz(dsp_device_t *d, uint32_t f) {}
void cipher_update_time(dsp_device_t *d) {}

dsp_device_t *equalizer_create(const pmb887x_dsp_peripheral_config_t *c, const DebugChannel *p, dsp_device_t *i)
{ return unknown_create(c, p); }
void equalizer_advance(dsp_device_t *d, size_t n) {}
bool equalizer_is_active(const dsp_device_t *d) { return false; }
uint16_t equalizer_external_read(dsp_device_t *d) { return 0; }
void equalizer_external_write(dsp_device_t *d, uint16_t v) {}

dsp_device_t *modulator_create(const pmb887x_dsp_peripheral_config_t *c, const DebugChannel *p, dsp_device_t *i,
                               const dsp_host_t *h) { return unknown_create(c, p); }
uint16_t modulator_ram_stored_bits(uint16_t hw) { return hw == PMB887X_DSP_HW_VERSION_E101 ? 0x000F : 0x0001; }
void modulator_set_codon(dsp_device_t *d, bool l, int64_t t) {}
void modulator_set_iq_bus(dsp_device_t *d, IQBus *b) {}
void modulator_commit_transmit(dsp_device_t *d, int64_t t) {}
void modulator_set_clock_hz(dsp_device_t *d, uint32_t f) {}
void modulator_set_ms_clock_hz(dsp_device_t *d, uint32_t f) {}
void modulator_advance(dsp_device_t *d, size_t n) {}
size_t modulator_get_cycles_until_interrupt(const dsp_device_t *d) { return SIZE_MAX; }
bool modulator_is_active(const dsp_device_t *d) { return false; }
