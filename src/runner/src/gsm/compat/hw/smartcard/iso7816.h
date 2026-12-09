/* Subset of qemu include/hw/smartcard/iso7816.h used by the GSM SIM file system. */
#ifndef VSIM_COMPAT_ISO7816_H
#define VSIM_COMPAT_ISO7816_H
#include "qemu/osdep.h"

#define ISO7816_HEADER_SIZE 5
#define ISO7816_MAX_DATA_SIZE 256
#define ISO7816_MAX_COMMAND_SIZE (ISO7816_HEADER_SIZE + ISO7816_MAX_DATA_SIZE)

enum {
    ISO7816_OFFSET_CLA,
    ISO7816_OFFSET_INS,
    ISO7816_OFFSET_P1,
    ISO7816_OFFSET_P2,
    ISO7816_OFFSET_P3,
};

typedef struct ISO7816Response {
    uint8_t data[ISO7816_MAX_DATA_SIZE];
    size_t size;
    uint8_t sw1;
    uint8_t sw2;
} ISO7816Response;

static inline void iso7816_response_set_status(ISO7816Response *response, uint16_t status)
{
    response->sw1 = (uint8_t)(status >> 8);
    response->sw2 = (uint8_t)status;
}
#endif
