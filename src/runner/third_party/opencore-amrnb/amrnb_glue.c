/* el71-native: decoder and encoder halves of opencore's amrnb/wrapper.cpp (that file includes the encoder headers unconditionally) */
#include <sp_dec.h>
#include <amrdecode.h>
#include "interf_dec.h"

void *Decoder_Interface_init(void)
{
    void *ptr = NULL;
    GSMInitDecode(&ptr, (int8 *)"Decoder");
    return ptr;
}

void Decoder_Interface_exit(void *state) { GSMDecodeFrameExit(&state); }

/* in: one storage-format (RFC 4867 octet) frame, header byte first; out: 160 samples */
void Decoder_Interface_Decode(void *state, const unsigned char *in, short *out, int bfi)
{
    unsigned char type = (in[0] >> 3) & 0x0f;
    in++;
    if (bfi) type = AMR_NO_DATA;
    AMRDecode(state, (enum Frame_Type_3GPP)type, (UWord8 *)in, out, MIME_IETF);
}

/* el71-native: encoder half of amrnb/wrapper.cpp (the stub DSP's voice recorder, dev/dsp_audio.c) */
#include <stdlib.h>
#include <amrencode.h>
#define AMRNB_WRAPPER_INTERNAL
#include "interf_enc.h"

struct encoder_state {
    void *encCtx;
    void *pidSyncCtx;
};

void *Encoder_Interface_init(int dtx)
{
    struct encoder_state *state = (struct encoder_state *)malloc(sizeof(struct encoder_state));
    if (!state) return NULL;
    AMREncodeInit(&state->encCtx, &state->pidSyncCtx, dtx);
    return state;
}

void Encoder_Interface_exit(void *s)
{
    struct encoder_state *state = (struct encoder_state *)s;
    AMREncodeExit(&state->encCtx, &state->pidSyncCtx);
    free(state);
}

/* 160 samples 8 kHz -> one storage-format frame (header byte first); returns its size in bytes */
int Encoder_Interface_Encode(void *s, enum Mode mode, const short *speech, unsigned char *out, int forceSpeech)
{
    struct encoder_state *state = (struct encoder_state *)s;
    enum Frame_Type_3GPP frame_type = (enum Frame_Type_3GPP)mode;
    int ret = AMREncode(state->encCtx, state->pidSyncCtx, mode, (Word16 *)speech, out, &frame_type, AMR_TX_IETF);
    out[0] |= 0x04;
    return ret;
}
