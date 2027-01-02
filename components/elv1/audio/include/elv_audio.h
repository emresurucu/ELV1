// ELV audio decoder: the CELT-only, mono, 20 ms, 48 kHz subset of standard Opus packets.
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { ELVA_SAMPLES = 960 };  // samples per packet

// Size of the state memory in bytes. It must be in internal SRAM.
int elva_size(void);

// Initialize the state. 0 = OK.
int elva_init(void* state);

// Decode one packet and write ELVA_SAMPLES samples to pcm.
// Returns the sample count; < 0 = unsupported or corrupt packet.
int elva_decode(void* state, const uint8_t* packet, int size, int16_t* pcm);

#ifdef __cplusplus
}
#endif
