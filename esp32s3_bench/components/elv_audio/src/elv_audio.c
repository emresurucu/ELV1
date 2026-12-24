#include "config.h"
#include "celt.h"
#include "elv_audio.h"

int elva_size(void) { return celt_decoder_get_size(1); }

int elva_init(void* state) {
  CELTDecoder* decoder = (CELTDecoder*)state;
  int result = celt_decoder_init(decoder, 48000, 1);
  if (result != OPUS_OK) return result;
  return celt_decoder_ctl(decoder, CELT_SET_SIGNALLING(0));
}

int elva_decode(void* state, const uint8_t* packet, int size, int16_t* pcm) {
  // Bandwidth (NB, WB, SWB, FB) -> last CELT band
  static const uint8_t end_band[4] = {13, 17, 19, 21};
  CELTDecoder* decoder = (CELTDecoder*)state;
  if (size < 1 || size > 1276) return OPUS_INVALID_PACKET;

  // First byte (TOC): 7 = CELT, 6-5 = bandwidth, 4-3 = duration (3 = 20 ms), 2 = stereo, 1-0 = frame count
  const int toc = packet[0];
  if (!(toc & 0x80) || ((toc >> 3) & 3) != 3 || (toc & 7)) return OPUS_UNIMPLEMENTED;

  if (size <= 2) {  // packet without data: silence
    memset(pcm, 0, ELVA_SAMPLES * 2);
    return ELVA_SAMPLES;
  }
  celt_decoder_ctl(decoder, CELT_SET_END_BAND(end_band[(toc >> 5) & 3]));
  return celt_decode_with_ec(decoder, packet + 1, size - 1, pcm, ELVA_SAMPLES, 0, 0);
}
