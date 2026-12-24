// Compare the trimmed audio decoder (elv_audio) with full libopus.
//
//   cmpa input.ela [libopus_output.pcm]
#include "elv_audio.h"
#include "opus.h"

#include <stdio.h>
#include <stdlib.h>

int main(int argc, char** argv) {
  FILE* in = fopen(argv[1], "rb");
  FILE* out = argc > 2 ? fopen(argv[2], "wb") : 0;
  unsigned char header[16], packet[1500];
  fread(header, 1, 16, in);
  const int packet_count = header[8] | header[9] << 8 | header[10] << 16;

  int error;
  OpusDecoder* reference = opus_decoder_create(48000, 1, &error);
  void* state = malloc(elva_size());
  printf("state %d bytes init %d\n", elva_size(), elva_init(state));

  short expected[ELVA_SAMPLES], actual[ELVA_SAMPLES];
  int failures = 0, max_diff = 0;
  for (int i = 0; i < packet_count; i++) {
    unsigned char length[2];
    fread(length, 1, 2, in);
    const int size = length[0] | length[1] << 8;
    fread(packet, 1, size, in);

    const int expected_samples = opus_decode(reference, packet, size, expected, ELVA_SAMPLES, 0);
    if (out) fwrite(expected, 2, ELVA_SAMPLES, out);
    if (!(packet[0] & 128)) continue;  // not CELT; elv_audio does not support it
    const int actual_samples = elva_decode(state, packet, size, actual);
    if (expected_samples != ELVA_SAMPLES || actual_samples != ELVA_SAMPLES) failures++;
    for (int k = 0; k < ELVA_SAMPLES; k++) {
      const int diff = abs(expected[k] - actual[k]);
      if (diff > max_diff) max_diff = diff;
    }
  }
  printf("%d frames, errors %d, largest difference from full libopus %d\n", packet_count, failures, max_diff);
}
