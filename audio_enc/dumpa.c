// Decode an .ela file with elv_audio and write it as raw PCM (48 kHz, mono, 16 bit).
//
//   dumpa input.ela output.pcm
#include "elv_audio.h"

#include <stdio.h>
#include <stdlib.h>

int main(int argc, char** argv) {
  FILE* in = fopen(argv[1], "rb");
  FILE* out = fopen(argv[2], "wb");
  unsigned char header[16], packet[1500];
  fread(header, 1, 16, in);
  int remaining = header[8] | header[9] << 8;

  void* state = malloc(elva_size());
  elva_init(state);
  short pcm[ELVA_SAMPLES];
  while (remaining--) {
    unsigned char length[2];
    fread(length, 1, 2, in);
    const int size = length[0] | length[1] << 8;
    fread(packet, 1, size, in);
    elva_decode(state, packet, size, pcm);
    fwrite(pcm, 2, ELVA_SAMPLES, out);
  }
}
