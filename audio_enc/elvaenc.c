// WAV (48 kHz, mono, 16 bit) -> .ela: standard 20 ms Opus packets.
//
//   elvaenc input.wav output.ela kbps [celt|silk]
//
// .ela format: 16-byte header, then for each packet a 2-byte length + data (little endian).
//   0-3 "ELA1" | 4-7 sample rate | 8-11 packet count | 12-13 samples to skip (encoder delay)
//   14 channels | 15 packet duration, ms
// The on-board decoder only decodes CELT packets; the silk option is for comparison.
#include "opus.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { SAMPLE_RATE = 48000, FRAME_SAMPLES = 960, MAX_PACKET = 1275 };

// From opus_private.h: forces the encoder into a single mode
enum { SET_FORCE_MODE = 11002, FORCE_SILK = 1000, FORCE_CELT = 1002 };

static unsigned read_u16(const unsigned char* p) { return p[0] | p[1] << 8; }
static unsigned read_u32(const unsigned char* p) { return read_u16(p) | p[2] << 16 | (unsigned)p[3] << 24; }

// Seek the file to the start of the audio data. Returns 0 on failure.
static int open_wav_data(FILE* f) {
  unsigned char riff[12];
  fread(riff, 1, 12, f);
  if (memcmp(riff, "RIFF", 4)) {
    puts("not a WAV file");
    return 0;
  }
  for (;;) {
    unsigned char chunk[8];
    if (fread(chunk, 1, 8, f) != 8) return 0;
    const unsigned size = read_u32(chunk + 4);
    if (!memcmp(chunk, "data", 4)) return 1;
    if (!memcmp(chunk, "fmt ", 4)) {
      unsigned char format[64];
      if (size > sizeof format) return 0;
      fread(format, 1, size, f);
      const int channels = format[2], bits = format[14];
      const int rate = format[4] | format[5] << 8 | format[6] << 16;
      if (channels != 1 || rate != SAMPLE_RATE || bits != 16) {
        puts("48 kHz mono 16 bit required");
        return 0;
      }
    } else {
      fseek(f, size + (size & 1), SEEK_CUR);
    }
  }
}

static OpusEncoder* create_encoder(int kbps, int silk) {
  int error;
  OpusEncoder* encoder = opus_encoder_create(
      SAMPLE_RATE, 1, silk ? OPUS_APPLICATION_VOIP : OPUS_APPLICATION_AUDIO, &error);
  opus_encoder_ctl(encoder, OPUS_SET_BITRATE(kbps * 1000));
  opus_encoder_ctl(encoder, OPUS_SET_COMPLEXITY(10));
  opus_encoder_ctl(encoder, OPUS_SET_VBR(1));
  opus_encoder_ctl(encoder, OPUS_SET_DTX(0));
  opus_encoder_ctl(encoder, SET_FORCE_MODE, silk ? FORCE_SILK : FORCE_CELT);
  if (silk) opus_encoder_ctl(encoder, OPUS_SET_MAX_BANDWIDTH(OPUS_BANDWIDTH_WIDEBAND));
  return encoder;
}

// Is this the format the on-board decoder requires: CELT, 20 ms, mono, single frame
static int is_supported_packet(const unsigned char* packet) {
  const int toc = packet[0];
  return (toc & 0x80) && (toc >> 3 & 3) == 3 && !(toc & 7);
}

int main(int argc, char** argv) {
  if (argc < 4) {
    puts("elvaenc input.wav output.ela kbps [celt|silk]");
    return 1;
  }
  FILE* in = fopen(argv[1], "rb");
  FILE* out = fopen(argv[2], "wb");
  const int kbps = atoi(argv[3]);
  const int silk = argc > 4 && !strcmp(argv[4], "silk");
  if (!in || !out) return 1;
  if (!open_wav_data(in)) return 1;

  OpusEncoder* encoder = create_encoder(kbps, silk);
  int skip = 0;
  opus_encoder_ctl(encoder, OPUS_GET_LOOKAHEAD(&skip));

  unsigned char header[16] = {
    'E', 'L', 'A', '1',
    SAMPLE_RATE & 255, SAMPLE_RATE >> 8 & 255, 0, 0,
    0, 0, 0, 0,  // packet count, written at the end
    (unsigned char)skip, (unsigned char)(skip >> 8),
    1, 20,
  };
  fwrite(header, 1, 16, out);

  short pcm[FRAME_SAMPLES];
  unsigned char packet[1500];
  int packet_count = 0, config_bits = 0, largest = 0;
  long total_bytes = 0;
  size_t samples;
  while ((samples = fread(pcm, 2, FRAME_SAMPLES, in)) > 0) {
    memset(pcm + samples, 0, (FRAME_SAMPLES - samples) * 2);
    const int size = opus_encode(encoder, pcm, FRAME_SAMPLES, packet, MAX_PACKET);
    if (size < 1) return 1;
    if (!silk && !is_supported_packet(packet)) {
      puts("unexpected packet");
      return 1;
    }
    const unsigned char length[2] = {(unsigned char)size, (unsigned char)(size >> 8)};
    fwrite(length, 1, 2, out);
    fwrite(packet, 1, size, out);

    config_bits |= 1 << (packet[0] >> 3);
    if (size > largest) largest = size;
    packet_count++;
    total_bytes += size + 2;
  }

  header[8] = packet_count;
  header[9] = packet_count >> 8;
  header[10] = packet_count >> 16;
  fseek(out, 0, SEEK_SET);
  fwrite(header, 1, 16, out);
  fclose(out);
  printf("%d frames, %.1f kbps, largest packet %d, config bit 0x%x\n", packet_count,
         total_bytes * 8 / (packet_count * .02) / 1000, largest, config_bits);
  return 0;
}
