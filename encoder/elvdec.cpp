// PC test decoder: uses the same elv_dec.h as the ESP32 and compares the output with the original.
//
//   elvdec input.elv original.y4m [output.y4m [audio.ela]]        write - for any you don't want
#include "elv_dec.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>

typedef std::vector<uint8_t> Bytes;

static double psnr(double squared_error, double samples) {
  return 10 * log10(65025. * samples / squared_error);
}

static bool read_file(const char* path, Bytes& data) {
  FILE* f = fopen(path, "rb");
  if (!f) return false;
  fseek(f, 0, SEEK_END);
  data.resize(ftell(f) + 16);
  rewind(f);
  return fread(data.data(), 1, data.size() - 16, f) != 0;
}

// Takes frames in display order: compares with the original, writes Y4M if requested.
struct Output {
  int W, H;
  FILE* original = nullptr;
  FILE* y4m = nullptr;
  int compared = 0;
  double error[3] = {0};  // Y, U, V
  double min_psnr = 99;

  void frame(const Bytes& decoded) {
    if (y4m) {
      fprintf(y4m, "FRAME\n");
      fwrite(decoded.data(), 1, decoded.size(), y4m);
    }
    char line[512];
    Bytes source(decoded.size());
    if (!original || !fgets(line, 512, original)) return;
    if (fread(source.data(), 1, source.size(), original) != source.size()) return;
    double luma_error = 0;
    const int luma = W * H;
    for (int k = 0; k < (int)source.size(); k++) {
      const int diff = source[k] - decoded[k];
      (k < luma ? luma_error : error[k < luma * 5 / 4 ? 1 : 2]) += diff * diff;
    }
    error[0] += luma_error;
    min_psnr = fmin(min_psnr, psnr(fmax(luma_error, 1), luma));
    compared++;
  }
};

int main(int argc, char** argv) {
  Bytes file;
  elv::FileHeader header;
  if (argc < 3 || !read_file(argv[1], file) || file.size() < elv::FILE_HDR ||
      !elv::read_file_header(file.data(), header)) {
    puts("elvdec input.elv original.y4m|- [output.y4m|- [audio.ela]]");
    return 1;
  }
  const int W = header.W, H = header.H, frame_bytes = W * H * 3 / 2;

  static elv::Work work;
  elv::Decoder decoder;
  uint8_t* slots[elv::NREF];
  for (auto& slot : slots) slot = (uint8_t*)aligned_alloc(64, (elv::slot_bytes(W, H) + 63) & ~63);
  decoder.init(&work, W, H, slots);

  Output output = {W, H};
  char line[512];
  if (strcmp(argv[2], "-")) {
    output.original = fopen(argv[2], "rb");
    if (!output.original || !fgets(line, 512, output.original)) return 1;
  }
  if (argc > 3 && strcmp(argv[3], "-")) {
    output.y4m = fopen(argv[3], "wb");
    fprintf(output.y4m, "YUV4MPEG2 W%d H%d F%d:%d Ip A1:1 C420jpeg\n", W, H, header.fps_num, header.fps_den);
  }

  // Frames arrive in decode order; those not yet due wait in `waiting`.
  std::map<int, Bytes> waiting;
  int next = 0;
  size_t pos = elv::FILE_HDR;
  Bytes audio;
  uint32_t audio_packets = 0;
  for (uint32_t i = 0; i < header.frames; i++) {
    elv::GroupHeader group;
    if (pos + elv::GROUP_HDR < file.size() && elv::read_group_header(&file[pos], group)) {
      const size_t start = pos + elv::GROUP_HDR;
      pos = elv::skip_group_header(&file[pos], file.size() - pos) - file.data();
      if (pos >= start) audio.insert(audio.end(), &file[start], &file[pos]);
      if (group.packet_count && group.first_packet != audio_packets) printf("WARNING: audio packet %u missing\n", audio_packets);
      audio_packets += group.packet_count;
    }
    const auto info = decoder.decode(&file[pos], file.size() - 16 - pos);
    if (!info.ok) {
      printf("corrupt frame %u\n", i);
      return 1;
    }
    pos += info.size + elv::HDR;
    waiting[info.disp].resize(frame_bytes);
    elv::untile_frame(waiting[info.disp].data(), slots[info.store], W, H);
    for (; !waiting.empty() && waiting.begin()->first == next; next++) {
      output.frame(waiting.begin()->second);
      waiting.erase(waiting.begin());
    }
  }
  if (output.y4m) fclose(output.y4m);
  if (!waiting.empty() || pos != header.index_offset) printf("WARNING: missing frame or wrong index position\n");

  if (argc > 4) {  // header: audio_enc/elvaenc.c
    const uint8_t ela[16] = {
      'E', 'L', 'A', '1', 0x80, 0xBB, 0, 0, uint8_t(audio_packets), uint8_t(audio_packets >> 8),
      uint8_t(audio_packets >> 16), uint8_t(audio_packets >> 24), uint8_t(header.audio_skip),
      uint8_t(header.audio_skip >> 8), 1, uint8_t(header.audio_packet_ms),
    };
    FILE* f = fopen(argv[4], "wb");
    if (!f || fwrite(ela, 1, 16, f) != 16 || fwrite(audio.data(), 1, audio.size(), f) != audio.size() || fclose(f)) {
      puts("cannot write audio");
      return 1;
    }
  }

  const double samples = double(output.compared) * W * H, *error = output.error;
  printf("DEC %u frames, %u audio packets, kbps %.1f", header.frames, audio_packets, (pos - audio.size()) * 8. * header.fps_num / header.fps_den / header.frames / 1000);
  if (output.compared)
    printf(" Y %.2f U %.2f V %.2f YUV %.2f minY %.2f", psnr(error[0], samples), psnr(error[1], samples / 4),
           psnr(error[2], samples / 4), psnr(error[0] + error[1] + error[2], samples * 1.5), output.min_psnr);
  puts("");
}
