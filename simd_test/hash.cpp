// Decode the file with the plain C++ decoder and print a 32-bit hash of each frame.
//
//   hash input.elv
#include "elv_dec.h"

#include <cstdio>
#include <cstdlib>
#include <vector>

int main(int argc, char** argv) {
  FILE* f = fopen(argv[1], "rb");
  std::vector<uint8_t> file(200000000);
  file.resize(fread(file.data(), 1, file.size(), f) + 16);
  elv::FileHeader header;
  if (!elv::read_file_header(file.data(), header)) {
    puts("not an ELV3 or ELV4 file");
    return 1;
  }
  const int W = header.W, H = header.H, frame_count = header.frames;
  const int frame_words = W * H * 3 / 2 / 4;

  static elv::Work work;
  elv::Decoder decoder;
  uint8_t* slots[elv::NREF];
  for (auto& slot : slots) slot = (uint8_t*)aligned_alloc(64, (elv::slot_bytes(W, H) + 63) & ~63);
  decoder.init(&work, W, H, slots);

  const uint8_t* data = &file[elv::FILE_HDR];
  for (int i = 0; i < frame_count; i++) {
    data = elv::skip_group_header(data);
    auto info = decoder.decode(data);
    data += info.size + elv::HDR;
    uint32_t hash = 0;
    const elv::PixelWord* words = (elv::PixelWord*)slots[info.store];
    for (int k = 0; k < frame_words; k++) hash = hash * 31 + words[k];
    printf("%08x\n", hash);
  }
}
