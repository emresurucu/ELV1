// Corrupt bitstream test; build with -fsanitize=address.
//
//   fuzz input.elv seed runs        (expects a 480x272 file)
//
// Slots are allocated at exact size so that ASan catches any out-of-bounds read or write.
// -DPIEF: tests the SIMD path (elv_pie.S must be in the current folder).
#include <initializer_list>
#ifdef PIEF
#define ELV_PIE
#endif
#include "elv_dec.h"
#ifdef PIEF
#include "pie_host.h"
#endif

#include <cstdio>
#include <cstdlib>
#include <vector>

int main(int argc, char** argv) {
#ifdef PIEF
  pie::load("elv_pie.S");
  const int pad = elv::SLOT_PAD;
#else
  const int pad = 0;  // the scalar path must not overrun even without padding
#endif
  const int W = 480, H = 272, frame_bytes = W * H * 3 / 2;
  const size_t max_bytes = 90000;  // the start of the file is enough
  const int frames_per_run = 12;

  FILE* f = fopen(argv[1], "rb");
  std::vector<uint8_t> original(4000000);
  original.resize(fread(original.data(), 1, original.size(), f));
  srand(atoi(argv[2]));
  const int runs = atoi(argv[3]);

  static elv::Work work;
  int decoded = 0, rejected = 0;
  for (int run = 0; run < runs; run++) {
    // The first run is the unmodified file; later runs change 1..60 random bytes.
    std::vector<uint8_t> file(original.begin(),
                              original.begin() + (original.size() < max_bytes ? original.size() : max_bytes));
    const int corrupted = run ? 1 + rand() % 60 : 0;
    for (int i = 0; i < corrupted; i++) {
      const uint8_t value = rand();
      file[elv::FILE_HDR + rand() % (file.size() - elv::FILE_HDR)] = value;
    }

    uint8_t* slots[elv::NREF];
    for (auto& slot : slots) {
      slot = (uint8_t*)aligned_alloc(64, frame_bytes + pad);
      for (int i = 0; i < frame_bytes; i++) slot[i] = i;
    }
    elv::Decoder decoder;
    decoder.init(&work, W, H, slots);

    size_t pos = elv::FILE_HDR;
    for (int k = 0; k < frames_per_run && pos < file.size(); k++) {
      pos = elv::skip_group_header(&file[pos], file.size() - pos) - file.data();
      auto info = decoder.decode(&file[pos], file.size() - pos);
      if (!info.ok) {
        rejected++;
        break;
      }
      decoded++;
      pos += elv::HDR + info.size;
    }
    for (auto slot : slots) free(slot);
  }
  printf("decoded %d rejected %d\n", decoded, rejected);
}
