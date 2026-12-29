#include "source.h"

bool use_sd;
Source source(8192);

bool open_video(elv::FileHeader& header) {
  uint8_t b[elv::FILE_HDR];
  return (use_sd ? (source.open_file("/sd/FILM.ELV") || source.open_file("/sd/FILM/FILM.ELV")) : source.open_partition("video")) &&
         source.read(b, elv::FILE_HDR) && elv::read_file_header(b, header) && header.H <= LCD_H;
}

KeyFrame* keys;
int key_count;

bool load_key_frames(const elv::FileHeader& header) {
  const size_t bytes = header.key_count * sizeof(KeyFrame);
  keys = (KeyFrame*)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
  key_count = header.key_count;
  return keys && key_count > 0 && source.seek(header.index_offset) && source.read((uint8_t*)keys, bytes);
}

KeyFrame find_start(int target, int from) {
  int low = 0, high = key_count;  // keys[low - 1].frame <= target < keys[low].frame
  while (low < high) {
    const int middle = (low + high) / 2;
    if ((int)keys[middle].frame <= target) low = middle + 1; else high = middle;
  }
  const int before = low > 0 ? low - 1 : 0;
  const bool too_early = target > from && (int)keys[before].frame <= from && low < key_count;
  return keys[too_early ? low : before];
}
