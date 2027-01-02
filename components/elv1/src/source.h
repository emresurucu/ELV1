// The film file: sequential reads and the seek index.
#pragma once
#include "elv1.h"

#include "elv_dec.h"
#include "esp_partition.h"

// Reads a file, a flash partition or whatever config.read() provides, in parts of config.read_bytes.
class Source {
 public:
  esp_err_t open(const elv_config_t& config, elv_stats_t& stats);
  void close();
  bool seek(uint32_t offset);
  void skip(size_t n);
  bool read(uint8_t* out, size_t n);  // false unless all n bytes can be read

 private:
  int fill();

  const elv_config_t* config_;
  elv_stats_t* stats_;
  int fd_;
  const uint8_t* mapped_;  // flash
  size_t mapped_bytes_;
  esp_partition_mmap_handle_t map_;
  uint8_t* buffer_;
  uint32_t offset_;  // in the file, of the next part (flash: of the next byte)
  size_t pos_, filled_;
};

// Decoding can start only at group starts (I frames, at most ~10 seconds apart). Their offsets are in
// the file index; a group carries its own audio, so audio and video resume together after a seek.
struct KeyFrame {
  uint32_t frame, offset;  // same layout as the index in the file
};
KeyFrame* load_key_frames(Source& source, const elv::FileHeader& header);

// Nearest I frame before target. When seeking forward, the next one if that is not past `from`.
KeyFrame find_start(const KeyFrame* keys, int key_count, int target, int from);
