// The film file: sequential reads from SD or flash, and the seek index.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include <fcntl.h>
#include <string.h>
#include <unistd.h>

#include "esp_heap_caps.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board.h"
#include "player.h"

// Sequentially reads a file on SD or a partition in flash.
class Source {
 public:
  explicit Source(size_t buffer_bytes) : capacity_(buffer_bytes) {}
  bool open_file(const char* path) {
    close();
    path_ = path;
    fd_ = ::open(path, O_RDONLY);
    return fd_ >= 0;
  }
  bool open_partition(const char* name) {
    close();
    const esp_partition_t* partition =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, name);
    if (!partition) return false;
    if (!mapped_) {
      esp_partition_mmap_handle_t handle;
      const void* data;
      if (esp_partition_mmap(partition, 0, partition->size, ESP_PARTITION_MMAP_DATA, &data, &handle) != ESP_OK)
        return false;
      mapped_ = (const uint8_t*)data;
    }
    flash_ = mapped_;
    flash_end_ = mapped_ + partition->size;
    return true;
  }
  void close() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
    flash_ = nullptr;
    offset_ = pos_ = filled_ = 0;
  }
  bool seek(uint32_t offset) {
    if (flash_) {
      flash_ = mapped_ + offset;
      return flash_ < flash_end_;
    }
    pos_ = filled_ = 0;
    offset_ = offset;
    return true;
  }
  bool skip(size_t n) {
    uint8_t scratch[64];
    for (; n > sizeof scratch; n -= sizeof scratch)
      if (!read(scratch, sizeof scratch)) return false;
    return read(scratch, n);
  }
  // false unless all n bytes can be read
  bool read(uint8_t* out, size_t n) {
    if (flash_) {
      if (n > (size_t)(flash_end_ - flash_)) return false;
      memcpy(out, flash_, n);
      flash_ += n;
      return true;
    }
    while (n) {
      if (pos_ == filled_) {
        const int got = fill();
        if (got <= 0) return false;
        filled_ = got;
        pos_ = 0;
      }
      size_t part = filled_ - pos_ < n ? filled_ - pos_ : n;
      memcpy(out, buffer_ + pos_, part);
      pos_ += part;
      out += part;
      n -= part;
    }
    return true;
  }

 private:
  // Read the next part of the file into buffer_; returns its size.
  // FatFs refuses a file for good after one failed read, so open it again and continue at the same place.
  int fill() {
    // The SD driver needs DMA-capable internal RAM; reading directly into PSRAM is very slow.
    if (!buffer_) buffer_ = (uint8_t*)heap_caps_malloc(capacity_, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!buffer_) return -1;
    for (int attempt = 0; attempt < 5; attempt++) {
      if (attempt) {
        if (fd_ >= 0) ::close(fd_);
        stop_sd_read();
        vTaskDelay(pdMS_TO_TICKS(20));
        fd_ = ::open(path_, O_RDONLY);
      }
      const int64_t start = esp_timer_get_time();
      if (fd_ < 0 || lseek(fd_, offset_, SEEK_SET) < 0) continue;
      const int got = ::read(fd_, buffer_, capacity_);
      if (got < 0) continue;
      stats.sd_micros += esp_timer_get_time() - start;
      stats.sd_bytes += got;
      offset_ += got;
      return got;
    }
    return -1;
  }

  const size_t capacity_;
  const char* path_ = nullptr;
  int fd_ = -1;
  const uint8_t *mapped_ = nullptr, *flash_ = nullptr, *flash_end_ = nullptr;
  uint8_t* buffer_ = nullptr;
  uint32_t offset_ = 0;  // in the file, of the next part
  size_t pos_ = 0, filled_ = 0;
};

extern bool use_sd;
extern Source source;

bool open_video(elv::FileHeader& header);

// Decoding can start only at group starts (I frames, at most ~10 seconds apart). Their offsets are in
// the file index; a group carries its own audio, so audio and video resume together after a seek.

struct KeyFrame {
  uint32_t frame, offset;  // same layout as the index in the file
};
extern KeyFrame* keys;
extern int key_count;

bool load_key_frames(const elv::FileHeader& header);

// Nearest I frame before target. When seeking forward, the next one if that is not past `from`.
KeyFrame find_start(int target, int from);
