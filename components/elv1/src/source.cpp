#include "source.h"

#include <fcntl.h>
#include <string.h>
#include <unistd.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sd_protocol_defs.h"

esp_err_t Source::open(const elv_config_t& config, elv_stats_t& stats) {
  config_ = &config;
  stats_ = &stats;
  fd_ = -1;
  if (config.partition) {
    const esp_partition_t* partition =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, config.partition);
    if (!partition) return ESP_ERR_NOT_FOUND;
    mapped_bytes_ = partition->size;
    return esp_partition_mmap(partition, 0, partition->size, ESP_PARTITION_MMAP_DATA, (const void**)&mapped_, &map_);
  }
  if (config.path && (fd_ = ::open(config.path, O_RDONLY)) < 0) return ESP_ERR_NOT_FOUND;
  if (!config.path && !config.read) return ESP_ERR_INVALID_ARG;
  // Drivers need DMA-capable internal RAM; reading directly into PSRAM is very slow.
  buffer_ = (uint8_t*)heap_caps_malloc(config.read_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  return buffer_ ? ESP_OK : ESP_ERR_NO_MEM;
}

void Source::close() {
  if (mapped_) esp_partition_munmap(map_);
  if (fd_ >= 0) ::close(fd_);
  heap_caps_free(buffer_);
  mapped_ = nullptr;
  buffer_ = nullptr;
  fd_ = -1;
}

bool Source::seek(uint32_t offset) {
  pos_ = filled_ = 0;
  offset_ = offset;
  return !mapped_ || offset < mapped_bytes_;
}

void Source::skip(size_t n) {
  const size_t part = filled_ - pos_ < n ? filled_ - pos_ : n;
  pos_ += part;
  offset_ += n - part;
}

bool Source::read(uint8_t* out, size_t n) {
  if (mapped_) {
    if (n > mapped_bytes_ - offset_) return false;
    memcpy(out, mapped_ + offset_, n);
    offset_ += n;
    return true;
  }
  while (n) {
    if (pos_ == filled_) {
      const int got = fill();
      if (got <= 0) return false;
      filled_ = got;
      pos_ = 0;
    }
    const size_t part = filled_ - pos_ < n ? filled_ - pos_ : n;
    memcpy(out, buffer_ + pos_, part);
    pos_ += part;
    out += part;
    n -= part;
  }
  return true;
}

// ESP-IDF 5.5 leaves an SPI card in the middle of a failed multi-block read, where it refuses every other command.
static void stop_sd_read(const sdmmc_card_t* card) {
  if (!card || !(card->host.flags & SDMMC_HOST_FLAG_SPI)) return;
  sdmmc_command_t stop = {};
  stop.opcode = MMC_STOP_TRANSMISSION;
  stop.flags = SCF_CMD_AC | SCF_RSP_R1B;
  card->host.do_transaction(card->host.slot, &stop);
}

// Read the next part of the file into buffer_; returns its size.
int Source::fill() {
  for (int attempt = 0; attempt < 5; attempt++) {
    if (attempt) {
      if (config_->path) {  // FatFs refuses a file for good after one failed read: open it again
        if (fd_ >= 0) ::close(fd_);
        stop_sd_read(config_->sd_card);
        fd_ = ::open(config_->path, O_RDONLY);
      }
      vTaskDelay(pdMS_TO_TICKS(20));
    }
    const int64_t start = esp_timer_get_time();
    int got;
    if (config_->path) {
      if (fd_ < 0 || lseek(fd_, offset_, SEEK_SET) < 0) continue;
      got = ::read(fd_, buffer_, config_->read_bytes);
      if (!got) return 0;  // end of the file
    } else {
      got = config_->read(config_->read_arg, offset_, buffer_, config_->read_bytes);
    }
    if (got <= 0) continue;
    stats_->read_us += esp_timer_get_time() - start;
    stats_->read_bytes += got;
    offset_ += got;
    return got;
  }
  return -1;
}

KeyFrame* load_key_frames(Source& source, const elv::FileHeader& header) {
  const size_t bytes = header.key_count * sizeof(KeyFrame);
  KeyFrame* keys = bytes ? (KeyFrame*)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM) : nullptr;
  if (keys && source.seek(header.index_offset) && source.read((uint8_t*)keys, bytes)) return keys;
  heap_caps_free(keys);
  return nullptr;
}

KeyFrame find_start(const KeyFrame* keys, int key_count, int target, int from) {
  int low = 0, high = key_count;  // keys[low - 1].frame <= target < keys[low].frame
  while (low < high) {
    const int middle = (low + high) / 2;
    if ((int)keys[middle].frame <= target) low = middle + 1; else high = middle;
  }
  const int before = low > 0 ? low - 1 : 0;
  const bool too_early = target > from && (int)keys[before].frame <= from && low < key_count;
  return keys[too_early ? low : before];
}
