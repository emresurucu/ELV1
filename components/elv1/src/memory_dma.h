// Copies between PSRAM and internal RAM by DMA.
//
// Used for rgb565.cpp; the decoder has its own (decoder/elv_dma.h). The CPUs never wait for frames in PSRAM.
#pragma once
#include <stdint.h>
#include <stdlib.h>

#include <initializer_list>

#include "elv_dma.h"
#include "esp_attr.h"

class MemoryDma {
 public:
  esp_err_t init() {
    esp_err_t error = copy_.init();
    gdma_strategy_config_t strategy = {};
    strategy.auto_update_desc = true;
    for (auto channel : {copy_.rx, copy_.tx}) {
      if (error == ESP_OK) error = gdma_apply_strategy(channel, &strategy);
      if (error == ESP_OK) error = gdma_set_priority(channel, 1);  // above the decoder, below the panel
    }
    return error;
  }
  void release() { copy_.release(); }
  // Queue copies, then start them together. When writing to PSRAM, dst and n are multiples of 64.
  void IRAM_ATTR add(void* dst, const void* src, uint32_t n) {
    for (uint32_t offset = 0; offset < n; count_++) {
      const uint32_t part = n - offset < MAX_PART ? n - offset : uint32_t(MAX_PART);
      if (count_ == MAX_DESCRIPTORS) abort();
      set(in_[count_], (uint8_t*)src + offset, part);
      set(out_[count_], (uint8_t*)dst + offset, part);
      if (count_) {
        in_[count_ - 1].next = &in_[count_];
        out_[count_ - 1].next = &out_[count_];
      }
      offset += part;
    }
  }
  void IRAM_ATTR start() {
    in_[count_ - 1].dw0.suc_eof = 1;
    last_ = &out_[count_ - 1];
    count_ = 0;
    __sync_synchronize();
    gdma_start(copy_.rx, (intptr_t)out_);
    gdma_start(copy_.tx, (intptr_t)in_);
  }
  void IRAM_ATTR wait() const {
    while (last_ && last_->dw0.owner == DMA_DESCRIPTOR_BUFFER_OWNER_DMA) {}
  }

 private:
  enum { MAX_DESCRIPTORS = 12, MAX_PART = 4032 };
  static void IRAM_ATTR set(dma_descriptor_t& descriptor, uint8_t* buffer, uint32_t bytes) {
    descriptor.dw0.size = descriptor.dw0.length = bytes;
    descriptor.dw0.suc_eof = descriptor.dw0.err_eof = 0;
    descriptor.dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
    descriptor.buffer = buffer;
    descriptor.next = nullptr;
  }
  elv::CopyChannels copy_;
  dma_descriptor_t in_[MAX_DESCRIPTORS], out_[MAX_DESCRIPTORS];
  volatile dma_descriptor_t* volatile last_ = nullptr;
  int count_ = 0;
};
