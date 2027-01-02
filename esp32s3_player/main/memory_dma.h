// Copies between PSRAM and internal RAM by DMA.
//
// Used for the screen; the decoder has its own (decoder/elv_dma.h). The CPUs never wait for frames in PSRAM.
#pragma once
#include <stdint.h>
#include <stdlib.h>

#include <initializer_list>

#include "esp_attr.h"
#include "esp_private/gdma.h"
#include "hal/dma_types.h"

class MemoryDma {
 public:
  // Priority is left at 0, the same as the panel's own DMA channel; outranking that one starves the screen.
  void init() {
    gdma_channel_alloc_config_t tx_config = {}, rx_config = {};
    tx_config.direction = GDMA_CHANNEL_DIRECTION_TX;
    ESP_ERROR_CHECK(gdma_new_ahb_channel(&tx_config, &tx_));
    rx_config.direction = GDMA_CHANNEL_DIRECTION_RX;
    rx_config.sibling_chan = tx_;
    ESP_ERROR_CHECK(gdma_new_ahb_channel(&rx_config, &rx_));
    gdma_transfer_config_t transfer = {};
    transfer.max_data_burst_size = 64;
    transfer.access_ext_mem = true;
    gdma_strategy_config_t strategy = {};
    strategy.auto_update_desc = true;
    // Memory-to-memory copy also needs a peripheral ID: take one of the free ones
    uint32_t free_ids = 0;
    ESP_ERROR_CHECK(gdma_get_free_m2m_trig_id_mask(tx_, &free_ids));
    gdma_trigger_t trigger = GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_M2M, 0);
    trigger.instance_id = __builtin_ctz(free_ids);
    for (auto channel : {rx_, tx_}) {
      ESP_ERROR_CHECK(gdma_connect(channel, trigger));
      ESP_ERROR_CHECK(gdma_config_transfer(channel, &transfer));
      ESP_ERROR_CHECK(gdma_apply_strategy(channel, &strategy));
    }
  }
  void set_priority(int priority) {  // lower than the panel's
    for (auto channel : {rx_, tx_}) ESP_ERROR_CHECK(gdma_set_priority(channel, priority));
  }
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
    gdma_start(rx_, (intptr_t)out_);
    gdma_start(tx_, (intptr_t)in_);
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
  gdma_channel_handle_t tx_ = nullptr, rx_ = nullptr;
  dma_descriptor_t in_[MAX_DESCRIPTORS], out_[MAX_DESCRIPTORS];
  volatile dma_descriptor_t* volatile last_ = nullptr;
  int count_ = 0;
};
