// TileMover for the ESP32-S3: two GDMA channel pairs bring tiles to internal RAM and take finished rows back.
// The CPU only builds descriptor lists. Needs ESP-IDF; the rest of the decoder does not.
//
//   static DRAM_ATTR elv::TileDma dma;      // must be in internal RAM, like Work (MALLOC_CAP_DMA)
//   ESP_ERROR_CHECK(dma.init());
//   decoder.init(&work, W, H, slots);
//   decoder.mover = dma.mover();
//
// Writes go around the cache. Before the CPU reads a slot, invalidate the cache for it; before the first frame,
// write back and invalidate whatever the CPU wrote to the slots.
#pragma once
#include <initializer_list>

#include "elv_dec.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_private/gdma.h"
#include "hal/dma_types.h"
#include "hal/gdma_ll.h"

namespace elv {

// A memory-to-memory copy occupies the ID of a peripheral. Start with the ones that are needed least, so that SPI, I2S and
// the LCD can still be started later.
inline gdma_trigger_t copy_trigger(gdma_channel_handle_t channel) {
  uint32_t free_ids = 0;
  gdma_get_free_m2m_trig_id_mask(channel, &free_ids);
  gdma_trigger_t trigger = GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_M2M, 0);
  for (const int id : {SOC_GDMA_TRIG_PERIPH_SPI3, SOC_GDMA_TRIG_PERIPH_I2S1, SOC_GDMA_TRIG_PERIPH_UHCI0,
                       SOC_GDMA_TRIG_PERIPH_ADC0, SOC_GDMA_TRIG_PERIPH_RMT0})
    if (free_ids >> id & 1) trigger.instance_id = id;
  return trigger;
}

// A pair of channels that copies memory. rx: into the destination
struct CopyChannels {
  gdma_channel_handle_t rx = nullptr, tx = nullptr;

  esp_err_t init() {
    gdma_channel_alloc_config_t tx_config = {}, rx_config = {};
    tx_config.direction = GDMA_CHANNEL_DIRECTION_TX;
    tx_config.flags.reserve_sibling = 1;
    esp_err_t error = gdma_new_ahb_channel(&tx_config, &tx);
    if (error != ESP_OK) return error;
    rx_config.direction = GDMA_CHANNEL_DIRECTION_RX;
    rx_config.sibling_chan = tx;
    error = gdma_new_ahb_channel(&rx_config, &rx);
    if (error != ESP_OK) return error;
    const gdma_trigger_t trigger = copy_trigger(tx);
    gdma_transfer_config_t transfer = {};
    transfer.max_data_burst_size = 64;
    transfer.access_ext_mem = true;
    for (auto channel : {rx, tx}) {
      error = gdma_connect(channel, trigger);
      if (error == ESP_OK) error = gdma_config_transfer(channel, &transfer);
      if (error != ESP_OK) return error;
    }
    return ESP_OK;
  }
  void release() {
    for (auto channel : {rx, tx})
      if (channel) {
        gdma_disconnect(channel);
        gdma_del_channel(channel);
      }
    rx = tx = nullptr;
  }
};

struct TileDma {
  esp_err_t init() {
    const esp_err_t error = reader.init();
    return error == ESP_OK ? writer.init() : error;
  }
  void release() {
    reader.copy.release();
    writer.copy.release();
  }
  TileMover mover();

  enum { MAX_PART = 4032 };  // largest multiple of 64 a descriptor can hold
  enum {
    READ_PARTS = int(BANK_BYTES) / MAX_PART + 1,
    WRITE_PARTS = 2 * (16 * MAXW / MAX_PART + 1),  // luma and chroma of 16 rows
  };

  struct Channel {
    int rx, tx;
    CopyChannels copy;
    esp_err_t init() {
      const esp_err_t error = copy.init();
      if (error != ESP_OK) return error;
      int group;
      gdma_get_group_channel_id(copy.rx, &group, &rx);
      gdma_get_group_channel_id(copy.tx, &group, &tx);
      return ESP_OK;
    }
    ELV_AI_M void start(dma_descriptor_t* source, dma_descriptor_t* destination) {
      __asm__ volatile("memw");
      GDMA.channel[rx].in.int_clr.val = 0xffffffff;
      gdma_ll_rx_set_desc_addr(&GDMA, rx, (uint32_t)destination);
      gdma_ll_rx_start(&GDMA, rx);
      gdma_ll_tx_set_desc_addr(&GDMA, tx, (uint32_t)source);
      gdma_ll_tx_start(&GDMA, tx);
    }
    ELV_AI_M bool done() const { return GDMA.channel[rx].in.int_raw.in_suc_eof; }
  };

  // Written as whole words: this runs thousands of times per frame.
  static ELV_AI_M void set(dma_descriptor_t* d, const void* buffer, int bytes) {
    uint32_t* words = (uint32_t*)d;
    words[0] = (uint32_t)bytes | (uint32_t)bytes << 12 | 1u << 31;  // size, length, owner = DMA
    words[1] = (uint32_t)buffer;
    words[2] = (uint32_t)(d + 1);
  }
  static ELV_AI_M void end(dma_descriptor_t* last) {
    last->dw0.suc_eof = 1;
    last->next = nullptr;
  }

  // Every other DMA channel goes before the decoder's: with equal priority it starves and, for example, SD reads fail.
  // Called before each frame, because drivers may start at any time. Channels that already have a priority keep it.
  ELV_AI_M void yield_to_others() const {
    for (int i = 0; i < SOC_GDMA_PAIRS_PER_GROUP_MAX; i++) {
      auto& channel = GDMA.channel[i];
      if (i != reader.rx && i != writer.rx && !channel.in.pri.rx_pri) channel.in.pri.rx_pri = 3;
      if (i != reader.tx && i != writer.tx && !channel.out.pri.tx_pri) channel.out.pri.tx_pri = 3;
    }
  }

  Channel reader, writer;
  dma_descriptor_t read_from[BANK_TILES], read_to[READ_PARTS];
  dma_descriptor_t write_from[WRITE_PARTS], write_to[WRITE_PARTS];
  int write_count = 0;
  bool writing = false;
};

// Not members: the linker cannot place inline functions with IRAM_ATTR properly.
static void IRAM_ATTR tile_dma_read(void* ctx, const TilePiece* pieces, int count, uint8_t* dst, int bytes) {
  TileDma& dma = *(TileDma*)ctx;
  dma_descriptor_t* d = dma.read_from;
  for (; count; count--, pieces++) TileDma::set(d++, pieces->source, pieces->bytes);
  TileDma::end(d - 1);
  d = dma.read_to;
  for (; bytes > 0; bytes -= TileDma::MAX_PART, dst += TileDma::MAX_PART) TileDma::set(d++, dst, bytes < TileDma::MAX_PART ? bytes : TileDma::MAX_PART);
  TileDma::end(d - 1);
  dma.reader.start(dma.read_from, dma.read_to);
}
static bool IRAM_ATTR tile_dma_read_done(void* ctx) { return ((TileDma*)ctx)->reader.done(); }

static void IRAM_ATTR tile_dma_write(void* ctx, uint8_t* dst, const uint8_t* src, int bytes) {
  TileDma& dma = *(TileDma*)ctx;
  if (!bytes) {
    TileDma::end(dma.write_from + dma.write_count - 1);
    TileDma::end(dma.write_to + dma.write_count - 1);
    dma.writer.start(dma.write_from, dma.write_to);
    dma.write_count = 0;
    dma.writing = true;
    return;
  }
  for (; bytes > 0; bytes -= TileDma::MAX_PART, dst += TileDma::MAX_PART, src += TileDma::MAX_PART, dma.write_count++) {
    const int part = bytes < TileDma::MAX_PART ? bytes : TileDma::MAX_PART;
    TileDma::set(dma.write_from + dma.write_count, src, part);
    TileDma::set(dma.write_to + dma.write_count, dst, part);
  }
}
static void IRAM_ATTR tile_dma_finish(void* ctx) {
  TileDma& dma = *(TileDma*)ctx;
  if (!dma.writing) return;
  while (!dma.writer.done()) {}
  dma.writing = false;
}

inline TileMover TileDma::mover() { return {this, tile_dma_read, tile_dma_read_done, tile_dma_write, tile_dma_finish}; }

}  // namespace elv
