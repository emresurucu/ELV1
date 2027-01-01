// TileMover for the ESP32-S3: two GDMA channel pairs bring tiles to internal RAM and take finished rows back.
// The CPU only builds descriptor lists. Needs ESP-IDF; the rest of the decoder does not.
//
//   static DRAM_ATTR elv::TileDma dma;      // must be in internal RAM, like Work (MALLOC_CAP_DMA)
//   dma.init();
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

struct TileDma {
  void init() {
    reader.init();
    writer.init();
  }
  TileMover mover();

  enum { MAX_PART = 4032 };  // largest multiple of 64 a descriptor can hold
  enum {
    READ_PARTS = int(BANK_BYTES) / MAX_PART + 1,
    WRITE_PARTS = 2 * (24 * MAXW / MAX_PART + 1),  // luma and chroma of one MB row
  };

  // No priority is set: outranking the panel's own DMA channel would starve the screen.
  struct Channel {
    int rx, tx;
    void init() {
      gdma_channel_handle_t tx_handle, rx_handle;
      gdma_channel_alloc_config_t tx_config = {}, rx_config = {};
      tx_config.direction = GDMA_CHANNEL_DIRECTION_TX;
      tx_config.flags.reserve_sibling = 1;
      ESP_ERROR_CHECK(gdma_new_ahb_channel(&tx_config, &tx_handle));
      rx_config.direction = GDMA_CHANNEL_DIRECTION_RX;
      rx_config.sibling_chan = tx_handle;
      ESP_ERROR_CHECK(gdma_new_ahb_channel(&rx_config, &rx_handle));
      // Memory-to-memory copy also needs a peripheral ID: take one of the free ones
      uint32_t free_ids = 0;
      ESP_ERROR_CHECK(gdma_get_free_m2m_trig_id_mask(tx_handle, &free_ids));
      gdma_trigger_t trigger = GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_M2M, 0);
      trigger.instance_id = __builtin_ctz(free_ids);
      gdma_transfer_config_t transfer = {};
      transfer.max_data_burst_size = 64;
      transfer.access_ext_mem = true;
      for (auto handle : {rx_handle, tx_handle}) {
        ESP_ERROR_CHECK(gdma_connect(handle, trigger));
        ESP_ERROR_CHECK(gdma_config_transfer(handle, &transfer));
      }
      int group;
      gdma_get_group_channel_id(rx_handle, &group, &rx);
      gdma_get_group_channel_id(tx_handle, &group, &tx);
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
