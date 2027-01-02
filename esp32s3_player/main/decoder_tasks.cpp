// Video decoding, all of it on core 1. Frames move between PSRAM and internal RAM by DMA only.
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "elv_dma.h"
#include "packets.h"
#include "player.h"

// decode.cpp
elv::FrameInfo decode_frame(elv::Decoder& decoder, const uint8_t* data, size_t size);

static elv::Work* work;
static elv::Decoder decoder;
static DRAM_ATTR elv::TileDma tile_dma;

static void decoder_task(void*) {
  decoder.init(work, video_w, video_h, slots);
  decoder.mover = tile_dma.mover();
  int held_until[elv::NREF];  // frame number in the slot; freed once a later frame is on screen
  for (int& number : held_until) number = -1000;

  for (int count = 0;; count++) {
    Packet packet;
    video_packets.pop(packet);
    if (flushing) {
      video_packets.release(packet);
      continue;
    }
    if (packet.restart) {
      for (int& number : held_until) number = -1000;
    } else if (packet.first) {
      // The start of the film does not reference its end but uses the same slots. Sorting the slots by
      // release order keeps the wait for the last frames from stalling the first ones.
      for (int i = 0; i < elv::NREF; i++)
        for (int k = i + 1; k < elv::NREF; k++)
          if (held_until[k] < held_until[i]) {
            const int number = held_until[i];
            held_until[i] = held_until[k];
            held_until[k] = number;
            uint8_t* slot = decoder.slot[i];
            decoder.slot[i] = decoder.slot[k];
            decoder.slot[k] = slot;
          }
    }
    const int store = elv::Decoder::peek(packet.data).store;
    while (shown_frame <= held_until[store] && !flushing) vTaskDelay(1);
    if (flushing) {
      video_packets.release(packet);
      continue;
    }

    uint32_t cycles = esp_cpu_get_cycle_count();
    const auto info = decode_frame(decoder, packet.data, packet.size);
    cycles = esp_cpu_get_cycle_count() - cycles;
    if (!info.ok) stats.bad_frames++;
    stats.video_bytes += packet.size;
    stats.decode_cycles += cycles;
    stats.decode_count++;
    if (cycles > stats.decode_max) stats.decode_max = cycles;

    const int number = packet.number + info.disp;
    held_until[store] = number;
    ReadyFrame& frame = ready[number % READY_COUNT];
    frame.pixels = decoder.slot[store];
    frame.number = number;
    decoded_frames = decoded_frames + 1;
    video_packets.release(packet);  // last: if the queue is drained, the decoder has stopped too
    if (count % 32 == 0) vTaskDelay(1);  // give the idle task some time
  }
}

bool init_decoder() {
  work = (elv::Work*)heap_caps_aligned_alloc(64, sizeof(elv::Work), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
  if (!work) return false;
  const size_t bytes = (elv::slot_bytes(video_w, video_h) + 63) & ~63;
  for (auto& slot : slots) {
    slot = (uint8_t*)heap_caps_aligned_calloc(elv::SLOT_ALIGN, 1, bytes, MALLOC_CAP_SPIRAM);
    if (!slot) return false;
    // keep calloc's cached zeros from later overwriting what DMA wrote
    esp_cache_msync(slot, bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE);
  }
  tile_dma.init();
  return true;
}

void start_decoder() {
  // Static stack: the decoder leaves no large free block of internal RAM to allocate one from.
  static StackType_t stack[4096];
  static StaticTask_t task;
  xTaskCreateStaticPinnedToCore(decoder_task, "decoder", sizeof(stack), nullptr, 10, stack, &task, 1);
}
