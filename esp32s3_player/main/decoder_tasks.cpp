// Video decoding. Core 1 decodes MB rows (decoder_task), core 0 filters them and writes them to PSRAM (row_task).
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rom/cache.h"

#include "memory_dma.h"
#include "packets.h"
#include "player.h"

// decode.cpp
elv::FrameInfo decode_frame(elv::Decoder& decoder, const uint8_t* data, size_t size);
void finish_row(elv::Decoder& decoder, int row);

static elv::Work* work;
static elv::Decoder decoder;
static DRAM_ATTR MemoryDma row_dma;

// Task that finishes on core 0 the MB rows decoded by core 1 (elv::RowWorker)
static TaskHandle_t row_task_handle;
static volatile int posted_row = -1, finished_row = -1;  // a finished row's DMA may still be running

// finish_row() passes the row's planes here; they are all started together.
static struct {
  void* data[3];
  uint32_t bytes[3];
} written[2];  // [row % 2]

static void IRAM_ATTR write_plane(void*, void* dst, const void* src, uint32_t n) {
  static int plane;
  if (plane == 0) row_dma.wait();
  const int row = finished_row + 1;
  written[row & 1].data[plane] = dst;
  written[row & 1].bytes[plane] = n;
  row_dma.add(dst, src, n);
  if (++plane == 3) {
    plane = 0;
    row_dma.start();
  }
}

static void row_task(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    while (finished_row < posted_row) {
      __sync_synchronize();
      finish_row(decoder, finished_row + 1);
      __sync_synchronize();
      finished_row = finished_row + 1;
    }
  }
}

static void IRAM_ATTR post_row(void*, int row) {
  if (row == 0) finished_row = posted_row = -1;  // the previous frame was done
  __sync_synchronize();
  posted_row = row;
  xTaskNotifyGive(row_task_handle);
}

static void IRAM_ATTR wait_row(void*, int row) {
  if (row < 0) return;
  while (finished_row < row) {}
  __sync_synchronize();
  if (finished_row == row) row_dma.wait();  // if the next row has started, this copy is already done
  // Drop what is left in the cache from the slot's previous frame
  static int invalidated_row;
  if (row == 0) invalidated_row = -1;
  while (invalidated_row < row) {
    const auto& w = written[++invalidated_row & 1];
    for (int plane = 0; plane < 3; plane++) Cache_Invalidate_Addr((uint32_t)w.data[plane], w.bytes[plane]);
  }
}

static void decoder_task(void*) {
  decoder.init(work, video_w, video_h, slots);
  decoder.worker = {nullptr, post_row, wait_row, write_plane};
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
  row_dma.init();
  return true;
}

void start_decoder() {
  xTaskCreatePinnedToCore(row_task, "row", 4096, nullptr, 15, &row_task_handle, 0);
  xTaskCreatePinnedToCore(decoder_task, "decoder", 8192, nullptr, 10, nullptr, 1);
}
