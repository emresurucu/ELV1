// ELV on-board benchmark. Drives no screen or speaker; measures only decode cost and correctness.
//   1) video, one core
//   2) video, rows (filtering and PSRAM writes) finished by the other core
//   3) audio only
//   4) audio + video together
#include <stdio.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "elv_audio.h"
#include "elv_dec.h"

static const int64_t CPU_HZ = 240000000;
static const int FPS = 24;
static const int PREROLL_FRAMES = 6;  // display starts this many frames behind decoding
static const int AUDIO_HEADER = 16;   // .ela file header

// ---- Flash partitions ---------------------------------------------------------------------------

struct MappedFile {
  const uint8_t* data = nullptr;
  size_t size = 0;

  bool has_magic(const char* magic) const { return data && !memcmp(data, magic, 4); }
};
static MappedFile video_file, audio_file;

static MappedFile map_partition(const char* name) {
  MappedFile file;
  const esp_partition_t* partition =
      esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, name);
  const void* data = nullptr;
  esp_partition_mmap_handle_t handle;
  if (!partition ||
      esp_partition_mmap(partition, 0, partition->size, ESP_PARTITION_MMAP_DATA, &data, &handle) != ESP_OK)
    return file;
  file.data = (const uint8_t*)data;
  file.size = partition->size;
  return file;
}

// ---- Video benchmark ----------------------------------------------------------------------------

static elv::Work* work;
static uint8_t* slots[elv::NREF];
static elv::Decoder decoder;

#ifdef ELV_ROW_WORKER
// Finishes on core 0 the MB rows decoded by core 1. DMA version: esp32s3_player
static TaskHandle_t row_task_handle;
static volatile int posted_row = -1, finished_row = -1;

static void row_task(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    while (finished_row < posted_row) {
      __sync_synchronize();
      decoder.finish_row(finished_row + 1);
      __sync_synchronize();
      finished_row = finished_row + 1;
    }
  }
}

static void post_row(void*, int row) {
  if (row == 0) finished_row = posted_row = -1;  // the previous frame was done
  __sync_synchronize();
  posted_row = row;
  xTaskNotifyGive(row_task_handle);
}

static void wait_row(void*, int row) {
  while (finished_row < row) {}
  __sync_synchronize();
}
#endif

// Decode the whole file, print the result line. Returns the combined hash of the sampled frames.
static uint32_t measure_video(const char* label, bool use_worker) {
  const uint8_t* file = video_file.data;
  elv::FileHeader header;
  elv::read_file_header(file, header);
  const int W = header.W, H = header.H, frame_count = header.frames;
  const int frame_bytes = W * H * 3 / 2;

  decoder = elv::Decoder();
  decoder.init(work, W, H, slots);
#ifdef ELV_ROW_WORKER
  if (use_worker) decoder.worker = {nullptr, post_row, wait_row};
#endif

  // Player simulation: `clock` is decoder time in cycles. A slot cannot be written before the old
  // frame in it has been displayed; a frame that misses its display time counts as late.
  const int64_t tick = CPU_HZ / FPS;
  int64_t clock = 0, worst_lateness = INT64_MIN;
  int64_t slot_display[elv::NREF];
  for (auto& display : slot_display) display = -1000;
  int late_count = 0;

  int64_t total_cycles = 0;
  uint32_t max_cycles = 0, combined_hash = 0;
  const uint8_t* data = file + elv::FILE_HDR;
  for (int i = 0; i < frame_count; i++) {
    data = elv::skip_group_header(data, video_file.size - (data - file));
    uint32_t cycles = esp_cpu_get_cycle_count();
    auto info = decoder.decode(data, video_file.size - (data - file));
    cycles = esp_cpu_get_cycle_count() - cycles;
    if (!info.ok) {
      printf("corrupt frame %d\n", i);
      break;
    }
    data += elv::HDR + info.size;
    total_cycles += cycles;
    if (cycles > max_cycles) max_cycles = cycles;

    const int64_t display = info.disp;
    const int64_t slot_free = (slot_display[info.store] + 1 + PREROLL_FRAMES) * tick;
    if (slot_free > clock) clock = slot_free;
    clock += cycles;
    slot_display[info.store] = display;
    const int64_t lateness = clock - (display + PREROLL_FRAMES) * tick;
    if (lateness > worst_lateness) worst_lateness = lateness;
    if (lateness > 0) late_count++;

    if (i % 16 == 0) {
      uint32_t hash = 0;
      const elv::PixelWord* words = (const elv::PixelWord*)slots[info.store];
      for (int k = 0; k < frame_bytes / 4; k++) hash = hash * 31 + words[k];
      combined_hash = combined_hash * 31 + hash;
      vTaskDelay(1);
    }
  }
  printf("%-22s avg %.2f Mcyc = %.0f%% core | max %.2f | late %d | min margin %.1f Mcyc | hash %08lx\n",
         label, total_cycles / (double)frame_count / 1e6, 100.0 * total_cycles / frame_count / tick,
         max_cycles / 1e6, late_count, -worst_lateness / 1e6, (unsigned long)combined_hash);
  return combined_hash;
}

// ---- Audio benchmark ------------------------------------------------------------------------------

struct AudioTask {
  const char* label;
  bool realtime;       // decode a packet every 20 ms and loop the file; else once, without pauses
  volatile bool stop;
  SemaphoreHandle_t finished;
};
static AudioTask audio_task;

static void audio_task_main(void*) {
  static uint8_t packet[1300];
  static int16_t pcm[ELVA_SAMPLES];
  void* state = heap_caps_aligned_alloc(16, elva_size(), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!state || elva_init(state) != 0) {
    printf("audio init failed\n");
    xSemaphoreGive(audio_task.finished);
    vTaskDelete(nullptr);
    return;
  }

  const uint8_t* file = audio_file.data;
  const uint8_t* data = file + AUDIO_HEADER;
  const int packet_count = file[8] | file[9] << 8 | file[10] << 16;
  int64_t total_cycles = 0;
  uint32_t max_cycles = 0;
  int decoded = 0, errors = 0;
  TickType_t wake_time = xTaskGetTickCount();
  for (int i = 0; !audio_task.stop; i++) {
    if (i == packet_count) {
      if (!audio_task.realtime) break;
      i = 0;
      data = file + AUDIO_HEADER;
    }
    const int size = data[0] | data[1] << 8;
    if (size > (int)sizeof packet) break;
    memcpy(packet, data + 2, size);
    data += 2 + size;

    uint32_t cycles = esp_cpu_get_cycle_count();
    if (elva_decode(state, packet, size, pcm) != ELVA_SAMPLES) errors++;
    cycles = esp_cpu_get_cycle_count() - cycles;
    total_cycles += cycles;
    decoded++;
    if (cycles > max_cycles) max_cycles = cycles;

    if (audio_task.realtime) vTaskDelayUntil(&wake_time, pdMS_TO_TICKS(20));
    else if (decoded % 32 == 0) vTaskDelay(1);
  }
  if (decoded)
    printf("%-22s avg %.0f cyc / 20 ms = %.1f%% core | max %lu | errors %d | free stack %u\n",
           audio_task.label, total_cycles / (double)decoded,
           100.0 * total_cycles / decoded / (CPU_HZ / 50), (unsigned long)max_cycles, errors,
           (unsigned)uxTaskGetStackHighWaterMark(nullptr));
  heap_caps_free(state);
  xSemaphoreGive(audio_task.finished);
  vTaskDelete(nullptr);
}

static void start_audio(const char* label, bool realtime) {
  audio_task.stop = false;
  audio_task.label = label;
  audio_task.realtime = realtime;
  xTaskCreatePinnedToCore(audio_task_main, "elva", 16384, nullptr, 11, nullptr, 0);
}

static void wait_audio() { xSemaphoreTake(audio_task.finished, portMAX_DELAY); }

// ---- Main task ----------------------------------------------------------------------------------

static bool allocate_video() {
  const uint8_t* file = video_file.data;
  const int W = file[4] | file[5] << 8, H = file[6] | file[7] << 8;
  bool ok = W <= elv::MAXW;
  work = (elv::Work*)heap_caps_aligned_alloc(64, sizeof(elv::Work), MALLOC_CAP_INTERNAL);
  ok &= work != nullptr;
  for (auto& slot : slots) {
    slot = (uint8_t*)heap_caps_aligned_calloc(elv::SLOT_ALIGN, 1, (elv::slot_bytes(W, H) + 63) & ~63,
                                              MALLOC_CAP_SPIRAM);
    ok &= slot != nullptr;
  }
  return ok;
}

static void bench_task_main(void*) {
  video_file = map_partition("video");
  audio_file = map_partition("audio");
  const bool has_video = video_file.has_magic("ELV3") || video_file.has_magic("ELV4"), has_audio = audio_file.has_magic("ELA1");
  audio_task.finished = xSemaphoreCreateBinary();
#ifdef ELV_ROW_WORKER
  xTaskCreatePinnedToCore(row_task, "row", 4096, nullptr, 15, &row_task_handle, 0);
#endif

  if (has_video) {
    if (!allocate_video()) {
      printf("out of memory\n");
      vTaskDelete(nullptr);
      return;
    }
    uint32_t single_hash = measure_video("1 video, one core", false);
#ifdef ELV_ROW_WORKER
    uint32_t worker_hash = measure_video("2 video, two cores", true);
    printf("video hashes %s\n", single_hash == worker_hash ? "MATCH" : "DIFFER: row worker bug");
#else
    (void)single_hash;
#endif
  } else {
    printf("no ELV3 or ELV4 file in the video partition\n");
  }

  if (has_audio) {
    start_audio("3 audio", false);
    wait_audio();
  } else {
    printf("no ELA1 in the audio partition\n");
  }

  if (has_video && has_audio) {
    start_audio("4 audio (with video)", true);
    measure_video("4 video (with audio)", true);
    audio_task.stop = true;
    wait_audio();
  }
  printf("DONE\n");
  vTaskDelete(nullptr);
}

extern "C" void app_main() {
  xTaskCreatePinnedToCore(bench_task_main, "elv", 8192, nullptr, 10, nullptr, 1);
}
