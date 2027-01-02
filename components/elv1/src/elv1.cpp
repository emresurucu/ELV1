#include "elv1.h"

#include <new>

#include "elv_audio.h"
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "player.h"

static const char* const TAG = "elv1";
static const int INTERNAL = MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA;

#if CONFIG_ELV1_RESERVE_MEMORY
alignas(64) static uint8_t reserved[sizeof(elv::Work)];
static elv::Work* allocate_work() { return (elv::Work*)reserved; }
static void free_work(elv::Work*) {}
#else
static elv::Work* allocate_work() { return (elv::Work*)heap_caps_aligned_alloc(64, sizeof(elv::Work), INTERNAL); }
static void free_work(elv::Work* work) { heap_caps_free(work); }
#endif

static bool allocate(elv_player& p) {
  p.work = allocate_work();  // first, because it is the largest block
  if (!p.work || !init_rgb565(p)) return false;
  if (p.config.sound) {
    p.sound_state = heap_caps_aligned_alloc(16, elva_size(), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    p.sound_data = (uint8_t*)heap_caps_malloc(elv::MAX_SOUND_PACKET, MALLOC_CAP_INTERNAL);
    p.pcm = (int16_t*)heap_caps_malloc(ELVA_SAMPLES * 2, INTERNAL);
    if (!p.sound_state || !p.sound_data || !p.pcm) return false;
  }
  const size_t bytes = (elv::slot_bytes(p.header.W, p.header.H) + 63) & ~63;
  for (auto& slot : p.slots) {
    slot = (uint8_t*)heap_caps_aligned_calloc(elv::SLOT_ALIGN, 1, bytes, MALLOC_CAP_SPIRAM);
    if (!slot) return false;
    // keep calloc's cached zeros from later overwriting what DMA wrote
    esp_cache_msync(slot, bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE);
  }
  return p.video_packets.init(512 << 10, 1024) &&
         p.sound_packets.init(p.config.sound ? 256 << 10 : 64, 64);  // at least two groups: elv::MAX_GROUP_AUDIO
}

static esp_err_t start(elv_player& p) {
  esp_err_t error = p.source.open(p.config, p.stats);
  if (error != ESP_OK) return error;
  uint8_t b[elv::FILE_HDR];
  if (!p.source.read(b, elv::FILE_HDR)) return ESP_ERR_INVALID_SIZE;
  if (!elv::read_file_header(b, p.header) || !p.header.frames) {
    const bool ours = b[0] == 'E' && b[1] == 'L' && b[2] == 'V' && b[3] == '5';
    return ours ? ESP_ERR_INVALID_SIZE : ESP_ERR_INVALID_VERSION;
  }
  if (!p.header.audio_packet_ms) p.config.sound = nullptr;
  p.keys = load_key_frames(p.source, p.header);
  if (!p.keys) return ESP_ERR_INVALID_SIZE;
  if (!allocate(p)) return ESP_ERR_NO_MEM;
  error = p.tile_dma.init();
  if (error == ESP_OK) error = p.screen_dma.init();
  if (error != ESP_OK) return error;

  p.finished = xSemaphoreCreateCounting(3, 0);
  if (!p.finished) return ESP_ERR_NO_MEM;
  const int core = p.config.decoder_core;
  const struct {
    TaskFunction_t task;
    const char* name;
    int stack, priority, core;
  } tasks[] = {
    {decoder_task, "elv_decoder", 4096, 10, core},
    {reader_task, "elv_reader", 6144, 5, !core},
    {sound_task, "elv_sound", 11264, 11, !core},
  };
  for (const auto& t : tasks) {
    if (t.task == sound_task && !p.config.sound) continue;
    if (xTaskCreatePinnedToCore(t.task, t.name, t.stack, &p, t.priority, nullptr, t.core) != pdPASS)
      return ESP_ERR_NO_MEM;
    p.tasks++;
  }
  return ESP_OK;
}

esp_err_t elv_open(const elv_config_t* config, elv_handle_t* film) {
  *film = nullptr;
  void* memory = heap_caps_aligned_calloc(16, 1, sizeof(elv_player), INTERNAL);
  if (!memory) return ESP_ERR_NO_MEM;
  elv_player& p = *new (memory) elv_player();
  p.config = *config;
  p.shown_frame = -1;
  p.seek_request = -1;
  p.end_number = -1;
  for (auto& frame : p.ready) frame.number = -1;
  const esp_err_t error = start(p);
  if (error != ESP_OK) {
    ESP_LOGE(TAG, "cannot open the film: %s", esp_err_to_name(error));
    elv_close(&p);
    return error;
  }
  *film = &p;
  return ESP_OK;
}

void elv_close(elv_handle_t film) {
  if (!film) return;
  elv_player& p = *film;
  p.closing = true;
  for (; p.tasks; p.tasks--) xSemaphoreTake(p.finished, portMAX_DELAY);
  if (p.finished) vSemaphoreDelete(p.finished);
  free_rgb565(p);
  p.screen_dma.release();
  p.tile_dma.release();
  p.source.close();
  p.video_packets.free();
  p.sound_packets.free();
  for (auto slot : p.slots) heap_caps_free(slot);
  heap_caps_free(p.still);
  heap_caps_free(p.keys);
  heap_caps_free(p.sound_state);
  heap_caps_free(p.sound_data);
  heap_caps_free(p.pcm);
  free_work(p.work);
  heap_caps_free(&p);
}

elv_info_t elv_get_info(elv_handle_t film) {
  const auto& h = film->header;
  return {h.W, h.H, h.fps_num, h.fps_den, (int)h.frames, h.audio_packet_ms > 0};
}

elv_stats_t elv_get_stats(elv_handle_t film) {
  elv_stats_t stats = film->stats;
  film->stats.max_cycles = 0;
  const int shown = film->shown_frame;
  stats.ready = film->decoded_frames - shown - 1;
  stats.buffered = film->queued_frames - shown;
  return stats;
}

bool IRAM_ATTR elv_next_frame(elv_handle_t film) {
  elv_player& p = *film;
  bool ok = false;
  taskENTER_CRITICAL(&p.lock);
  const int next = p.shown_frame + 1;
  const ReadyFrame& frame = p.ready[next % READY_COUNT];
  // Start only when a few frames are ready: the heavy ones need the head start
  const bool started = next > 0 || p.decoded_frames >= PREROLL_FRAMES || p.end_number >= 0;
  if (!p.flushing && started && frame.number == next) {
    p.shown_pixels = frame.pixels;
    p.shown_serial = p.shown_serial + 1;
    p.shown_at = esp_timer_get_time();
    p.shown_frame = next;
    ok = true;
  }
  taskEXIT_CRITICAL(&p.lock);
  return ok;
}

bool elv_wait_frame(elv_handle_t film) {
  elv_player& p = *film;
  const int64_t period = 1000000LL * p.header.fps_den / p.header.fps_num;
  for (bool late = false;;) {
    const int next = p.shown_frame + 1;
    const int64_t now = esp_timer_get_time();
    if (next > 0 && !p.flushing && now < p.next_due) {
      const int ticks = pdMS_TO_TICKS((p.next_due - now) / 1000);
      vTaskDelay(ticks > 0 ? ticks : 1);
      continue;
    }
    if (p.end_number >= 0 && next >= p.end_number && p.seek_request < 0) return false;
    if (elv_next_frame(film)) {
      // After a pause or a late frame the schedule starts again from here; small delays are caught up
      const bool behind = late || next == 0 || now - p.next_due > 200000;
      p.next_due = (behind ? now : p.next_due) + period;
      return true;
    }
    if (next > 0 && !late && p.shown_frame + 1 == next && !p.flushing) {
      late = true;
      elv_count_late(film);
    }
    vTaskDelay(1);
  }
}

void elv_count_late(elv_handle_t film) { film->stats.late++; }

int elv_position(elv_handle_t film) { return film->position(); }
bool elv_seeking(elv_handle_t film) { return film->seek_request >= 0; }

void elv_seek(elv_handle_t film, int frame) {
  const int last = film->header.frames - 1;
  film->seek_request = frame < 0 ? 0 : frame > last ? last : frame;
}
