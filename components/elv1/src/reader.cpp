// Reader task: file -> ring buffers in PSRAM; seeking.
#include <string.h>

#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "player.h"

static const char* const TAG = "elv1";

// Wait for space; nullptr if interrupted
static uint8_t* wait_reserve(elv_player& p, PacketQueue& queue, uint32_t size) {
  uint8_t* place;
  while (!(place = queue.reserve(size))) {
    if (p.interrupted()) return nullptr;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return place;
}

// Queue the group's audio (packets back to back) as one block. On read error ok = false.
// Returns false if interrupted
static bool queue_sound(elv_player& p, const elv::GroupHeader& group, int film_start, bool restart, bool& ok) {
  if (!group.audio_bytes) return true;
  if (!p.config.sound) {
    p.source.skip(group.audio_bytes);
    return true;
  }
  uint8_t* place = wait_reserve(p, p.sound_packets, group.audio_bytes);
  if (!place) return false;
  ok = p.source.read(place, group.audio_bytes);
  if (ok)
    p.sound_packets.commit(group.audio_bytes, p.frames_to_ms(film_start) + group.first_packet * p.header.audio_packet_ms,
                           restart, restart);
  return true;
}

// Queue the film from start to its end or until interrupted. number: number of the start frame.
// Returns the number where the film ends, -1 if interrupted
static int queue_film(elv_player& p, const KeyFrame& start, int number, bool restart) {
  const int film_start = number - (int)start.frame;  // number of film frame 0
  const int film_frames = p.header.frames;
  Source& source = p.source;
  bool ok = source.seek(start.offset);
  int i = start.frame;
  for (bool first = true; ok && i < film_frames; i++, first = false) {
    uint8_t frame_header[elv::HDR];
    ok = source.read(frame_header, elv::HDR);
    if (ok && elv::is_group(frame_header)) {
      uint8_t b[elv::GROUP_HDR];
      elv::GroupHeader group;
      memcpy(b, frame_header, elv::HDR);
      ok = source.read(b + elv::HDR, elv::GROUP_HDR - elv::HDR) && elv::read_group_header(b, group) &&
           (int)group.first_frame == i;
      if (ok && !queue_sound(p, group, film_start, restart, ok)) return -1;
      ok = ok && source.read(frame_header, elv::HDR);
    }
    const auto info = elv::Decoder::peek(frame_header);
    if (!ok || !info.ok || info.size > 400000) {
      ok = false;
      break;
    }
    uint8_t* place = wait_reserve(p, p.video_packets, elv::HDR + info.size);
    if (!place) return -1;
    memcpy(place, frame_header, elv::HDR);
    ok = source.read(place + elv::HDR, info.size);
    if (!ok) break;
    p.video_packets.commit(elv::HDR + info.size, film_start, first, restart);
    restart = false;
    p.queued_frames = film_start + i;
    if (p.interrupted()) return -1;
  }
  if (!ok) {  // missing frames must not stall playback: seek 10 s past the bad spot
    if (p.interrupted()) return -1;
    ESP_LOGE(TAG, "cannot read frame %d", i);
    vTaskDelay(pdMS_TO_TICKS(500));
    const int next = i + 10 * p.header.fps_num / p.header.fps_den;
    if (next < film_frames || p.config.loop) {
      if (p.seek_request < 0) p.seek_request = next < film_frames ? next : 0;
      return -1;
    }
    return film_start + i;
  }
  return film_start + film_frames;
}

// Drain the queues and restart numbering from film_frame.
static void restart_pipeline(elv_player& p, int film_frame) {
  taskENTER_CRITICAL(&p.lock);
  p.flushing = true;
  taskEXIT_CRITICAL(&p.lock);
  while (!p.video_packets.drained() || !p.sound_packets.drained()) {
    if (p.closing) return;
    vTaskDelay(1);
  }
  // All slots will be freed; show the on-screen frame from a copy
  const size_t bytes = p.header.W * p.header.H * 3 / 2;
  if (!p.still) p.still = (uint8_t*)heap_caps_aligned_alloc(64, bytes, MALLOC_CAP_SPIRAM);
  const uint8_t* shown = p.shown_pixels;
  if (p.still && shown && shown != p.still) {
    esp_cache_msync((void*)shown, bytes, ESP_CACHE_MSYNC_FLAG_DIR_M2C);  // DMA wrote it behind the cache
    memcpy(p.still, shown, bytes);
    esp_cache_msync(p.still, bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);  // the screen reads it by DMA
  }
  taskENTER_CRITICAL(&p.lock);
  if (shown) p.shown_pixels = p.still;
  p.shown_serial = p.shown_serial + 1;
  for (auto& frame : p.ready) frame.number = -1;
  p.decoded_frames = 0;
  p.queued_frames = 0;
  p.end_number = -1;
  p.start_frame = film_frame;
  p.shown_frame = -1;
  p.flushing = false;
  taskEXIT_CRITICAL(&p.lock);
}

void reader_task(void* player) {
  elv_player& p = *(elv_player*)player;
  KeyFrame start = p.keys[0];
  int number = 0;
  bool restart = true;
  while (!p.closing) {
    const int target = p.seek_request;
    if (target >= 0) {
      start = find_start(p.keys, p.header.key_count, target, p.position());
      restart_pipeline(p, start.frame);
      taskENTER_CRITICAL(&p.lock);
      if (p.seek_request == target) p.seek_request = -1;  // else: another seek meanwhile
      taskEXIT_CRITICAL(&p.lock);
      number = 0;
      restart = true;
      continue;
    }
    number = queue_film(p, start, number, restart);
    if (number >= 0 && !p.config.loop) {
      p.end_number = number;
      while (!p.interrupted()) vTaskDelay(pdMS_TO_TICKS(20));
    }
    start = p.keys[0];
    restart = false;
  }
  xSemaphoreGive(p.finished);
  vTaskDelete(nullptr);
}
