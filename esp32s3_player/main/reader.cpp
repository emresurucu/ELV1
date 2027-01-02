// Reader task: file -> ring buffers in PSRAM; seeking.
#include <stdio.h>
#include <string.h>

#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "packets.h"
#include "player.h"
#include "source.h"

PacketQueue video_packets, audio_packets;

// Wait for space; nullptr if a seek is requested meanwhile
static uint8_t* wait_reserve(PacketQueue& queue, uint32_t size) {
  uint8_t* place;
  while (!(place = queue.reserve(size))) {
    if (seek_request >= 0) return nullptr;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return place;
}

// Queue the group's audio (packets back to back) as one block. On read error ok = false.
// Returns false if a seek was requested
static bool queue_audio(const elv::GroupHeader& group, int film_start, bool restart, bool& ok) {
  if (!group.audio_bytes) return true;
  uint8_t* place = wait_reserve(audio_packets, group.audio_bytes);
  if (!place) return false;
  ok = source.read(place, group.audio_bytes);
  if (ok)
    audio_packets.commit(group.audio_bytes, frames_to_ms(film_start) + group.first_packet * audio_packet_ms, restart,
                         restart);
  return true;
}

// Queue the film from start to its end or until a seek is requested. number: number of the start frame.
// Returns the number where the film ends
static int queue_film(const KeyFrame& start, int number, bool restart) {
  const int film_start = number - (int)start.frame;  // number of film frame 0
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
      if (ok && !queue_audio(group, film_start, restart, ok)) return 0;  // seek
      ok = ok && source.read(frame_header, elv::HDR);
    }
    const auto info = elv::Decoder::peek(frame_header);
    if (!ok || !info.ok || info.size > 400000) {
      ok = false;
      break;
    }
    uint8_t* place = wait_reserve(video_packets, elv::HDR + info.size);
    if (!place) return 0;  // seek
    memcpy(place, frame_header, elv::HDR);
    ok = source.read(place + elv::HDR, info.size);
    if (!ok) break;
    video_packets.commit(elv::HDR + info.size, film_start, first, restart);
    restart = false;
    queued_frames = film_start + i;
    if (seek_request >= 0) return 0;
  }
  if (!ok) {  // missing frames must not stall playback: seek 10 s past the bad spot
    printf("video read failed, frame %d\n", i);
    vTaskDelay(pdMS_TO_TICKS(500));
    const int next = i + 10 * fps_num / fps_den;
    if (seek_request < 0) seek_request = next < film_frames ? next : 0;
    return 0;
  }
  return film_start + film_frames;
}

// Drain the queues and restart numbering from film_frame.
static void restart_pipeline(int film_frame) {
  flushing = true;
  while (!video_packets.drained() || !audio_packets.drained()) vTaskDelay(1);
  // All slots will be freed; show the on-screen frame from a copy
  static uint8_t* still;
  const size_t bytes = video_w * video_h * 3 / 2;
  if (!still) still = (uint8_t*)heap_caps_aligned_alloc(64, bytes, MALLOC_CAP_SPIRAM);
  if (still && shown_pixels && shown_pixels != still) {
    esp_cache_msync((void*)shown_pixels, bytes, ESP_CACHE_MSYNC_FLAG_DIR_M2C);  // DMA wrote it behind the cache
    memcpy(still, shown_pixels, bytes);
    esp_cache_msync(still, bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);  // the screen reads it by DMA
  }
  if (shown_pixels) shown_pixels = still;
  for (auto& frame : ready) frame.number = -1;
  decoded_frames = 0;
  queued_frames = 0;
  start_frame = film_frame;
  shown_frame = -1;
  flushing = false;
}

void reader_task(void*) {
  KeyFrame start = keys[0];
  int number = 0;
  bool restart = true;
  for (;;) {
    if (seek_request >= 0) {
      start = find_start(seek_request, film_position());
      restart_pipeline(start.frame);
      seek_request = -1;
      number = 0;
      restart = true;
    }
    number = queue_film(start, number, restart);
    start = keys[0];
    restart = false;
  }
}
