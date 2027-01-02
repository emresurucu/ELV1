// Sound task: packets -> PCM -> config.sound()
#include <string.h>

#include "elv_audio.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "player.h"

static const int LEAD_MS = 40;  // hand over the samples this early, so that the output's buffer does not run empty

// Time in the film, ms; stands still while the picture does
static int film_time(const elv_player& p) {
  const int shown = p.shown_frame;
  if (shown < 0) return INT32_MIN / 2;
  const int since = (esp_timer_get_time() - p.shown_at) / 1000, frame_ms = p.frames_to_ms(1);
  return p.frames_to_ms(shown) + (since < frame_ms ? since : frame_ms);
}

// Decode all the audio of one group.
static void play_group(elv_player& p, const Packet& group, void* state, int& skip, uint8_t* data, int16_t* pcm) {
  int ms = group.number;
  for (uint32_t pos = 0; pos + 2 <= group.size; ms += p.header.audio_packet_ms) {
    const uint32_t size = group.data[pos] | group.data[pos + 1] << 8;
    pos += 2;
    if (size > elv::MAX_SOUND_PACKET || pos + size > group.size) {
      p.stats.corrupt++;
      return;
    }
    while (!p.flushing && !p.closing && film_time(p) + LEAD_MS < ms) vTaskDelay(pdMS_TO_TICKS(5) ?: 1);
    if (p.flushing || p.closing) return;
    memcpy(data, group.data + pos, size);
    pos += size;
    const uint32_t cycles = esp_cpu_get_cycle_count();
    if (elva_decode(state, data, size, pcm) != ELVA_SAMPLES) p.stats.corrupt++;
    p.stats.sound_cycles += esp_cpu_get_cycle_count() - cycles;
    const int skipped = skip < ELVA_SAMPLES ? skip : ELVA_SAMPLES;
    skip -= skipped;
    if (skipped < ELVA_SAMPLES) p.config.sound(p.config.sound_arg, pcm + skipped, ELVA_SAMPLES - skipped);
  }
}

void sound_task(void* player) {
  elv_player& p = *(elv_player*)player;
  void* state = p.sound_state;
  elva_init(state);
  int skip = p.header.audio_skip;  // encoder delay; unless skipped, sound lags the picture by that much
  while (!p.closing) {
    Packet group;
    if (!p.sound_packets.pop(group)) continue;
    if (group.restart) {
      elva_init(state);
      skip = p.header.audio_skip;
    }
    play_group(p, group, state, skip, p.sound_data, p.pcm);
    p.sound_packets.release(group);
  }
  xSemaphoreGive(p.finished);
  vTaskDelete(nullptr);
}
