// Audio task: packets -> PCM -> write_audio().
#include <stdio.h>
#include <string.h>

#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "elv_audio.h"
#include "packets.h"
#include "player.h"

// The board has no audio output. With an external I2S amplifier, PCM (48 kHz, mono) goes out here.
static void write_audio(const int16_t* pcm, int samples) {
  (void)pcm;
  (void)samples;
}

void audio_task(void*) {
  static int16_t pcm[ELVA_SAMPLES];
  static uint8_t data[1300];
  void* state = heap_caps_aligned_alloc(16, elva_size(), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!state || elva_init(state) != 0) {
    printf("audio init failed\n");
    vTaskDelete(nullptr);
  }
  int skip = audio_skip;  // encoder delay; unless skipped, audio lags video by that much
  for (;;) {
    Packet group;  // all the audio of one group
    audio_packets.pop(group);
    if (group.restart) {
      elva_init(state);
      skip = audio_skip;
    }
    int ms = group.number;
    for (uint32_t pos = 0; pos + 2 <= group.size; ms += audio_packet_ms) {
      const uint32_t size = group.data[pos] | group.data[pos + 1] << 8;
      pos += 2;
      if (size > sizeof data || pos + size > group.size) {
        stats.audio_errors++;
        break;
      }
      while (!flushing && (shown_frame < 0 || frames_to_ms(shown_frame) < ms)) vTaskDelay(pdMS_TO_TICKS(5));
      if (flushing) break;
      memcpy(data, group.data + pos, size);
      pos += size;
      uint32_t cycles = esp_cpu_get_cycle_count();
      if (elva_decode(state, data, size, pcm) != ELVA_SAMPLES) stats.audio_errors++;
      stats.audio_cycles += esp_cpu_get_cycle_count() - cycles;
      stats.audio_count++;
      const int skipped = skip < ELVA_SAMPLES ? skip : ELVA_SAMPLES;
      skip -= skipped;
      write_audio(pcm + skipped, ELVA_SAMPLES - skipped);
    }
    audio_packets.release(group);
  }
}
