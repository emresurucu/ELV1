// ELV film player: Waveshare ESP32-S3-Touch-LCD-7 (800x480 RGB, 8 MB PSRAM).
//
// Plays FILM.ELV from the SD card (FAT32) with its audio and loops at the end. Without a card
// it plays the "video" partition in flash.
//
// Tasks and their files:
//   reader.cpp         reader   (core 0)      file -> ring buffers in PSRAM; seeking
//   decoder_tasks.cpp  decoder  (core 1)      video -> frame slot
//   audio.cpp          audio    (core 0)      packets -> PCM -> write_audio()
//   screen.cpp         screen   (core 0, highest priority)  frame slot + UI -> RGB565 -> panel
//   interface.cpp      UI       (app_main)    touch, statistics
// Shared: player.h (state), packets.h (queues), source.h (file, seek index), board.h (expander, SD, touch),
// memory_dma.h (PSRAM copies for the screen). decode.cpp holds the hot decoder code.
//
// There is no full framebuffer: on every refresh the YUV slot is converted straight into the panel's
// bounce buffer in internal RAM. Only the video itself is read from PSRAM. The refresh rate is an exact
// multiple of the film frame rate, so every frame stays on screen equally long.#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board.h"
#include "packets.h"
#include "player.h"
#include "source.h"

int video_w, video_h, fps_num, fps_den;
int audio_packet_ms, audio_skip;
uint8_t* slots[elv::NREF];

ReadyFrame ready[READY_COUNT];
volatile int decoded_frames;
volatile int shown_frame = -1;
const uint8_t* shown_pixels;

int film_frames;
volatile int start_frame;
volatile int seek_request = -1;
volatile int queued_frames;
volatile bool flushing;
volatile bool paused;
volatile int refresh_hz;
volatile bool controls_visible = true;

Stats stats;

static bool allocate_buffers() {
  for (auto& frame : ready) frame.number = -1;
  // The decoder first: it needs the largest block of internal RAM.
  return init_decoder() && init_screen_buffers() && video_packets.init(512 << 10, 1024) &&
         audio_packets.init(256 << 10, 64);  // at least two groups: elv::MAX_GROUP_AUDIO
}

extern "C" void app_main() {  // runs on core 0; the panel ISR is installed here too
  init_expander();
  elv::FileHeader header;
  use_sd = mount_sd();
  if (use_sd && !open_video(header)) {
    printf("no valid FILM.ELV on SD\n");
    use_sd = false;
  }
  if (!use_sd && !open_video(header)) {
    printf("no video to play\n");
    return;
  }
  video_w = header.W;
  video_h = header.H;
  film_frames = header.frames;
  fps_num = header.fps_num;
  fps_den = header.fps_den;
  audio_packet_ms = header.audio_packet_ms;
  audio_skip = header.audio_skip;
  printf("%s: %dx%d, %d/%d fps\n", use_sd ? "SD" : "flash", video_w, video_h, fps_num, fps_den);
  if (!load_key_frames(header)) {
    printf("video index read failed\n");
    return;
  }
  printf("%d frames, %d I frames\n", film_frames, key_count);
  if (!allocate_buffers()) {
    printf("out of memory\n");
    return;
  }
  init_touch();
  init_screen();
  // The panel may enter its color test without a signal: reset it with signal running, backlight last.
  const uint8_t outputs = EXIO_TOUCH_RST | (use_sd ? 0 : EXIO_SD_CS);
  vTaskDelay(pdMS_TO_TICKS(100));
  set_outputs(outputs);
  vTaskDelay(pdMS_TO_TICKS(20));
  set_outputs(outputs | EXIO_LCD_RST);
  vTaskDelay(pdMS_TO_TICKS(200));
  set_outputs(outputs | EXIO_LCD_RST | EXIO_BACKLIGHT);

  if (xTaskCreatePinnedToCore(reader_task, "reader", 6144, nullptr, 5, nullptr, 0) != pdPASS ||
      xTaskCreatePinnedToCore(audio_task, "audio", 12288, nullptr, 11, nullptr, 0) != pdPASS) {
    printf("out of memory for tasks\n");
    return;
  }
  start_decoder();
  vTaskPrioritySet(nullptr, 3);
  run_interface();
}
