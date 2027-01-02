// ELV film player: Waveshare ESP32-S3-Touch-LCD-7 (800x480 RGB, 8 MB PSRAM).
//
// Plays FILM.ELV from the SD card (FAT32) and loops at the end. Without a card it plays the "video" partition in flash.
//
//   components/elv1    reads and decodes in the background: decoder on core 1, reading and sound on core 0
//   screen.cpp         task "screen" (core 0, highest priority): frame + UI -> panel
//   interface.cpp      app_main (core 0): touch, statistics; ui.cpp draws
//   board.cpp          I/O expander, SD card, touch controller
//
// There is no full framebuffer: on every refresh the frame is converted straight into the panel's bounce buffer in
// internal RAM. The refresh rate is an exact multiple of the film frame rate, so every frame stays on screen equally long.
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board.h"
#include "player.h"

elv_handle_t film;
elv_info_t info;
bool from_sd;
volatile bool paused;
volatile bool controls_visible = true;
volatile int refresh_hz;
ScreenStats screen_stats;

// The board has no audio output. With an external I2S amplifier, send the samples (48 kHz, mono) from here.
static void write_audio(void*, const int16_t* samples, int count) {
  (void)samples;
  (void)count;
}

static bool open_film(const char* path, const char* partition, const sdmmc_card_t* card) {
  elv_config_t config = ELV_CONFIG_DEFAULT();
  config.path = path;
  config.partition = partition;
  config.sd_card = card;
  config.sound = write_audio;
  config.loop = true;
  if (elv_open(&config, &film) != ESP_OK) return false;
  info = elv_get_info(film);
  if (info.height <= LCD_H) return true;
  printf("the picture is higher than the screen\n");
  elv_close(film);
  return false;
}

extern "C" void app_main() {  // runs on core 0; the panel ISR is installed here too
  init_expander();
  const sdmmc_card_t* card = mount_sd();
  from_sd = card && (open_film("/sd/FILM.ELV", nullptr, card) || open_film("/sd/FILM/FILM.ELV", nullptr, card));
  if (!from_sd && !open_film(nullptr, "video", nullptr)) {
    printf("no video to play\n");
    return;
  }
  printf("%s: %dx%d, %d/%d fps, %d frames\n", from_sd ? "SD" : "flash", info.width, info.height, info.fps_num, info.fps_den,
         info.frames);
  init_touch();
  init_screen();
  // The panel may enter its color test without a signal: reset it with signal running, backlight last.
  const uint8_t outputs = EXIO_TOUCH_RST | (from_sd ? 0 : EXIO_SD_CS);
  vTaskDelay(pdMS_TO_TICKS(100));
  set_outputs(outputs);
  vTaskDelay(pdMS_TO_TICKS(20));
  set_outputs(outputs | EXIO_LCD_RST);
  vTaskDelay(pdMS_TO_TICKS(200));
  set_outputs(outputs | EXIO_LCD_RST | EXIO_BACKLIGHT);
  vTaskPrioritySet(nullptr, 3);
  run_interface();
}
