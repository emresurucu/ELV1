// ELV1 video for the ESP32-S3: opens a file, decodes picture and sound in the background and hands out frames.
//
//   elv_config_t config = ELV_CONFIG_DEFAULT();
//   config.path = "/sd/FILM.ELV";
//   elv_handle_t film;
//   ESP_ERROR_CHECK(elv_open(&config, &film));
//   while (elv_wait_frame(film)) {
//     for (int y = 0; y < height; y += 8) {
//       elv_rgb565(film, y, 8, pixels, width, true);
//       ...send 8 rows to the display
//     }
//   }
//   elv_close(film);
//
// One film at a time. Call the functions below from one task, unless noted otherwise.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "sd_protocol_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct elv_player* elv_handle_t;

// Returns the number of bytes read, 0 or less on error. The player asks again a few times before it skips ahead.
typedef int (*elv_read_t)(void* arg, uint32_t offset, void* buffer, int bytes);

// 48 kHz mono. Called from the sound task. It may block until the samples are taken.
typedef void (*elv_sound_t)(void* arg, const int16_t* samples, int count);

typedef struct {
  // The film, one of these:
  const char* path;       // a file; the string must stay valid
  const char* partition;  // a flash partition
  elv_read_t read;        // anything else, for example the network
  void* read_arg;

  const sdmmc_card_t* sd_card;  // the card that holds `path`; lets the player recover from read errors on SPI cards

  elv_sound_t sound;  // NULL: no sound
  void* sound_arg;

  bool loop;
  int decoder_core;  // this core is for the decoder; reading and sound run on the other one
  int read_bytes;    // size of one read, taken from internal RAM
} elv_config_t;

#define ELV_CONFIG_DEFAULT() {.path = NULL, .partition = NULL, .read = NULL, .read_arg = NULL, .sd_card = NULL, \
                              .sound = NULL, .sound_arg = NULL, .loop = false, .decoder_core = 1, .read_bytes = 8192}

typedef struct {
  int width, height;     // multiples of 16
  int fps_num, fps_den;  // 24/1, 24000/1001...
  int frames;
  bool has_sound;
} elv_info_t;

typedef struct {
  uint32_t late;       // frames that were not ready in time
  uint32_t corrupt;    // damaged frames and sound packets
  uint32_t decoded;    // frames
  uint32_t max_cycles; // slowest frame since the last call of elv_get_stats()
  uint64_t cycles, sound_cycles;  // spent decoding
  uint64_t video_bytes, read_bytes, read_us;
  int ready;           // decoded frames waiting to be shown
  int buffered;        // frames read ahead, decoded or not
} elv_stats_t;

// Errors: ESP_ERR_NOT_FOUND, ESP_ERR_INVALID_VERSION (not a v1.2 file), ESP_ERR_INVALID_SIZE (too large, see
// CONFIG_ELV1_MAX_WIDTH), ESP_ERR_NO_MEM. Start the display, the SD card and I2S first if you can: the player takes free
// DMA channels.
esp_err_t elv_open(const elv_config_t* config, elv_handle_t* film);
void elv_close(elv_handle_t film);

elv_info_t elv_get_info(elv_handle_t film);
elv_stats_t elv_get_stats(elv_handle_t film);

// Wait until the next frame is due and put it on screen. false at the end of the film.
// To pause, stop calling it: sound follows the picture.
bool elv_wait_frame(elv_handle_t film);

// For displays with their own timing: go to the next frame now. false if it is not ready.
bool elv_next_frame(elv_handle_t film);

// Count a late frame; elv_wait_frame() does it by itself.
void elv_count_late(elv_handle_t film);

// Convert rows of the current frame to RGB565. first and rows are multiples of 8; stride is the distance between two
// rows of `out` in pixels. swap: high byte first, as SPI displays want it. May be called from another task than the rest.
// Rows are fetched ahead, so go from top to bottom. rows = 0 only starts fetching `first`, for displays that cannot wait.
void elv_rgb565(elv_handle_t film, int first, int rows, uint16_t* out, int stride, bool swap);

// Position in the film, in frames. Seeking goes to a near I frame (at most about 10 s apart) and returns immediately.
// Both may be called from any task.
int elv_position(elv_handle_t film);
void elv_seek(elv_handle_t film, int frame);
bool elv_seeking(elv_handle_t film);

#ifdef __cplusplus
}
#endif
