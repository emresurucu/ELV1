// Panel output: frame + UI -> bounce buffers.
#include <string.h>

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "player.h"
#include "ui.h"

static const int LCD_TOTAL_W = LCD_W + 20, LCD_TOTAL_H = LCD_H + 20;  // including blanking
static const int BOUNCE_LINES = 8;  // elv_rgb565() works in steps of 8 rows; must divide LCD_H

static int64_t next_due;  // display time of the next frame, µs

// At the start of a refresh, advance to the next frame if due. If it is not ready, the old one stays
// on screen and the whole schedule (audio included) slips by that much.
static void advance_frame() {
  static bool was_paused, stalled;
  screen_stats.refreshes = screen_stats.refreshes + 1;
  const int64_t now = esp_timer_get_time();
  if (paused && !elv_seeking(film) && screen_stats.shown) {
    was_paused = true;
    return;
  }
  if (was_paused || elv_seeking(film)) next_due = now;
  was_paused = false;
  if (now + 500000 / refresh_hz < next_due) return;  // half a refresh of slack
  if (!elv_next_frame(film)) {
    if (!stalled && screen_stats.shown && !elv_seeking(film)) elv_count_late(film);
    stalled = true;
    return;
  }
  screen_stats.shown = screen_stats.shown + 1;
  next_due = (stalled ? now : next_due) + 1000000LL * info.fps_den / info.fps_num;
  stalled = false;
}

// Is any of the film visible in the BOUNCE_LINES lines starting at first_line? LCD_H and the film's height are multiples of
// 16, so the film starts at a multiple of 8 lines.
static inline bool film_visible(int first_line, bool controls) {
  const int row = first_line - (LCD_H - info.height) / 2;
  return row >= 0 && row < info.height &&
         !(controls && ui_covers(first_line) && ui_covers(first_line + BOUNCE_LINES - 1));
}

// Fill the bounce buffer with the panel lines starting at first_pixel.
static void IRAM_ATTR fill_bounce(uint16_t* out, int first_pixel) {
  const int first_line = first_pixel / LCD_W;
  const int top = (LCD_H - info.height) / 2, left = (LCD_W - info.width) / 2;
  if (first_pixel == 0) advance_frame();
  const bool controls = controls_visible;
  if (film_visible(first_line, controls)) {
    if (info.width < LCD_W) memset(out, 0, BOUNCE_LINES * LCD_W * 2);
    elv_rgb565(film, first_line - top, BOUNCE_LINES, out + left, LCD_W, false);
  } else {
    if (!controls) memset(out, 0, BOUNCE_LINES * LCD_W * 2);
    if (film_visible(first_line + BOUNCE_LINES, controls)) elv_rgb565(film, first_line + BOUNCE_LINES - top, 0, nullptr, 0, false);
  }
  if (controls)
    for (int i = 0; i < BOUNCE_LINES; i++) {
      if (ui_covers(first_line + i)) ui_draw_line(first_line + i, out + i * LCD_W);
      else if (!film_visible(first_line, controls)) memset(out + i * LCD_W, 0, LCD_W * 2);
    }
}

// The ISR only reports the emptied buffer; SIMD cannot be used in an ISR, so a task does the work.
struct BounceRequest {
  uint16_t* buffer;
  int first_pixel;
  uint32_t requested_at;  // cycles
};
static QueueHandle_t bounce_requests;

static bool IRAM_ATTR on_bounce_empty(esp_lcd_panel_handle_t, void* buffer, int first_pixel, int, void*) {
  const BounceRequest request = {(uint16_t*)buffer, first_pixel, esp_cpu_get_cycle_count()};
  if (xPortInIsrContext()) {
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(bounce_requests, &request, &woken);
    // Not left to the driver: at the start of a refresh it ignores the return value, and the task would only run
    // at the next tick, up to 1 ms later.
    portYIELD_FROM_ISR(woken);
    return false;
  }
  xQueueSend(bounce_requests, &request, 0);  // first two buffers during panel startup
  return false;
}

// In internal RAM: the compiler inlines fill_bounce() here, which would otherwise run from flash.
static void IRAM_ATTR screen_task(void*) {
  for (;;) {
    BounceRequest request;
    xQueueReceive(bounce_requests, &request, portMAX_DELAY);
    const uint32_t start = esp_cpu_get_cycle_count();
    fill_bounce(request.buffer, request.first_pixel);
    const uint32_t end = esp_cpu_get_cycle_count();
    screen_stats.fill_cycles = screen_stats.fill_cycles + (end - start);
    // Must be ready before the panel finishes the other buffer (about BOUNCE_LINES line times)
    const uint32_t delay = end - request.requested_at;
    if (delay > screen_stats.fill_delay_max) {
      screen_stats.fill_delay_max = delay;
      screen_stats.slowest_start = start - request.requested_at;
      screen_stats.slowest_line = request.first_pixel / LCD_W;
    }
    if (delay > 240000000u / refresh_hz * BOUNCE_LINES / LCD_TOTAL_H) screen_stats.late_fills = screen_stats.late_fills + 1;
  }
}

static esp_lcd_panel_handle_t panel;

void init_screen() {
  ui_init();
  // Refresh: smallest multiple of the film frame rate reaching 45 Hz. The panel does not accept 25 Hz
  // reliably and may drop into its own color test.
  const int fps_num = info.fps_num, fps_den = info.fps_den;
  const int multiple = (45 * fps_den + fps_num - 1) / fps_num;
  refresh_hz = fps_num * multiple / fps_den;
  bounce_requests = xQueueCreate(8, sizeof(BounceRequest));
  xTaskCreatePinnedToCore(screen_task, "screen", 4096, nullptr, configMAX_PRIORITIES - 2, nullptr, 0);
  esp_lcd_rgb_panel_config_t config = {};
  config.clk_src = LCD_CLK_SRC_DEFAULT;
  config.timings.pclk_hz = (int64_t)LCD_TOTAL_W * LCD_TOTAL_H * fps_num * multiple / fps_den;
  config.timings.h_res = LCD_W;
  config.timings.v_res = LCD_H;
  config.timings.hsync_pulse_width = config.timings.vsync_pulse_width = 4;
  config.timings.hsync_back_porch = config.timings.vsync_back_porch = 8;
  config.timings.hsync_front_porch = config.timings.vsync_front_porch = 8;
  config.timings.flags.pclk_active_neg = true;
  config.data_width = 16;
  config.bits_per_pixel = 16;
  config.bounce_buffer_size_px = LCD_W * BOUNCE_LINES;
  config.flags.no_fb = true;
  config.hsync_gpio_num = 46;
  config.vsync_gpio_num = 3;
  config.de_gpio_num = 5;
  config.pclk_gpio_num = 7;
  config.disp_gpio_num = -1;
  static const int data_pins[16] = {14, 38, 18, 17, 10, 39, 0, 45, 48, 47, 21, 1, 2, 42, 41, 40};
  for (int i = 0; i < 16; i++) config.data_gpio_nums[i] = data_pins[i];
  ESP_ERROR_CHECK(esp_lcd_new_rgb_panel(&config, &panel));
  esp_lcd_rgb_panel_event_callbacks_t callbacks = {};
  callbacks.on_bounce_empty = on_bounce_empty;
  ESP_ERROR_CHECK(esp_lcd_rgb_panel_register_event_callbacks(panel, &callbacks, nullptr));
  ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
  ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
}
