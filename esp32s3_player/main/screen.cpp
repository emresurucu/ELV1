// Panel output: frame slot + UI -> RGB565 -> bounce buffers.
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

#include "hal/gdma_ll.h"
#include "memory_dma.h"
#include "player.h"
#include "ui.h"

static const int LCD_TOTAL_W = LCD_W + 20, LCD_TOTAL_H = LCD_H + 20;  // including blanking
static const int BOUNCE_LINES = 8;  // one row of chroma tiles (elv_tiles.h); must divide LCD_H
static DRAM_ATTR MemoryDma screen_dma;

// yuv_rgb565.S: BT.601, 16-235 range
extern "C" void yuv_chroma_line(int8_t* out, const uint8_t* uv, int n, const void* k);
extern "C" void yuv_rgb_line(uint16_t* out, const uint8_t* y, const int8_t* chroma, int n, const void* k);

#define REPEAT4(v) (int8_t)(v), (int8_t)(v), (int8_t)(v), (int8_t)(v)
#define REPEAT16(v) {REPEAT4(v), REPEAT4(v), REPEAT4(v), REPEAT4(v)}
static DRAM_ATTR const int8_t YUV_CONST[11][16] ELV_ALIGN16 = {
  REPEAT16(102), REPEAT16(-25), REPEAT16(-52), REPEAT16(1), REPEAT16(128), REPEAT16(21),
  REPEAT16(2), REPEAT16(0xF8), REPEAT16(4), REPEAT16(16), REPEAT16(0xE0),
};

// Video lines within BOUNCE_LINES panel lines. While one is converted, DMA fetches the next.
struct Strip {
  uint8_t* data;  // two rows of luma tiles, one of chroma tiles
  const uint8_t* pixels;
  int first, rows;  // first video line and count: BOUNCE_LINES, or 0 outside the video
};
static Strip strips[2];
static int next_strip;  // strip next in turn, fetched or being fetched

static void IRAM_ATTR fetch_strip(const uint8_t* pixels, int first, int rows) {
  const int W = video_w, H = video_h;
  Strip& strip = strips[next_strip];
  strip.pixels = pixels;
  strip.first = first;
  strip.rows = rows;
  if (!pixels || rows <= 0) return;
  screen_dma.add(strip.data, pixels + first * W, rows * W);
  screen_dma.add(strip.data + rows * W, pixels + W * H + first / 2 * W, rows / 2 * W);
  screen_dma.start();
}

// Convert lines y and y+1 of a fetched strip (y even). out: first video pixel in the panel line
static void IRAM_ATTR convert_two_lines(const Strip& strip, int y, uint16_t* out) {
  static int8_t chroma[elv::MAXW * 3 + 96] ELV_ALIGN16;
  // SIMD writes only to 16-byte aligned addresses (low bits are ignored). The panel driver's buffers
  // are 4-byte aligned; writing straight into them would shift the strips sideways.
  static uint16_t line[elv::MAXW] ELV_ALIGN16;
  const int W = video_w;
  yuv_chroma_line(chroma, strip.data + strip.rows * W + y / 2 * 16, (W + 16) / 32, YUV_CONST);
  for (int k = 0; k < 2; k++) {
    yuv_rgb_line(line, strip.data + (y >> 2) * 4 * W + ((y + k) & 3) * 16, chroma, W / 16, YUV_CONST);
    memcpy(out + k * LCD_W, line, W * 2);
  }
}

static int64_t next_due;  // display time of the next frame, µs

// At the start of a refresh, advance to the next frame if due. If it is not ready, the old one stays
// on screen and the whole schedule (audio included) slips by that much.
static void advance_frame() {
  stats.refreshes = stats.refreshes + 1;
  if (flushing) return;
  const int64_t now = esp_timer_get_time();
  const int next = shown_frame + 1;
  static bool was_paused;
  if (paused && next > 0) {
    was_paused = true;
    return;
  }
  if (was_paused) next_due = now;
  was_paused = false;
  if (next == 0 && decoded_frames < PREROLL_FRAMES) return;
  const int64_t period = 1000000LL * fps_den / fps_num;
  if (next == 0) next_due = now;
  if (now + 500000 / refresh_hz < next_due) return;  // half a refresh of slack

  static int stalled_frame = -1;
  const ReadyFrame& frame = ready[next % READY_COUNT];
  if (frame.number != next) {
    if (stalled_frame != next) {
      stalled_frame = next;
      stats.stalls = stats.stalls + 1;
    }
    return;
  }
  shown_pixels = frame.pixels;
  shown_frame = next;
  next_due = (stalled_frame == next ? now : next_due) + period;
}

// Start fetching the video lines within the BOUNCE_LINES panel lines starting at first_line. LCD_H and video_h are
// multiples of 16, so the video starts at a multiple of 8 lines and a strip is always whole tiles.
static void IRAM_ATTR fetch_lines(int first_line) {
  const int top = (LCD_H - video_h) / 2;
  const int first = first_line > top ? first_line - top : 0;
  const int end = first_line + BOUNCE_LINES - top < video_h ? first_line + BOUNCE_LINES - top : video_h;
  fetch_strip(shown_pixels, first, end - first);
}

// Fill the bounce buffer with the panel lines starting at first_pixel.
// Returns the cycles spent waiting for the DMA that fetches the video lines.
static uint32_t IRAM_ATTR fill_bounce(uint16_t* out, int first_pixel) {
  const int first_line = first_pixel / LCD_W;
  const int top = (LCD_H - video_h) / 2, left = (LCD_W - video_w) / 2;
  const int right = LCD_W - left - video_w;
  if (first_pixel == 0) {
    advance_frame();
    fetch_lines(0);
  }
  const uint32_t wait_start = esp_cpu_get_cycle_count();
  screen_dma.wait();
  const uint32_t waited = esp_cpu_get_cycle_count() - wait_start;
  const Strip& strip = strips[next_strip];
  next_strip ^= 1;
  if (first_line + BOUNCE_LINES < LCD_H) fetch_lines(first_line + BOUNCE_LINES);
  for (int i = 0; i < BOUNCE_LINES; i += 2, out += 2 * LCD_W) {
    const int y = first_line + i - top;
    if (controls_visible && ui_covers(first_line + i)) {
      ui_draw_line(first_line + i, out);
      ui_draw_line(first_line + i + 1, out + LCD_W);
      continue;
    }
    if (!strip.pixels || y < strip.first || y >= strip.first + strip.rows) {
      memset(out, 0, 2 * LCD_W * 2);
      continue;
    }
    for (int k = 0; k < 2; k++) {
      memset(out + k * LCD_W, 0, left * 2);
      memset(out + k * LCD_W + left + video_w, 0, right * 2);
    }
    convert_two_lines(strip, y - strip.first, out + left);
  }
  return waited;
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
    const uint32_t waited = fill_bounce(request.buffer, request.first_pixel);
    const uint32_t end = esp_cpu_get_cycle_count();
    stats.fill_cycles = stats.fill_cycles + (end - start);
    // Must be ready before the panel finishes the other buffer (about BOUNCE_LINES line times)
    const uint32_t delay = end - request.requested_at;
    if (delay > stats.fill_delay_max) {
      stats.fill_delay_max = delay;
      stats.slowest_start = start - request.requested_at;
      stats.slowest_wait = waited;
      stats.slowest_line = request.first_pixel / LCD_W;
    }
    if (delay > 240000000u / refresh_hz * BOUNCE_LINES / LCD_TOTAL_H) stats.late_fills = stats.late_fills + 1;
  }
}

static esp_lcd_panel_handle_t panel;

void init_screen() {
  ui_init();
  // Refresh: smallest multiple of the film frame rate reaching 45 Hz. The panel does not accept 25 Hz
  // reliably and may drop into its own color test.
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
  // The screen and the SD card go before the decoder. Without this the decoder's traffic starves the SD card's channel
  // and reads fail. The drivers do not expose the channels of the panel and the card, so look them up.
  for (int i = 0; i < SOC_GDMA_PAIRS_PER_GROUP_MAX; i++) {
    if (GDMA.channel[i].in.peri_sel.sel == SOC_GDMA_TRIG_PERIPH_SPI2) gdma_ll_rx_set_priority(&GDMA, i, 3);
    if (GDMA.channel[i].out.peri_sel.sel == SOC_GDMA_TRIG_PERIPH_SPI2) gdma_ll_tx_set_priority(&GDMA, i, 3);
    if (GDMA.channel[i].out.peri_sel.sel == SOC_GDMA_TRIG_PERIPH_LCD0) gdma_ll_tx_set_priority(&GDMA, i, 2);
  }
  screen_dma.set_priority(1);
}

bool init_screen_buffers() {
  for (auto& strip : strips) {
    strip.data = (uint8_t*)heap_caps_aligned_alloc(16, video_w * BOUNCE_LINES * 3 / 2 + elv::TILE_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    if (!strip.data) return false;
  }
  screen_dma.init();
  return true;
}
