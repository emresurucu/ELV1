// Frame slot -> RGB565. Runs from internal RAM: a screen may ask for rows at any moment.
#include <string.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "player.h"

enum { STRIP_ROWS = 8 };  // one row of chroma tiles (elv_tiles.h)

// yuv_rgb565.S: BT.601, 16-235 range
extern "C" void yuv_chroma_line(int8_t* out, const uint8_t* uv, int n, const void* k);
extern "C" void yuv_rgb_line(uint16_t* out, const uint8_t* y, const int8_t* chroma, int n, const void* k);

#define REPEAT4(v) (int8_t)(v), (int8_t)(v), (int8_t)(v), (int8_t)(v)
#define REPEAT16(v) {REPEAT4(v), REPEAT4(v), REPEAT4(v), REPEAT4(v)}
static DRAM_ATTR const int8_t YUV_CONST[11][16] ELV_ALIGN16 = {
  REPEAT16(102), REPEAT16(-25), REPEAT16(-52), REPEAT16(1), REPEAT16(128), REPEAT16(21),
  REPEAT16(2), REPEAT16(0xF8), REPEAT16(4), REPEAT16(16), REPEAT16(0xE0),
};

bool init_rgb565(elv_player& p) {
  const int W = p.header.W, caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA;
  for (Strip& strip : p.strips) {
    strip.data = (uint8_t*)heap_caps_aligned_alloc(16, W * STRIP_ROWS * 3 / 2 + elv::TILE_BYTES, caps);
    if (!strip.data) return false;
  }
  p.chroma = (int8_t*)heap_caps_aligned_alloc(16, W * 3 + 96, caps);
  p.line = (uint16_t*)heap_caps_aligned_alloc(16, W * 2, caps);
  return p.chroma && p.line;
}

void free_rgb565(elv_player& p) {
  p.screen_dma.wait();
  for (Strip& strip : p.strips) heap_caps_free(strip.data);
  heap_caps_free(p.chroma);
  heap_caps_free(p.line);
}

static void IRAM_ATTR fetch(elv_player& p, Strip& strip, const uint8_t* pixels, uint32_t serial, int first) {
  const int W = p.header.W, H = p.header.H;
  strip.serial = serial;
  strip.first = first;
  p.screen_dma.add(strip.data, pixels + first * W, STRIP_ROWS * W);
  p.screen_dma.add(strip.data + STRIP_ROWS * W, pixels + W * H + first / 2 * W, STRIP_ROWS / 2 * W);
  p.screen_dma.start();
}

// Make sure that the strip at row `top` is the one in turn and here or on its way.
static void IRAM_ATTR prepare(elv_player& p, const uint8_t* pixels, uint32_t serial, int top) {
  p.screen_dma.wait();
  Strip& strip = p.strips[p.next_strip];
  if (strip.serial != serial || strip.first != top) fetch(p, strip, pixels, serial, top);
}

static void IRAM_ATTR swap_bytes(uint16_t* out, int count) {
  uint32_t* pairs = (uint32_t*)out;
  for (int i = 0; i < count / 2; i++) pairs[i] = (pairs[i] & 0x00FF00FF) << 8 | (pairs[i] >> 8 & 0x00FF00FF);
}

void IRAM_ATTR elv_rgb565(elv_handle_t film, int first, int rows, uint16_t* out, int stride, bool swap) {
  elv_player& p = *film;
  const int W = p.header.W, H = p.header.H;
  if (!rows) {
    const uint32_t serial = p.shown_serial;
    const uint8_t* pixels = p.shown_pixels;
    if (pixels) prepare(p, pixels, serial, first);
  }
  for (int top = first; top < first + rows; top += STRIP_ROWS) {
    const uint32_t serial = p.shown_serial;
    const uint8_t* pixels = p.shown_pixels;
    if (!pixels || top < 0 || top >= H) {
      for (int y = 0; y < STRIP_ROWS; y++, out += stride) memset(out, 0, W * 2);
      continue;
    }
    prepare(p, pixels, serial, top);
    p.screen_dma.wait();
    const Strip& strip = p.strips[p.next_strip];
    p.next_strip ^= 1;
    if (top + STRIP_ROWS < H) fetch(p, p.strips[p.next_strip], pixels, serial, top + STRIP_ROWS);
    for (int y = 0; y < STRIP_ROWS; y++, out += stride) {
      if (y % 2 == 0) yuv_chroma_line(p.chroma, strip.data + STRIP_ROWS * W + y / 2 * 16, (W + 16) / 32, YUV_CONST);
      // SIMD writes only to 16-byte aligned addresses (low bits are ignored), which `out` may not have
      yuv_rgb_line(p.line, strip.data + (y >> 2) * 4 * W + (y & 3) * 16, p.chroma, W / 16, YUV_CONST);
      if (swap) swap_bytes(p.line, W);
      memcpy(out, p.line, W * 2);
    }
  }
}
