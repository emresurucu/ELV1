// YUV420 -> RGB565 conversion (BT.601, limited range 16-235).
// Running it on the other core is recommended so it does not eat into the decode budget.
#pragma once
#include <stdint.h>

namespace elv {

static inline int clamp_to_byte(int v) {
  if ((unsigned)v > 255) v = v < 0 ? 0 : 255;
  return v;
}

// frame       : consecutive Y, U, V planes (W*H*3/2 bytes)
// out         : W*H pixels
// swap_bytes  : byte-swap for SPI/parallel LCDs
static inline void yuv420_to_rgb565(const uint8_t* frame, int W, int H, uint16_t* out,
                                    bool swap_bytes) {
  const uint8_t* luma = frame;
  const uint8_t* plane_u = frame + W * H;
  const uint8_t* plane_v = plane_u + W * H / 4;

  for (int y = 0; y < H; y++) {
    const uint8_t* u = plane_u + (y >> 1) * (W / 2);
    const uint8_t* v = plane_v + (y >> 1) * (W / 2);

    for (int x = 0; x < W; x += 2) {
      // The color contribution is shared by two adjacent pixels (8-bit fraction fixed point, +128 rounding).
      const int cb = *u++ - 128;
      const int cr = *v++ - 128;
      const int add_r = 409 * cr + 128;
      const int add_g = -100 * cb - 208 * cr + 128;
      const int add_b = 516 * cb + 128;

      for (int k = 0; k < 2; k++) {
        const int y_scaled = 298 * (*luma++ - 16);
        const int r = clamp_to_byte((y_scaled + add_r) >> 8);
        const int g = clamp_to_byte((y_scaled + add_g) >> 8);
        const int b = clamp_to_byte((y_scaled + add_b) >> 8);
        const uint16_t pixel = (r >> 3) << 11 | (g >> 2) << 5 | b >> 3;
        *out++ = swap_bytes ? (uint16_t)(pixel >> 8 | pixel << 8) : pixel;
      }
    }
  }
}

}  // namespace elv
