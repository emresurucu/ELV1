// ELV shared core: Intra prediction. Part of elv.h; bit-exact between encoder and decoder.
#pragma once
#include "elv.h"

namespace elv {

// ---- Intra prediction ---------------------------------------------------------------------------

// Neighbor pixels of an n x n block; missing ones are filled in by load_edge.
struct Edge {
  uint8_t top[36];   // [0] = top left corner, [1..n] = top, [n+1..2n] = top right
  uint8_t left[36];  // [0] = top left corner, [1..n] = left, [n+1..2n] = repeat of left[n]
  bool has_top, has_left;
};

// above: the row above the block, block: the block itself. Passed separately because the unfiltered
// row above the MB row lives in another buffer.
ELV_STAGE void load_edge(Edge& edge, const uint8_t* above, const uint8_t* block, int stride,
                               int n, bool has_top, bool has_left, int has_top_right) {
  edge.has_top = has_top;
  edge.has_left = has_left;
  if (has_top)
    for (int i = 0; i < n; i++) edge.top[1 + i] = above[i];
  if (has_left)
    for (int i = 0; i < n; i++) edge.left[1 + i] = block[i * stride - 1];

  // Fill a missing edge with the first pixel of the other edge, or mid gray if both are missing.
  if (!has_top) {
    int fill = has_left ? edge.left[1] : 128;
    for (int i = 0; i < n; i++) edge.top[1 + i] = fill;
  }
  if (!has_left) {
    int fill = has_top ? edge.top[1] : 128;
    for (int i = 0; i < n; i++) edge.left[1 + i] = fill;
  }

  if (has_top && has_top_right) {
    for (int i = 0; i < n; i++) edge.top[1 + n + i] = above[n + i];
  } else {
    int fill = edge.top[n];
    for (int i = 0; i < n; i++) edge.top[1 + n + i] = fill;
  }
  int fill = edge.left[n];
  for (int i = 0; i < n; i++) edge.left[1 + n + i] = fill;

  edge.top[0] = edge.left[0] = (has_top && has_left) ? above[-1] : has_top ? edge.top[1] : edge.left[1];
}

// Has the top right neighbor been decoded? (bx, by, n4): position and size within the MB in 4x4 units.
ELV_AI int has_top_right(int bx, int by, int n4, bool right_mb_ready) {
  if (by == 0) return bx + n4 < 4 || right_mb_ready;
  if (bx + n4 >= 4) return 0;
  if (n4 == 2) return 1;
  return !((bx & 1) && (by & 1));
}

ELV_AI void fill_row(uint8_t* dst, int n, uint32_t pixels) {
  for (int x = 0; x < n; x += 4) *(PixelWord*)(dst + x) = pixels;
}

ELV_AI void intra_dc(const Edge& edge, int n, int log2n, uint8_t* dst, int stride) {
  const uint8_t *top = edge.top + 1, *left = edge.left + 1;
  int sum;
  if (edge.has_top == edge.has_left) {
    sum = n;
    for (int i = 0; i < n; i++) sum += top[i] + left[i];
    sum >>= log2n + 1;
  } else {
    const uint8_t* available = edge.has_top ? top : left;
    sum = n / 2;
    for (int i = 0; i < n; i++) sum += available[i];
    sum >>= log2n;
  }
  const uint32_t pixels = splat4(sum);
  for (int y = 0; y < n; y++, dst += stride) fill_row(dst, n, pixels);
}

ELV_AI void intra_vertical(const Edge& edge, int n, uint8_t* dst, int stride) {
  const uint8_t* top = edge.top + 1;
  uint32_t words[4];
  for (int x = 0; x < n; x += 4) words[x >> 2] = load4(top + x);
  for (int y = 0; y < n; y++, dst += stride)
    for (int x = 0; x < n; x += 4) *(PixelWord*)(dst + x) = words[x >> 2];
}

ELV_AI void intra_horizontal(const Edge& edge, int n, uint8_t* dst, int stride) {
  for (int y = 0; y < n; y++, dst += stride) fill_row(dst, n, splat4(edge.left[1 + y]));
}

ELV_AI void intra_planar(const Edge& edge, int n, int log2n, uint8_t* dst, int stride) {
  const uint8_t *top = edge.top + 1, *left = edge.left + 1;
  const int top_right = top[n - 1], bottom_left = left[n - 1];
  for (int y = 0; y < n; y++, dst += stride) {
    int horizontal = left[y] * n + n;
    const int step = top_right - left[y];
    for (int x = 0; x < n; x++) {
      horizontal += step;
      dst[x] = (horizontal + top[x] * (n - 1 - y) + bottom_left * (y + 1)) >> (log2n + 1);
    }
  }
}

// TrueMotion: top + left - corner
ELV_AI void intra_true_motion(const Edge& edge, int n, uint8_t* dst, int stride) {
  const uint8_t *top = edge.top + 1, *left = edge.left + 1;
  const int corner = edge.top[0];
  uint32_t words[4];
  for (int x = 0; x < n; x += 4) words[x >> 2] = load4(top + x);
  for (int y = 0; y < n; y++, dst += stride) {
    const int delta = left[y] - corner;
    const uint32_t lanes = residual_lanes(delta, delta);
    for (int x = 0; x < n; x += 4)
      *(PixelWord*)(dst + x) = add_residual4(words[x >> 2], lanes, lanes);
  }
}

// Shift per row, 1/32 pixel. The first 4 directions predict from the top edge, the last 3 from the left.
static const int8_t ANGLES[7] = {32, 13, -13, -26, 13, -13, -26};

ELV_AI void intra_angular(const Edge& edge, int direction, int n, uint8_t* dst, int stride) {
  const int angle = ANGLES[direction];
  const bool from_left = direction >= 4;
  const uint8_t* main_edge = from_left ? edge.left : edge.top;
  const uint8_t* side_edge = from_left ? edge.top : edge.left;

  // Negative angles reach behind the main edge; the side edge is projected there.
  uint8_t extended[56];
  uint8_t* ref = extended + 18;
  if (angle > 0) {
    ref = (uint8_t*)main_edge;
  } else {
    for (int i = 0; i <= n; i++) ref[i] = main_edge[i];
    const int lowest = (n * angle) >> 5;
    const int inverse_angle = angle == -13 ? 630 : 315;  // 256 * 32 / |angle|
    for (int i = -1; i >= lowest; i--) ref[i] = side_edge[(-i * inverse_angle + 128) >> 8];
  }

  for (int line = 0, position = angle; line < n; line++, position += angle) {
    const int frac = position & 31;
    const uint8_t* src = ref + (position >> 5) + 1;
    if (from_left) {
      uint8_t* out = dst + line;
      for (int i = 0; i < n; i++, out += stride)
        *out = (src[i] * (32 - frac) + src[i + 1] * frac + 16) >> 5;
    } else {
      uint8_t* out = dst + line * stride;
      for (int i = 0; i < n; i++) out[i] = (src[i] * (32 - frac) + src[i + 1] * frac + 16) >> 5;
    }
  }
}

ELV_STAGE void intra_predict(const Edge& edge, int mode, int n, int log2n, uint8_t* dst,
                                   int stride) {
  switch (mode) {
    case MODE_DC:          intra_dc(edge, n, log2n, dst, stride); return;
    case MODE_VERTICAL:    intra_vertical(edge, n, dst, stride); return;
    case MODE_HORIZONTAL:  intra_horizontal(edge, n, dst, stride); return;
    case MODE_PLANAR:      intra_planar(edge, n, log2n, dst, stride); return;
    case MODE_TRUE_MOTION: intra_true_motion(edge, n, dst, stride); return;
  }
  intra_angular(edge, mode - MODE_ANGULAR, n, dst, stride);
}

}  // namespace elv
