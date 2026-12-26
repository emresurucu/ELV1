// A frame with the extra planes motion search needs.
#pragma once
#include "common.h"

static int clamp_index(int v, int size) { return std::min(std::max(v, 0), size - 1); }

struct Picture {
  enum { PAD = 48 };  // padding on each side of the quarter-pel planes

  int W, H;
  vector<u8> pixels;       // consecutive Y, U, V
  vector<u8> quarter[16];  // [fy * 4 + fx] planes for motion search, padded
  int quarter_stride;
  vector<u8> low;          // 1/4 resolution luma

  void alloc(int w, int h) {
    W = w;
    H = h;
    pixels.assign(w * h * 3 / 2 + 64, 0);
  }
  u8* plane(int p) { return pixels.data() + (p == 0 ? 0 : p == 1 ? W * H : W * H * 5 / 4); }
  const u8* plane(int p) const { return const_cast<Picture*>(this)->plane(p); }
  int stride(int p) const { return p ? W / 2 : W; }

  void build_low_res() {
    low.resize(W / 4 * (H / 4));
    for (int y = 0; y < H / 4; y++)
      for (int x = 0; x < W / 4; x++) {
        int sum = 8;
        for (int j = 0; j < 4; j++)
          for (int i = 0; i < 4; i++) sum += pixels[(y * 4 + j) * W + x * 4 + i];
        low[y * (W / 4) + x] = sum >> 4;
      }
  }

  // Single-pixel form of the luma filter in elv.h; q = quarter position (1..3)
  static u8 interpolate(int q, int a, int b, int c, int d, int e, int f) {
    int half = (a - 5 * b + 20 * c + 20 * d - 5 * e + f + 16) >> 5;
    half = half < 0 ? 0 : half > 255 ? 255 : half;
    return u8(q == 2 ? half : q == 1 ? (half + c + 1) >> 1 : (half + d + 1) >> 1);
  }

  void build_quarter_planes() {
    const int S = quarter_stride = W + 2 * PAD;
    const int rows = H + 2 * PAD;
    for (auto& q : quarter) q.assign(S * rows, 0);

    // Full-pel plane: copy with replicated edges
    u8* full = quarter[0].data();
    for (int y = 0; y < rows; y++) {
      const u8* src = pixels.data() + clamp_index(y - PAD, H) * W;
      u8* dst = full + y * S;
      memset(dst, src[0], PAD);
      memcpy(dst + PAD, src, W);
      memset(dst + PAD + W, src[W - 1], PAD);
    }
    // Horizontal quarters, then vertical quarters from each of them
    for (int q = 1; q < 4; q++)
      for (int y = 0; y < rows; y++) {
        const u8* a = full + y * S;
        u8* dst = quarter[q].data() + y * S;
        for (int x = 2; x < S - 3; x++)
          dst[x] = interpolate(q, a[x - 2], a[x - 1], a[x], a[x + 1], a[x + 2], a[x + 3]);
      }
    for (int fx = 0; fx < 4; fx++)
      for (int q = 1; q < 4; q++)
        for (int y = 2; y < rows - 3; y++) {
          const u8* a = quarter[fx].data() + y * S;
          u8* dst = quarter[q * 4 + fx].data() + y * S;
          for (int x = 0; x < S; x++)
            dst[x] = interpolate(q, a[x - 2 * S], a[x - S], a[x], a[x + S], a[x + 2 * S], a[x + 3 * S]);
        }
  }

  // Prediction of block (x, y) displaced by quarter-pel (mvx, mvy); its stride is quarter_stride
  const u8* predicted(int x, int y, int mvx, int mvy) const {
    return quarter[(mvy & 3) * 4 + (mvx & 3)].data() + (y + PAD + (mvy >> 2)) * quarter_stride + x +
           PAD + (mvx >> 2);
  }
};
typedef std::shared_ptr<Picture> PicturePtr;
