// ELV shared core: Motion compensation: scalar filters, SIMD kernels, block level. Part of elv.h; bit-exact between encoder and decoder.
#pragma once
#include "elv.h"

namespace elv {

// ---- SWAR: two 16-bit lanes in one register -----------------------------------------------------
//
// A word of 4 pixels is split into two words, even (0, 2) and odd (1, 3) pixels; each pixel is
// processed in a 16-bit lane. So that negative intermediates do not corrupt the next lane,
// +256 is added to the lanes; a result outside 0..255 shows up in bits 8 and 9.
enum : uint32_t {
  EVEN_MASK = 0x00ff00ff,
  LANE_BIAS = 0x01000100,  // +256 per lane
  ODD_MASK = 0xff00ff00,
};
#define ELV_LANES(n) ((uint32_t)(n) * 0x00010001u)  // put the same value in both lanes

ELV_AI uint32_t even_pixels(uint32_t w) { return w & EVEN_MASK; }
ELV_AI uint32_t odd_pixels(uint32_t w) { return (w >> 8) & EVEN_MASK; }
ELV_AI uint32_t interleave(uint32_t even, uint32_t odd) {
  return (even & EVEN_MASK) | ((odd & EVEN_MASK) << 8);
}

// Rounded-up average of 4 pixels
ELV_AI uint32_t avg4(uint32_t a, uint32_t b) { return (a | b) - (((a ^ b) >> 1) & 0x7f7f7f7f); }

// Merge 10-bit lanes biased by +256, clipping to 0..255
ELV_SLOW uint32_t clip_lanes10(uint32_t even, uint32_t odd) {
  int p0 = clip_u8(int(even & 1023) - 256);
  int p1 = clip_u8(int(odd & 1023) - 256);
  int p2 = clip_u8(int(even >> 16 & 1023) - 256);
  int p3 = clip_u8(int(odd >> 16 & 1023) - 256);
  return p0 | p1 << 8 | p2 << 16 | (uint32_t)p3 << 24;
}

// Merge the filter output; clips only when needed.
ELV_AI uint32_t merge_filtered(uint32_t even, uint32_t odd) {
  if (ELV_UNLIKELY(((even ^ LANE_BIAS) | (odd ^ LANE_BIAS)) & 0x03000300)) return clip_lanes10(even, odd);
  return interleave(even, odd);
}

// ---- Motion compensation: scalar (SWAR) filters -------------------------------------------------
//
// Luma 1/4 pixel: half pixel is {1,-5,20,20,-5,1}/32, quarter pixel is the average of the half
// with the neighboring full pixel. Horizontal and vertical passes are separate, the intermediate
// is 8 bits. On Xtensa 5*(4x - y) is just subx4 + addx4, no multiply. Chroma is 1/8 pixel bilinear.

// Half pixel filter for two lanes; the result is biased by +256.
ELV_AI uint32_t halfpel_lanes(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e, uint32_t f) {
  uint32_t t = (c + d) * 4 - (b + e);
  return (((t * 4 + t) + a + f) + ELV_LANES(16 + 256 * 32)) >> 5;
}

// Horizontal filter. Quarter: 1, 2, 3 = quarter pixel position.
// src starts at pixel (x-2) and is aligned; strides are in 32-bit words.
template <int Quarter>
ELV_FAST static void filter_horizontal(const PixelWord* src, int src_stride, PixelWord* dst,
                                       int dst_stride, int w, int h) {
  do {
    const PixelWord* in = src;
    PixelWord* out = dst;
    PixelWord* out_end = dst + (w >> 2);

    // pAB: two lanes carrying pixels number A and B (numbered relative to src)
    uint32_t word = *in++;
    uint32_t p02 = even_pixels(word), p13 = odd_pixels(word);
    word = *in++;
    uint32_t p46 = even_pixels(word), p57 = odd_pixels(word);
    uint32_t p24 = funnel_shift16(p02, p46);
    do {
      uint32_t p35 = funnel_shift16(p13, p57);
      uint32_t even = halfpel_lanes(p02, p13, p24, p35, p46, p57);
      word = *in++;
      uint32_t p8a = even_pixels(word);
      uint32_t p68 = funnel_shift16(p46, p8a);
      uint32_t result = merge_filtered(even, halfpel_lanes(p13, p24, p35, p46, p57, p68));
      if (Quarter == 1) result = avg4(result, p24 | (p35 << 8));
      if (Quarter == 3) result = avg4(result, p35 | (p46 << 8));
      *out++ = result;

      // advance 4 pixels
      p02 = p46;
      p13 = p57;
      p46 = p8a;
      p57 = odd_pixels(word);
      p24 = p68;
    } while (out != out_end);
    src += src_stride;
    dst += dst_stride;
  } while (--h);
}

// Vertical filter. src starts at row (y-2).
template <int Quarter>
ELV_FAST static void filter_vertical(const PixelWord* src, int src_stride, PixelWord* dst,
                                     int dst_stride, int w, int h) {
  for (int x = 0; x < w >> 2; x++) {
    const PixelWord* in = src + x;
    PixelWord* out = dst + x;
    int rows = h;
    uint32_t r0 = in[0], r1 = in[src_stride], r2 = in[2 * src_stride];
    in += 3 * src_stride;
    uint32_t r3 = *in;
    in += src_stride;
    uint32_t r4 = *in;
    in += src_stride;
    do {
      uint32_t r5 = *in;
      in += src_stride;
      uint32_t even = halfpel_lanes(even_pixels(r0), even_pixels(r1), even_pixels(r2),
                                    even_pixels(r3), even_pixels(r4), even_pixels(r5));
      uint32_t odd = halfpel_lanes(odd_pixels(r0), odd_pixels(r1), odd_pixels(r2),
                                   odd_pixels(r3), odd_pixels(r4), odd_pixels(r5));
      uint32_t result = merge_filtered(even, odd);
      if (Quarter == 1) result = avg4(result, r2);
      if (Quarter == 3) result = avg4(result, r3);
      *out = result;
      out += dst_stride;
      r0 = r1;
      r1 = r2;
      r2 = r3;
      r3 = r4;
      r4 = r5;
    } while (--rows);
  }
}

// Bilinear for 4 pixels: (a * (8 - frac) + b * frac + 4) >> 3
ELV_AI uint32_t bilinear4(uint32_t a, uint32_t b, int frac) {
  uint32_t a_even = even_pixels(a), a_odd = odd_pixels(a);
  uint32_t even = a_even * 8 + (even_pixels(b) - a_even) * frac + ELV_LANES(4);
  uint32_t odd = a_odd * 8 + (odd_pixels(b) - a_odd) * frac + ELV_LANES(4);
  return ((even >> 3) & EVEN_MASK) | ((odd << 5) & ODD_MASK);
}

// ---- Motion compensation: ESP32-S3 SIMD kernels (elv_pie.S) -------------------------------------

#ifdef ELV_PIE
// Strides are in bytes unless noted; `k` is the PIE_CONST table. The "intermediate buffer" holds
// signed pixels (^0x80) with a row stride of 32 bytes. The 16 / 8 name suffix is the block width.
extern "C" {
// Fetch 32 or 16 pixel wide rows from an unaligned source into the intermediate buffer
void elv_pie_fetch32(void* dst, const void* src, int src_stride, int h, const void* k);
void elv_pie_fetch16(void* dst, const void* src, int src_stride, int h, const void* k);
// Plain copy from an unaligned source to an aligned destination
void elv_pie_copy16(void* dst, const void* src, int src_stride, int dst_stride, int h);
void elv_pie_copy8(void* dst, const void* src, int src_stride, int dst_stride, int h);
// The same for 32 pixels, both sides aligned
void elv_pie_copy32a(void* dst, const void* src, int src_stride, int dst_stride, int h);
// Horizontal luma filter, intermediate -> intermediate; h1/h2/h3 = quarter position
void elv_pie_h1(void* dst, const void* src, int h, const void* k);
void elv_pie_h2(void* dst, const void* src, int h, const void* k);
void elv_pie_h3(void* dst, const void* src, int h, const void* k);
// Convert the intermediate buffer to unsigned pixels and write to the destination
void elv_pie_out16(void* dst, const void* src, int dst_stride, int h, const void* k);
void elv_pie_out8(void* dst, const void* src, int dst_stride, int h, const void* k);
// Vertical luma filter, intermediate -> destination; v1/v2/v3 = quarter position
void elv_pie_v1_16(void* dst, const void* src, int dst_stride, int h, const void* k);
void elv_pie_v2_16(void* dst, const void* src, int dst_stride, int h, const void* k);
void elv_pie_v3_16(void* dst, const void* src, int dst_stride, int h, const void* k);
void elv_pie_v1_8(void* dst, const void* src, int dst_stride, int h, const void* k);
void elv_pie_v2_8(void* dst, const void* src, int dst_stride, int h, const void* k);
void elv_pie_v3_8(void* dst, const void* src, int dst_stride, int h, const void* k);
// dst = average(dst, src); src has a 16-byte stride
void elv_pie_avg16(void* dst, const void* src, int dst_stride, int h, const void* k);
void elv_pie_avg8(void* dst, const void* src, int dst_stride, int h, const void* k);
// Add a constant to the block; the value is given as two int8 parts that sum to it
void elv_pie_dc16(void* dst, int dst_stride, int h, const void* two_halves, const void* k);
void elv_pie_dc8(void* dst, int dst_stride, int h, const void* two_halves, const void* k);
// Chroma bilinear: horizontal (inter -> inter) and vertical (inter -> dst); ck = PIE_CHROMA_COEF[frac]
void elv_pie_ch(void* dst, const void* src, int h, const void* ck);
void elv_pie_cv8(void* dst, const void* src, int dst_stride, int h, const void* ck);
// Aligned copy; n = number of 64-byte blocks
void elv_pie_blk64(void* dst, const void* src, int n);
// Horizontal edge deblocking filter; the tables are built in deblock_simd_tables()
void elv_pie_dbh16(void* q0, int stride, const void* params, const void* tc);
void elv_pie_dbh8(void* q0, int stride, const void* params, const void* tc);
// Vertical edge: 8 rows from `first`, 8 from `second`; scratch is 64 bytes
void elv_pie_dbv16(void* first, void* second, int stride, const void* params, const void* tc, void* scratch);
// Inverse DCT, <size>_<number of nonzero inputs>; k = IdctTables. cols does 8 columns and zeroes the
// coefficients it read (tmp stride 16 bytes, scratch 256 bytes); rows adds the result to the pixels.
#define ELV_DECLARE_IDCT(size)                                                              \
  void elv_pie_idct_cols##size(void* tmp, void* coef, const void* k, void* scratch);        \
  void elv_pie_idct_rows##size(void* dst, const void* tmp, int dst_stride, const void* k);
ELV_DECLARE_IDCT(8_2)
ELV_DECLARE_IDCT(8_4)
ELV_DECLARE_IDCT(8_8)
ELV_DECLARE_IDCT(16_2)
ELV_DECLARE_IDCT(16_4)
ELV_DECLARE_IDCT(16_8)
ELV_DECLARE_IDCT(16_16)
}

#define ELV_REPEAT16(v) {v, v, v, v, v, v, v, v, v, v, v, v, v, v, v, v}

// Luma filter coefficients, rounding and sign flipper (0x80)
static ELV_TAB const int8_t PIE_CONST[5][16] ELV_ALIGN16 = {
  ELV_REPEAT16(1), ELV_REPEAT16(-5), ELV_REPEAT16(20), ELV_REPEAT16(16), ELV_REPEAT16(-128),
};

// [frac] -> 8-frac, frac, rounding, sign flipper
#define ELV_CHROMA_COEF(f) {ELV_REPEAT16(8 - f), ELV_REPEAT16(f), ELV_REPEAT16(4), ELV_REPEAT16(-128)}
static ELV_TAB const int8_t PIE_CHROMA_COEF[8][4][16] ELV_ALIGN16 = {
  ELV_CHROMA_COEF(0), ELV_CHROMA_COEF(1), ELV_CHROMA_COEF(2), ELV_CHROMA_COEF(3),
  ELV_CHROMA_COEF(4), ELV_CHROMA_COEF(5), ELV_CHROMA_COEF(6), ELV_CHROMA_COEF(7),
};
#endif  // ELV_PIE

// ---- Motion compensation: block level -----------------------------------------------------------

// Temporary buffers: fetched window, horizontal filter output, second reference's prediction.
struct Scratch {
#ifdef ELV_PIE
  PixelWord fetched[32 * 22 / 4] ELV_ALIGN16;
  PixelWord filtered[32 * 22 / 4] ELV_ALIGN16;
  PixelWord second[16 * 16 / 4] ELV_ALIGN16;
#else
  PixelWord fetched[24 * 24 / 4];
  PixelWord filtered[24 * 24 / 4];
  PixelWord second[16 * 16 / 4];
#endif
};

// The part of fetch() for windows that reach outside the frame
ELV_SLOW void fetch_outside(const uint8_t* ref, int W, int H, int x, int y, int w, int h, uint8_t* out, int stride) {
  for (int i = 0; i < h; i++, out += stride) {
    int src_y = y + i;
    src_y = src_y < 0 ? 0 : src_y >= H ? H - 1 : src_y;
    const uint8_t* row = ref + src_y * W;
    for (int k = 0; k < w; k++) {
      int src_x = x + k;
      out[k] = row[src_x < 0 ? 0 : src_x >= W ? W - 1 : src_x];
    }
  }
}

// Fetch a w x h window from the reference (PSRAM), word aligned. Pixels outside the frame are
// copied from the nearest edge pixel. dst_stride is in words.
ELV_FAST static void fetch(const uint8_t* ref, int W, int H, int x, int y, int w, int h,
                           PixelWord* dst, int dst_stride) {
  // The fast path may read 4 bytes ahead per row; so windows touching the right edge on the
  // last row of the plane take the slow path.
  const bool fast = x >= 0 && y >= 0 && x + w <= W && y + h <= H && (y + h < H || x + w + 4 <= W);
  if (ELV_LIKELY(fast)) {
    const uint8_t* src = ref + y * W + x;
    const int shift = ((intptr_t)src & 3) * 8;
    const PixelWord* row = (const PixelWord*)((intptr_t)src & ~3);
    const int words = (w + 3) >> 2;
    const int row_stride = W >> 2;
    if (!shift) {
      do {
        const PixelWord* in = row;
        PixelWord *out = dst, *out_end = dst + words;
        do {
          *out++ = *in++;
        } while (out != out_end);
        row += row_stride;
        dst += dst_stride;
      } while (--h);
    } else {
      do {
        const PixelWord* in = row;
        PixelWord *out = dst, *out_end = dst + words;
        uint32_t current = *in++;
        do {
          uint32_t next = *in++;
          *out++ = funnel_shift(current, next, shift);
          current = next;
        } while (out != out_end);
        row += row_stride;
        dst += dst_stride;
      } while (--h);
    }
    return;
  }
  fetch_outside(ref, W, H, x, y, w, h, (uint8_t*)dst, dst_stride * 4);
}

#ifdef ELV_PIE
ELV_AI bool window_inside(int W, int H, int x, int y, int w, int h) {
  return ELV_LIKELY(x >= 0 && y >= 0 && x + w <= W && y + h <= H);
}

// Fetch the window into the SIMD buffer. Reads may overrun the window end by up to 47 bytes (SLOT_PAD).
ELV_FAST static void fetch_signed(const uint8_t* ref, int W, int H, int x, int y, int w, int h,
                                  PixelWord* dst, PixelWord* tmp) {
  const uint8_t* src = ref + y * W + x;
  int src_stride = W;
  if (!window_inside(W, H, x, y, w, h)) {
    fetch(ref, W, H, x, y, w, h, tmp, 8);
    src = (const uint8_t*)tmp;
    src_stride = 32;
  }
  if (w > 16) elv_pie_fetch32(dst, src, src_stride, h, PIE_CONST);
  else        elv_pie_fetch16(dst, src, src_stride, h, PIE_CONST);
}

// SIMD counterpart of mc_luma; x, y are full pixels, fx, fy the quarter pixel position.
ELV_AI void mc_luma_simd(const uint8_t* ref, int W, int H, int x, int y, int fx, int fy, int w,
                         int h, PixelWord* dst, int dst_stride, Scratch& scratch) {
  if (!(fx | fy)) {
    if (window_inside(W, H, x, y, w, h)) {
      if (w == 16) elv_pie_copy16(dst, ref + y * W + x, W, dst_stride * 4, h);
      else         elv_pie_copy8(dst, ref + y * W + x, W, dst_stride * 4, h);
    } else {
      fetch(ref, W, H, x, y, w, h, dst, dst_stride);
    }
    return;
  }

  // The 6-tap filter needs 2 pixels before and 3 after in each direction.
  fetch_signed(ref, W, H, x - (fx ? 2 : 0), y - (fy ? 2 : 0), w + (fx ? 5 : 0), h + (fy ? 5 : 0),
               scratch.fetched, scratch.filtered);
  const PixelWord* src = scratch.fetched;
  if (fx) {
    const int rows = h + (fy ? 5 : 0);
    if (fx == 1)      elv_pie_h1(scratch.filtered, src, rows, PIE_CONST);
    else if (fx == 2) elv_pie_h2(scratch.filtered, src, rows, PIE_CONST);
    else              elv_pie_h3(scratch.filtered, src, rows, PIE_CONST);
    src = scratch.filtered;
    if (!fy) {
      if (w == 16) elv_pie_out16(dst, src, dst_stride * 4, h, PIE_CONST);
      else         elv_pie_out8(dst, src, dst_stride * 4, h, PIE_CONST);
      return;
    }
  }
  if (w == 16) {
    if (fy == 1)      elv_pie_v1_16(dst, src, dst_stride * 4, h, PIE_CONST);
    else if (fy == 2) elv_pie_v2_16(dst, src, dst_stride * 4, h, PIE_CONST);
    else              elv_pie_v3_16(dst, src, dst_stride * 4, h, PIE_CONST);
  } else {
    if (fy == 1)      elv_pie_v1_8(dst, src, dst_stride * 4, h, PIE_CONST);
    else if (fy == 2) elv_pie_v2_8(dst, src, dst_stride * 4, h, PIE_CONST);
    else              elv_pie_v3_8(dst, src, dst_stride * 4, h, PIE_CONST);
  }
}

// SIMD counterpart of mc_chroma for 8 pixel width
ELV_AI void mc_chroma8_simd(const uint8_t* ref, int W, int H, int x, int y, int fx, int fy, int h,
                            PixelWord* dst, int dst_stride, Scratch& scratch) {
  const int w = 8;
  if (!(fx | fy)) {
    if (window_inside(W, H, x, y, w, h)) elv_pie_copy8(dst, ref + y * W + x, W, dst_stride * 4, h);
    else                                 fetch(ref, W, H, x, y, w, h, dst, dst_stride);
    return;
  }
  const int rows = h + (fy ? 1 : 0);
  fetch_signed(ref, W, H, x, y, w + (fx ? 1 : 0), rows, scratch.fetched, scratch.filtered);
  const PixelWord* src = scratch.fetched;
  if (fx) {
    elv_pie_ch(scratch.filtered, src, rows, PIE_CHROMA_COEF[fx]);
    src = scratch.filtered;
    if (!fy) {
      elv_pie_out8(dst, src, dst_stride * 4, h, PIE_CONST);
      return;
    }
  }
  elv_pie_cv8(dst, src, dst_stride * 4, h, PIE_CHROMA_COEF[fy]);
}
#endif  // ELV_PIE

// Predict a luma block. (x, y) block position, (mvx, mvy) 1/4 pixel vector, dst_stride in words.
ELV_FAST static void mc_luma(const uint8_t* ref, int W, int H, int x, int y, int mvx, int mvy,
                             int w, int h, PixelWord* dst, int dst_stride, Scratch& scratch) {
  const int fx = mvx & 3, fy = mvy & 3;
  x += mvx >> 2;
  y += mvy >> 2;
#ifdef ELV_PIE
  mc_luma_simd(ref, W, H, x, y, fx, fy, w, h, dst, dst_stride, scratch);
#else
  if (!(fx | fy)) {
    fetch(ref, W, H, x, y, w, h, dst, dst_stride);
    return;
  }

  // The 6-tap filter needs 2 pixels before and 3 after in each direction.
  const int tmp_stride = 6;
  fetch(ref, W, H, x - (fx ? 2 : 0), y - (fy ? 2 : 0), w + (fx ? 5 : 0), h + (fy ? 5 : 0),
        scratch.fetched, tmp_stride);
  const PixelWord* src = scratch.fetched;
  if (fx) {
    PixelWord* out = fy ? scratch.filtered : dst;
    const int out_stride = fy ? tmp_stride : dst_stride;
    const int rows = h + (fy ? 5 : 0);
    if (fx == 1)      filter_horizontal<1>(src, tmp_stride, out, out_stride, w, rows);
    else if (fx == 2) filter_horizontal<2>(src, tmp_stride, out, out_stride, w, rows);
    else              filter_horizontal<3>(src, tmp_stride, out, out_stride, w, rows);
    src = scratch.filtered;
  }
  if (fy == 1)      filter_vertical<1>(src, tmp_stride, dst, dst_stride, w, h);
  else if (fy == 2) filter_vertical<2>(src, tmp_stride, dst, dst_stride, w, h);
  else if (fy == 3) filter_vertical<3>(src, tmp_stride, dst, dst_stride, w, h);
#endif
}

// Predict a chroma block. All sizes are chroma pixels; the vector is in 1/8 pixel on this plane.
ELV_FAST static void mc_chroma(const uint8_t* ref, int W, int H, int x, int y, int mvx, int mvy,
                               int w, int h, PixelWord* dst, int dst_stride, Scratch& scratch) {
  const int fx = mvx & 7, fy = mvy & 7;
  x += mvx >> 3;
  y += mvy >> 3;
#ifdef ELV_PIE
  if (w == 8) {
    mc_chroma8_simd(ref, W, H, x, y, fx, fy, h, dst, dst_stride, scratch);
    return;
  }
#endif
  if (!(fx | fy)) {
    fetch(ref, W, H, x, y, w, h, dst, dst_stride);
    return;
  }

  int rows = h + (fy ? 1 : 0);
  fetch(ref, W, H, x, y, w + (fx ? 1 : 0), rows, scratch.fetched, 3);
  const PixelWord* src = scratch.fetched;
  int src_stride = 3;
  if (fx) {
    PixelWord* out = fy ? scratch.filtered : dst;
    const int out_stride = fy ? 2 : dst_stride;
    const PixelWord* in = src;
    do {
      uint32_t current = in[0];
      for (int k = 0; k < w >> 2; k++) {
        uint32_t next = in[k + 1];
        out[k] = bilinear4(current, (current >> 8) | (next << 24), fx);
        current = next;
      }
      in += 3;
      out += out_stride;
    } while (--rows);
    if (!fy) return;
    src = scratch.filtered;
    src_stride = 2;
  }
  for (int k = 0; k < w >> 2; k++) {
    const PixelWord* in = src + k;
    uint32_t current = *in;
    PixelWord* out = dst + k;
    int n = h;
    do {
      in += src_stride;
      uint32_t next = *in;
      *out = bilinear4(current, next, fy);
      out += dst_stride;
      current = next;
    } while (--n);
  }
}

// dst = average(dst, src). Strides are in words.
ELV_FAST static void average_into(const PixelWord* src, int src_stride, PixelWord* dst,
                                  int dst_stride, int w, int h) {
#ifdef ELV_PIE
  if (w == 16) {
    elv_pie_avg16(dst, src, dst_stride * 4, h, PIE_CONST);
    return;
  }
  if (w == 8) {
    elv_pie_avg8(dst, src, dst_stride * 4, h, PIE_CONST);
    return;
  }
#endif
  do {
    for (int x = 0; x < w >> 2; x++) dst[x] = avg4(src[x], dst[x]);
    src += src_stride;
    dst += dst_stride;
  } while (--h);
}

struct RefPic {
  const uint8_t* plane[3];  // Y, U, V
};

// Predict the three planes of a motion partition. x, y, w, h in luma pixels; strides in 32-bit words.
ELV_FAST static void predict_part(const RefPic* refs, int W, int H, const MotionInfo& motion, int x,
                                  int y, int w, int h, PixelWord* Y, int y_stride, PixelWord* U,
                                  PixelWord* V, int c_stride, Scratch& scratch) {
  const int first = motion.ref == REF_LIST1 ? 1 : 0;
  const int count = motion.ref == REF_BI ? 2 : 1;
  for (int i = 0; i < count; i++) {
    // For bidirectional, the second prediction goes to a temporary buffer, then is averaged with the first.
    const int list = first + i;
    const RefPic& ref = refs[list];
    const int mvx = motion.mv[list][0], mvy = motion.mv[list][1];

    mc_luma(ref.plane[0], W, H, x, y, mvx, mvy, w, h, i ? scratch.second : Y, i ? 4 : y_stride,
            scratch);
    if (i) average_into(scratch.second, 4, Y, y_stride, w, h);

    for (int c = 1; c < 3; c++) {
      PixelWord* dst = c == 1 ? U : V;
      mc_chroma(ref.plane[c], W / 2, H / 2, x / 2, y / 2, mvx, mvy, w / 2, h / 2,
                i ? scratch.second : dst, i ? 4 : c_stride, scratch);
      if (i) average_into(scratch.second, 4, dst, c_stride, w / 2, h / 2);
    }
  }
}

// Copy a full-pel block of any width that is a multiple of 8 (16 rows of luma or 8 of chroma).
ELV_FAST static void copy_wide(const uint8_t* ref, int W, int H, int x, int y, int w, int h, uint8_t* dst,
                               int dst_stride) {
#ifdef ELV_PIE
  if (window_inside(W, H, x, y, w, h)) {
    const uint8_t* src = ref + y * W + x;
    if (dst_stride & 15) {  // chroma when W is not a multiple of 32: every other row is only 8-byte aligned
      for (; w; w -= 8, dst += 8, src += 8) elv_pie_copy8(dst, src, W, dst_stride, h);
      return;
    }
    if ((intptr_t)dst & 15) {  // SIMD stores need aligned addresses; chroma of an odd MB is only 8-byte aligned
      elv_pie_copy8(dst, src, W, dst_stride, h);
      dst += 8, src += 8, w -= 8;
    }
    if (!((intptr_t)src & 15))
      for (; w >= 32; w -= 32, dst += 32, src += 32) elv_pie_copy32a(dst, src, W, dst_stride, h);
    for (; w >= 16; w -= 16, dst += 16, src += 16) elv_pie_copy16(dst, src, W, dst_stride, h);
    if (w) elv_pie_copy8(dst, src, W, dst_stride, h);
    return;
  }
#endif
  fetch(ref, W, H, x, y, w, h, (PixelWord*)dst, dst_stride >> 2);
}

// Predict `count` adjacent 16x16 MBs with the same motion. Same result as predict_part for each, but the
// setup is done once and full-pel references are copied in one piece. Strides are in bytes.
ELV_STAGE void predict_run(const RefPic* refs, int W, int H, const MotionInfo& motion, int x, int y, int count,
                                 uint8_t* Y, int y_stride, uint8_t* U, uint8_t* V, int c_stride, Scratch& scratch) {
  const int first = first_list(motion), last = last_list(motion);
  for (int list = first; list <= last; list++) {
    const int mvx = motion.mv[list][0], mvy = motion.mv[list][1];
    const bool average = list > first;
    PixelWord* const second = scratch.second;
    if (!average && !((mvx | mvy) & 3)) {
      copy_wide(refs[list].plane[0], W, H, x + (mvx >> 2), y + (mvy >> 2), count * 16, 16, Y, y_stride);
    } else {
      for (int i = 0; i < count; i++) {
        PixelWord* dst = (PixelWord*)(Y + i * 16);
        mc_luma(refs[list].plane[0], W, H, x + i * 16, y, mvx, mvy, 16, 16, average ? second : dst,
                average ? 4 : y_stride >> 2, scratch);
        if (average) average_into(second, 4, dst, y_stride >> 2, 16, 16);
      }
    }
    for (int c = 1; c < 3; c++) {
      const uint8_t* ref = refs[list].plane[c];
      uint8_t* plane = c == 1 ? U : V;
      if (!average && !((mvx | mvy) & 7)) {
        copy_wide(ref, W / 2, H / 2, x / 2 + (mvx >> 3), y / 2 + (mvy >> 3), count * 8, 8, plane, c_stride);
        continue;
      }
      for (int i = 0; i < count; i++) {
        PixelWord* dst = (PixelWord*)(plane + i * 8);
        mc_chroma(ref, W / 2, H / 2, x / 2 + i * 8, y / 2, mvx, mvy, 8, 8, average ? second : dst,
                  average ? 4 : c_stride >> 2, scratch);
        if (average) average_into(second, 4, dst, c_stride >> 2, 8, 8);
      }
    }
  }
}

}  // namespace elv
