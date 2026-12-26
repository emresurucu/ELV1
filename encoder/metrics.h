// SAD, SATD and SSE kernels: SSE2 and NEON versions with identical results.
//
//   sad       sum of absolute differences; w = 16 or 8
//   sad_quads sads of the four 8x8s of a 16x16, separately
//   sad8x4_x16  8x4 sads at 16 adjacent positions (b, b + 1, ...)
//   satd8x8   sum of absolute values in the Hadamard transform of an 8x8 difference / 8
//   average16 rounded average of two predictions; dst stride 16, w = 16 or 8
#pragma once
#include "common.h"

#ifdef __ARM_NEON
#include <arm_neon.h>
#else
#include <emmintrin.h>
#endif

#ifdef __ARM_NEON

static int sad(const u8* a, int as, const u8* b, int bs, int w, int h) {
  uint16x8_t sum = vdupq_n_u16(0);
  if (w == 16) {
    for (; h--; a += as, b += bs) sum = vpadalq_u8(sum, vabdq_u8(vld1q_u8(a), vld1q_u8(b)));
  } else {
    for (; h--; a += as, b += bs) sum = vabal_u8(sum, vld1_u8(a), vld1_u8(b));
  }
  return vaddlvq_u16(sum);
}

static void sad_quads(const u8* a, int as, const u8* b, int bs, int out[4]) {
  for (int half = 0; half < 2; half++) {
    uint16x8_t sum = vdupq_n_u16(0);
    for (int y = 0; y < 8; y++, a += as, b += bs) sum = vpadalq_u8(sum, vabdq_u8(vld1q_u8(a), vld1q_u8(b)));
    out[half * 2] = vaddv_u16(vget_low_u16(sum));
    out[half * 2 + 1] = vaddv_u16(vget_high_u16(sum));
  }
}

static void sad8x4_x16(const u8* a, int as, const u8* b, int bs, uint16_t out[16]) {
  uint16x8_t low = vdupq_n_u16(0), high = low;
  for (int y = 0; y < 4; y++, a += as, b += bs)
    for (int x = 0; x < 8; x++) {
      const uint8x16_t pixel = vdupq_n_u8(a[x]), row = vld1q_u8(b + x);
      low = vabal_u8(low, vget_low_u8(pixel), vget_low_u8(row));
      high = vabal_high_u8(high, pixel, row);
    }
  vst1q_u16(out, low);
  vst1q_u16(out + 8, high);
}

static void hadamard8(int16x8_t r[8]) {
  for (int step = 4; step; step >>= 1)
    for (int i = 0; i < 8; i++) {
      if (i & step) continue;
      const int16x8_t u = r[i], v = r[i + step];
      r[i] = vaddq_s16(u, v);
      r[i + step] = vsubq_s16(u, v);
    }
}

static void transpose8x8(int16x8_t r[8]) {
  int16x8_t a[8];
  int32x4_t b[8];
  for (int i = 0; i < 8; i += 2) {
    a[i] = vtrn1q_s16(r[i], r[i + 1]);
    a[i + 1] = vtrn2q_s16(r[i], r[i + 1]);
  }
  for (int i = 0; i < 8; i++) {
    if (i & 2) continue;
    b[i] = vtrn1q_s32(vreinterpretq_s32_s16(a[i]), vreinterpretq_s32_s16(a[i + 2]));
    b[i + 2] = vtrn2q_s32(vreinterpretq_s32_s16(a[i]), vreinterpretq_s32_s16(a[i + 2]));
  }
  for (int i = 0; i < 4; i++) {
    r[i] = vreinterpretq_s16_s64(vtrn1q_s64(vreinterpretq_s64_s32(b[i]), vreinterpretq_s64_s32(b[i + 4])));
    r[i + 4] = vreinterpretq_s16_s64(vtrn2q_s64(vreinterpretq_s64_s32(b[i]), vreinterpretq_s64_s32(b[i + 4])));
  }
}

static int satd8x8(const u8* a, int as, const u8* b, int bs) {
  int16x8_t r[8];
  for (int i = 0; i < 8; i++)
    r[i] = vreinterpretq_s16_u16(vsubl_u8(vld1_u8(a + i * as), vld1_u8(b + i * bs)));
  hadamard8(r);
  transpose8x8(r);
  hadamard8(r);
  uint32x4_t sum = vdupq_n_u32(0);
  for (int i = 0; i < 8; i++) sum = vpadalq_u16(sum, vreinterpretq_u16_s16(vabsq_s16(r[i])));
  return (vaddvq_u32(sum) + 4) >> 3;
}

static void average16(u8* dst, const u8* a, int as, const u8* b, int bs, int w, int h) {
  for (; h--; dst += 16, a += as, b += bs) {
    if (w == 16) vst1q_u8(dst, vrhaddq_u8(vld1q_u8(a), vld1q_u8(b)));
    else         vst1_u8(dst, vrhadd_u8(vld1_u8(a), vld1_u8(b)));
  }
}

#else

static __m128i load16(const u8* p) { return _mm_loadu_si128((const __m128i*)p); }
static __m128i load8(const u8* p) { return _mm_loadl_epi64((const __m128i*)p); }

static int sad(const u8* a, int as, const u8* b, int bs, int w, int h) {
  __m128i sum = _mm_setzero_si128();
  if (w == 16) {
    for (; h--; a += as, b += bs) sum = _mm_add_epi32(sum, _mm_sad_epu8(load16(a), load16(b)));
    return _mm_cvtsi128_si32(sum) + _mm_extract_epi16(sum, 4);
  }
  for (; h--; a += as, b += bs) sum = _mm_add_epi32(sum, _mm_sad_epu8(load8(a), load8(b)));
  return _mm_cvtsi128_si32(sum);
}

static void sad_quads(const u8* a, int as, const u8* b, int bs, int out[4]) {
  for (int half = 0; half < 2; half++) {
    __m128i sum = _mm_setzero_si128();
    for (int y = 0; y < 8; y++, a += as, b += bs) sum = _mm_add_epi32(sum, _mm_sad_epu8(load16(a), load16(b)));
    out[half * 2] = _mm_cvtsi128_si32(sum);
    out[half * 2 + 1] = _mm_extract_epi16(sum, 4);
  }
}

static void sad8x4_x16(const u8* a, int as, const u8* b, int bs, uint16_t out[16]) {
  for (int i = 0; i < 16; i++) out[i] = sad(a, as, b + i, bs, 8, 4);
}

static void transpose8x8(__m128i r[8]) {
  __m128i a[8], b[8];
  for (int i = 0; i < 4; i++) {
    a[i * 2] = _mm_unpacklo_epi16(r[i * 2], r[i * 2 + 1]);
    a[i * 2 + 1] = _mm_unpackhi_epi16(r[i * 2], r[i * 2 + 1]);
  }
  for (int half = 0; half < 8; half += 4)
    for (int i = 0; i < 2; i++) {
      b[half + i * 2] = _mm_unpacklo_epi32(a[half + i], a[half + i + 2]);
      b[half + i * 2 + 1] = _mm_unpackhi_epi32(a[half + i], a[half + i + 2]);
    }
  for (int i = 0; i < 4; i++) {
    r[i * 2] = _mm_unpacklo_epi64(b[i], b[i + 4]);
    r[i * 2 + 1] = _mm_unpackhi_epi64(b[i], b[i + 4]);
  }
}

static int satd8x8(const u8* a, int as, const u8* b, int bs) {
  const __m128i zero = _mm_setzero_si128(), one = _mm_set1_epi16(1);
  __m128i r[8];
  for (int i = 0; i < 8; i++)
    r[i] = _mm_sub_epi16(_mm_unpacklo_epi8(load8(a + i * as), zero),
                         _mm_unpacklo_epi8(load8(b + i * bs), zero));
  for (int pass = 0; pass < 2; pass++) {
    for (int step = 4; step; step >>= 1)
      for (int i = 0; i < 8; i++) {
        if (i & step) continue;
        __m128i u = r[i], v = r[i + step];
        r[i] = _mm_add_epi16(u, v);
        r[i + step] = _mm_sub_epi16(u, v);
      }
    if (pass == 0) transpose8x8(r);
  }
  __m128i sum = zero;
  for (int i = 0; i < 8; i++) {
    __m128i magnitude = _mm_max_epi16(r[i], _mm_sub_epi16(zero, r[i]));
    sum = _mm_add_epi32(sum, _mm_madd_epi16(magnitude, one));
  }
  sum = _mm_add_epi32(sum, _mm_srli_si128(sum, 8));
  sum = _mm_add_epi32(sum, _mm_srli_si128(sum, 4));
  return (_mm_cvtsi128_si32(sum) + 4) >> 3;
}

static void average16(u8* dst, const u8* a, int as, const u8* b, int bs, int w, int h) {
  for (; h--; dst += 16, a += as, b += bs) {
    if (w == 16) _mm_storeu_si128((__m128i*)dst, _mm_avg_epu8(load16(a), load16(b)));
    else         _mm_storel_epi64((__m128i*)dst, _mm_avg_epu8(load8(a), load8(b)));
  }
}

#endif

static int satd(const u8* a, int as, const u8* b, int bs, int w, int h) {
  int sum = 0;
  for (int y = 0; y < h; y += 8)
    for (int x = 0; x < w; x += 8) sum += satd8x8(a + y * as + x, as, b + y * bs + x, bs);
  return sum;
}

static int satd4x4(const u8* a, int as, const u8* b, int bs) {
  int d[16];
  for (int y = 0; y < 4; y++)
    for (int x = 0; x < 4; x++) d[y * 4 + x] = a[y * as + x] - b[y * bs + x];
  for (int pass = 0; pass < 2; pass++)
    for (int i = 0; i < 4; i++) {
      const int s = pass ? 4 : 1;
      int* v = d + (pass ? i : i * 4);
      int a0 = v[0] + v[s], a1 = v[0] - v[s];
      int a2 = v[2 * s] + v[3 * s], a3 = v[2 * s] - v[3 * s];
      v[0] = a0 + a2;
      v[s] = a1 + a3;
      v[2 * s] = a0 - a2;
      v[3 * s] = a1 - a3;
    }
  int sum = 0;
  for (int v : d) sum += abs(v);
  return (sum + 1) >> 1;
}

// Frame sum of squared errors
static int64_t sse(const u8* a, int as, const u8* b, int bs, int w, int h) {
  int64_t sum = 0;
  for (; h--; a += as, b += bs) {
    int row = 0;
    for (int x = 0; x < w; x++) {
      int d = a[x] - b[x];
      row += d * d;
    }
    sum += row;
  }
  return sum;
}
