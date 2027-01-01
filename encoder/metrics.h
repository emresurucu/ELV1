// SAD, SATD and SSE kernels: SSE2 and NEON versions with identical results.
//
//   sad       sum of absolute differences; w = 16 or 8
//   sad_quads sads of the four 8x8s of a 16x16, separately
//   sad8x4_x16  8x4 sads at 16 adjacent positions (b, b + 1, ...)
//   satd8x8   sum of absolute values in the Hadamard transform of an 8x8 difference / 8
//   average16 rounded average of two predictions; dst stride 16, w = 16 or 8
//   average_row   rounded average of n pixels
//   half_pel_row  half-pel luma filter of elv.h, (a - 5b + 20c + 20d - 5e + f + 16) >> 5, on n pixels
#pragma once
#include "common.h"

#ifdef __ARM_NEON
#include <arm_neon.h>
#else
#include <emmintrin.h>
#ifdef __SSSE3__
#include <tmmintrin.h>
#endif
#ifdef __SSE4_1__
#include <smmintrin.h>
#endif
#endif

#ifdef __ARM_NEON

static inline int sad(const u8* a, int as, const u8* b, int bs, int w, int h) {
  uint16x8_t sum = vdupq_n_u16(0);
  if (w == 16) {
    for (; h--; a += as, b += bs) sum = vpadalq_u8(sum, vabdq_u8(vld1q_u8(a), vld1q_u8(b)));
  } else {
    for (; h--; a += as, b += bs) sum = vabal_u8(sum, vld1_u8(a), vld1_u8(b));
  }
  return vaddlvq_u16(sum);
}

static inline void sad_quads(const u8* a, int as, const u8* b, int bs, int out[4]) {
  for (int half = 0; half < 2; half++) {
    uint16x8_t sum = vdupq_n_u16(0);
    for (int y = 0; y < 8; y++, a += as, b += bs) sum = vpadalq_u8(sum, vabdq_u8(vld1q_u8(a), vld1q_u8(b)));
    out[half * 2] = vaddv_u16(vget_low_u16(sum));
    out[half * 2 + 1] = vaddv_u16(vget_high_u16(sum));
  }
}

static inline void sad8x4_x16(const u8* a, int as, const u8* b, int bs, uint16_t out[16]) {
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

static inline void hadamard8(int16x8_t r[8]) {
  for (int step = 4; step; step >>= 1)
    for (int i = 0; i < 8; i++) {
      if (i & step) continue;
      const int16x8_t u = r[i], v = r[i + step];
      r[i] = vaddq_s16(u, v);
      r[i + step] = vsubq_s16(u, v);
    }
}

static inline void transpose8x8(int16x8_t r[8]) {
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

static inline int satd8x8(const u8* a, int as, const u8* b, int bs) {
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

static inline void average16(u8* dst, const u8* a, int as, const u8* b, int bs, int w, int h) {
  for (; h--; dst += 16, a += as, b += bs) {
    if (w == 16) vst1q_u8(dst, vrhaddq_u8(vld1q_u8(a), vld1q_u8(b)));
    else         vst1_u8(dst, vrhadd_u8(vld1_u8(a), vld1_u8(b)));
  }
}

static inline void average_row(u8* dst, const u8* a, const u8* b, int n) {
  int x = 0;
  for (; x + 16 <= n; x += 16) vst1q_u8(dst + x, vrhaddq_u8(vld1q_u8(a + x), vld1q_u8(b + x)));
  for (; x < n; x++) dst[x] = (a[x] + b[x] + 1) >> 1;
}

static inline uint8x8_t half_pel8(const u8* a, const u8* b, const u8* c, const u8* d, const u8* e, const u8* f) {
  int16x8_t sum = vreinterpretq_s16_u16(vaddl_u8(vld1_u8(a), vld1_u8(f)));
  sum = vmlaq_n_s16(sum, vreinterpretq_s16_u16(vaddl_u8(vld1_u8(c), vld1_u8(d))), 20);
  sum = vmlsq_n_s16(sum, vreinterpretq_s16_u16(vaddl_u8(vld1_u8(b), vld1_u8(e))), 5);
  return vqrshrun_n_s16(sum, 5);
}

#else

static __m128i load16(const u8* p) { return _mm_loadu_si128((const __m128i*)p); }
static __m128i load8(const u8* p) { return _mm_loadl_epi64((const __m128i*)p); }

static inline int sad(const u8* a, int as, const u8* b, int bs, int w, int h) {
  __m128i sum = _mm_setzero_si128();
  if (w == 16) {
    for (; h--; a += as, b += bs) sum = _mm_add_epi32(sum, _mm_sad_epu8(load16(a), load16(b)));
    return _mm_cvtsi128_si32(sum) + _mm_extract_epi16(sum, 4);
  }
  for (; h--; a += as, b += bs) sum = _mm_add_epi32(sum, _mm_sad_epu8(load8(a), load8(b)));
  return _mm_cvtsi128_si32(sum);
}

static inline void sad_quads(const u8* a, int as, const u8* b, int bs, int out[4]) {
  for (int half = 0; half < 2; half++) {
    __m128i sum = _mm_setzero_si128();
    for (int y = 0; y < 8; y++, a += as, b += bs) sum = _mm_add_epi32(sum, _mm_sad_epu8(load16(a), load16(b)));
    out[half * 2] = _mm_cvtsi128_si32(sum);
    out[half * 2 + 1] = _mm_extract_epi16(sum, 4);
  }
}

static inline void sad8x4_x16(const u8* a, int as, const u8* b, int bs, uint16_t out[16]) {
#ifdef __SSE4_1__
  __m128i low = _mm_setzero_si128(), high = low;
  for (int y = 0; y < 4; y++, a += as, b += bs) {
    const __m128i block = load8(a), first = load16(b), second = load16(b + 8);
    low = _mm_add_epi16(low, _mm_add_epi16(_mm_mpsadbw_epu8(first, block, 0), _mm_mpsadbw_epu8(first, block, 5)));
    high = _mm_add_epi16(high, _mm_add_epi16(_mm_mpsadbw_epu8(second, block, 0), _mm_mpsadbw_epu8(second, block, 5)));
  }
  _mm_storeu_si128((__m128i*)out, low);
  _mm_storeu_si128((__m128i*)(out + 8), high);
#else
  for (int i = 0; i < 16; i++) out[i] = sad(a, as, b + i, bs, 8, 4);
#endif
}

static inline void transpose8x8(__m128i r[8]) {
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

static inline void butterfly(__m128i& a, __m128i& b) {
  const __m128i t = a;
  a = _mm_add_epi16(t, b);
  b = _mm_sub_epi16(t, b);
}

static inline __m128i abs16(__m128i v) {
#ifdef __SSSE3__
  return _mm_abs_epi16(v);
#else
  return _mm_max_epi16(v, _mm_sub_epi16(_mm_setzero_si128(), v));
#endif
}

static inline int satd8x8(const u8* a, int as, const u8* b, int bs) {
  const __m128i zero = _mm_setzero_si128();
  auto row = [&](int i) {
    return _mm_sub_epi16(_mm_unpacklo_epi8(load8(a + i * as), zero), _mm_unpacklo_epi8(load8(b + i * bs), zero));
  };
  __m128i r[8] = {row(0), row(1), row(2), row(3), row(4), row(5), row(6), row(7)};
  auto first_two_steps = [&] {
    butterfly(r[0], r[4]); butterfly(r[1], r[5]); butterfly(r[2], r[6]); butterfly(r[3], r[7]);
    butterfly(r[0], r[2]); butterfly(r[1], r[3]); butterfly(r[4], r[6]); butterfly(r[5], r[7]);
  };
  first_two_steps();
  butterfly(r[0], r[1]); butterfly(r[2], r[3]); butterfly(r[4], r[5]); butterfly(r[6], r[7]);
  transpose8x8(r);
  first_two_steps();
  // The last step is not needed: |u + v| + |u - v| = 2 max(|u|, |v|)
  auto largest = [&](int i) { return _mm_max_epi16(abs16(r[i]), abs16(r[i + 1])); };
  const __m128i sum16 = _mm_add_epi16(_mm_add_epi16(largest(0), largest(2)), _mm_add_epi16(largest(4), largest(6)));
  __m128i sum = _mm_madd_epi16(sum16, _mm_set1_epi16(1));
  sum = _mm_add_epi32(sum, _mm_shuffle_epi32(sum, 0x4e));
  sum = _mm_add_epi32(sum, _mm_shuffle_epi32(sum, 0xb1));
  return (_mm_cvtsi128_si32(sum) + 2) >> 2;
}

static inline void average16(u8* dst, const u8* a, int as, const u8* b, int bs, int w, int h) {
  for (; h--; dst += 16, a += as, b += bs) {
    if (w == 16) _mm_storeu_si128((__m128i*)dst, _mm_avg_epu8(load16(a), load16(b)));
    else         _mm_storel_epi64((__m128i*)dst, _mm_avg_epu8(load8(a), load8(b)));
  }
}

static inline void average_row(u8* dst, const u8* a, const u8* b, int n) {
  int x = 0;
  for (; x + 16 <= n; x += 16) _mm_storeu_si128((__m128i*)(dst + x), _mm_avg_epu8(load16(a + x), load16(b + x)));
  for (; x < n; x++) dst[x] = (a[x] + b[x] + 1) >> 1;
}

static __m128i half_pel8(const u8* a, const u8* b, const u8* c, const u8* d, const u8* e, const u8* f) {
  const __m128i zero = _mm_setzero_si128();
  auto sum = [&](const u8* p, const u8* q) {
    return _mm_add_epi16(_mm_unpacklo_epi8(load8(p), zero), _mm_unpacklo_epi8(load8(q), zero));
  };
  const __m128i t = _mm_sub_epi16(_mm_slli_epi16(sum(c, d), 2), sum(b, e));  // 5 * (4(c + d) - (b + e))
  const __m128i s = _mm_add_epi16(_mm_add_epi16(_mm_slli_epi16(t, 2), t), _mm_add_epi16(sum(a, f), _mm_set1_epi16(16)));
  return _mm_srai_epi16(s, 5);
}

#endif

static inline void half_pel_row(u8* dst, const u8* a, const u8* b, const u8* c, const u8* d, const u8* e, const u8* f, int n) {
  int x = 0;
#ifdef __ARM_NEON
  for (; x + 8 <= n; x += 8) vst1_u8(dst + x, half_pel8(a + x, b + x, c + x, d + x, e + x, f + x));
#else
  for (; x + 16 <= n; x += 16)
    _mm_storeu_si128((__m128i*)(dst + x), _mm_packus_epi16(half_pel8(a + x, b + x, c + x, d + x, e + x, f + x),
        half_pel8(a + x + 8, b + x + 8, c + x + 8, d + x + 8, e + x + 8, f + x + 8)));
#endif
  for (; x < n; x++) dst[x] = clip_u8((a[x] - 5 * b[x] + 20 * c[x] + 20 * d[x] - 5 * e[x] + f[x] + 16) >> 5);
}

static inline int satd(const u8* a, int as, const u8* b, int bs, int w, int h) {
  int sum = 0;
  for (int y = 0; y < h; y += 8)
    for (int x = 0; x < w; x += 8) sum += satd8x8(a + y * as + x, as, b + y * bs + x, bs);
  return sum;
}

static inline int satd4x4(const u8* a, int as, const u8* b, int bs) {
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
static inline int64_t sse(const u8* a, int as, const u8* b, int bs, int w, int h) {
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
