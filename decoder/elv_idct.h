// ELV shared core: Inverse DCT. Part of elv.h; bit-exact between encoder and decoder.
#pragma once
#include "elv.h"

namespace elv {

// ---- Inverse DCT --------------------------------------------------------------------------------
//
// Scaled LLM algorithm, constants with 11 fraction bits. HalfIdct<N, M> splits the 1-D N-point
// transform into even and odd halves: out[n] = even[n] + odd[n], out[N-1-n] = even[n] - odd[n].
// M is the number of inputs that may be nonzero; the rest are constant 0, so the compiler drops them.

#define ELV_FIX(x) ((int)((x) * 2048 + 0.5))
#define ELV_INPUT(k) ((k) < M ? in[(k) * stride] : 0)

template <int N, int M>
struct HalfIdct;

template <int M>
struct HalfIdct<4, M> {
  ELV_AI constexpr void run(const int32_t* in, int stride, int* even, int* odd) {
    int x0 = ELV_INPUT(0), x1 = ELV_INPUT(1), x2 = ELV_INPUT(2), x3 = ELV_INPUT(3);
    even[0] = (x0 + x2) * 2048;
    even[1] = (x0 - x2) * 2048;
    int z = (x1 + x3) * ELV_FIX(0.541196100);
    odd[0] = z + x1 * ELV_FIX(0.765366865);
    odd[1] = z - x3 * ELV_FIX(1.847759065);
  }
};

template <int M>
struct HalfIdct<8, M> {
  ELV_AI constexpr void run(const int32_t* in, int stride, int* even, int* odd) {
    int a[2] = {}, b[2] = {};
    HalfIdct<4, (M + 1) / 2>::run(in, stride * 2, a, b);
    even[0] = a[0] + b[0];
    even[3] = a[0] - b[0];
    even[1] = a[1] + b[1];
    even[2] = a[1] - b[1];

    int x1 = ELV_INPUT(1), x3 = ELV_INPUT(3), x5 = ELV_INPUT(5), x7 = ELV_INPUT(7);
    int z5 = (x7 + x3 + x5 + x1) * ELV_FIX(1.175875602);
    int z1 = -(x7 + x1) * ELV_FIX(0.899976223);
    int z2 = -(x5 + x3) * ELV_FIX(2.562915447);
    int z3 = z5 - (x7 + x3) * ELV_FIX(1.961570560);
    int z4 = z5 - (x5 + x1) * ELV_FIX(0.390180644);
    odd[3] = x7 * ELV_FIX(0.298631336) + z1 + z3;
    odd[2] = x5 * ELV_FIX(2.053119869) + z2 + z4;
    odd[1] = x3 * ELV_FIX(3.072711026) + z2 + z3;
    odd[0] = x1 * ELV_FIX(1.501321110) + z1 + z4;
  }
};

template <int M>
struct HalfIdct<16, M> {
  ELV_AI constexpr int descale(int v) { return (v + 1024) >> 11; }

  ELV_AI constexpr void run(const int32_t* in, int stride, int* even, int* odd) {
    int a[4] = {}, b[4] = {};
    HalfIdct<8, (M + 1) / 2>::run(in, stride * 2, a, b);
    for (int i = 0; i < 4; i++) {
      even[i] = a[i] + b[i];
      even[7 - i] = a[i] - b[i];
    }

    // The odd half is an 8-point DCT-IV: pre-rotation, 4-point complex FFT, post-rotation.
    int r[8] = {};
    rotate(in, stride, r);
    for (int i = 0; i < 8; i++) r[i] = descale(r[i]);
    finish(r, odd);
  }

  // Pre-rotation: r = {re0, im0, re1, im1, re2, im2, re3, im3}
  ELV_AI constexpr void rotate(const int32_t* in, int stride, int* r) {
    int x1 = ELV_INPUT(1), x3 = ELV_INPUT(3), x5 = ELV_INPUT(5), x7 = ELV_INPUT(7);
    int x9 = ELV_INPUT(9), x11 = ELV_INPUT(11), x13 = ELV_INPUT(13), x15 = ELV_INPUT(15);
    r[0] = x1 * ELV_FIX(0.995184727) + x15 * ELV_FIX(0.098017140);
    r[1] = x15 * ELV_FIX(0.995184727) - x1 * ELV_FIX(0.098017140);
    r[2] = x5 * ELV_FIX(0.881921264) + x11 * ELV_FIX(0.471396737);
    r[3] = x11 * ELV_FIX(0.881921264) - x5 * ELV_FIX(0.471396737);
    r[4] = x9 * ELV_FIX(0.634393284) + x7 * ELV_FIX(0.773010453);
    r[5] = x7 * ELV_FIX(0.634393284) - x9 * ELV_FIX(0.773010453);
    r[6] = x13 * ELV_FIX(0.290284677) + x3 * ELV_FIX(0.956940336);
    r[7] = x3 * ELV_FIX(0.290284677) - x13 * ELV_FIX(0.956940336);
  }

  // FFT and post-rotation
  ELV_AI constexpr void finish(const int* r, int* odd) {
    int re0 = r[0], im0 = r[1], re1 = r[2], im1 = r[3], re2 = r[4], im2 = r[5], re3 = r[6], im3 = r[7];
    int sum02_re = re0 + re2, sum02_im = im0 + im2, dif02_re = re0 - re2, dif02_im = im0 - im2;
    int sum13_re = re1 + re3, sum13_im = im1 + im3, dif13_re = re1 - re3, dif13_im = im1 - im3;
    int p0 = sum02_re + sum13_re, q0 = sum02_im + sum13_im;
    int p2 = sum02_re - sum13_re, q2 = sum02_im - sum13_im;
    int p1 = dif02_re + dif13_im, q1 = dif02_im - dif13_re;
    int p3 = dif02_re - dif13_im, q3 = dif02_im + dif13_re;

    odd[0] = p0 * ELV_FIX(1.414213562);
    odd[7] = -q0 * ELV_FIX(1.414213562);
    odd[2] = p1 * ELV_FIX(1.306562965) + q1 * ELV_FIX(0.541196100);
    odd[5] = p1 * ELV_FIX(0.541196100) - q1 * ELV_FIX(1.306562965);
    odd[4] = p2 * ELV_FIX(1.000000000) + q2 * ELV_FIX(1.000000000);
    odd[3] = p2 * ELV_FIX(1.000000000) - q2 * ELV_FIX(1.000000000);
    odd[6] = p3 * ELV_FIX(0.541196100) + q3 * ELV_FIX(1.306562965);
    odd[1] = p3 * ELV_FIX(1.306562965) - q3 * ELV_FIX(0.541196100);
  }
};

// Merge signed 16-bit lanes biased by +256, with clipping
ELV_SLOW uint32_t clip_lanes16(uint32_t even, uint32_t odd) {
  int p0 = int16_t(even), p2 = int(even - (uint32_t)p0) >> 16;
  int p1 = int16_t(odd), p3 = int(odd - (uint32_t)p1) >> 16;
  return clip_u8(p0 - 256) | clip_u8(p1 - 256) << 8 | clip_u8(p2 - 256) << 16 |
         (uint32_t)clip_u8(p3 - 256) << 24;
}

// Put two signed residuals into the lanes
ELV_AI uint32_t residual_lanes(int low, int high) { return low + ((uint32_t)high << 16); }

// Add residual to 4 pixels. even = residuals of pixels 0 and 2, odd = of 1 and 3 (residual_lanes).
ELV_AI uint32_t add_residual4(uint32_t pixels, uint32_t even, uint32_t odd) {
  even += even_pixels(pixels) + LANE_BIAS;
  odd += odd_pixels(pixels) + LANE_BIAS;
  if (ELV_UNLIKELY(((even ^ LANE_BIAS) | (odd ^ LANE_BIAS)) & ODD_MASK)) return clip_lanes16(even, odd);
  return interleave(even, odd);
}

// Column pass: processes only the first `columns` columns.
template <int N, int M>
ELV_FAST static void idct_columns(const int32_t* coef, int32_t* tmp, int columns) {
  int even[N / 2], odd[N / 2];
  const int32_t* end = coef + columns;
  do {
    HalfIdct<N, M>::run(coef, N, even, odd);
    for (int n = 0; n < N / 2; n++) {
      tmp[n * N] = (even[n] + odd[n] + 1024) >> 11;
      tmp[(N - 1 - n) * N] = (even[n] - odd[n] + 1024) >> 11;
    }
    coef++;
    tmp++;
  } while (coef != end);
}

// Row pass: adds the result straight to the pixels.
template <int N, int M, int Shift>
ELV_FAST static void idct_rows(const int32_t* tmp, uint8_t* dst, int dst_stride) {
  int even[N / 2], odd[N / 2], rows = N;
  do {
    HalfIdct<N, M>::run(tmp, 1, even, odd);
    int r[N];
    for (int n = 0; n < N / 2; n++) {
      int rounded = even[n] + (1 << (Shift - 1));
      r[n] = (rounded + odd[n]) >> Shift;
      r[N - 1 - n] = (rounded - odd[n]) >> Shift;
    }
    for (int x = 0; x < N; x += 4) {
      PixelWord* out = (PixelWord*)(dst + x);
      *out = add_residual4(*out, residual_lanes(r[x], r[x + 2]), residual_lanes(r[x + 1], r[x + 3]));
    }
    tmp += N;
    dst += dst_stride;
  } while (--rows);
}

// Block with only a DC coefficient: add the same value to all pixels.
template <int N, int Shift>
ELV_AI void idct_add_dc(int32_t* coef, uint8_t* dst, int dst_stride) {
  int dc = (coef[0] * 2048 + 1024) >> 11;
  dc = (dc * 2048 + (1 << (Shift - 1))) >> Shift;
  coef[0] = 0;
  if (!dc) return;
#ifdef ELV_PIE
  if (N > 4) {
    const int v = clamp_symmetric(dc, 254);  // so it splits into two int8; the result still saturates
    int8_t halves[2] = {(int8_t)(v >> 1), (int8_t)(v - (v >> 1))};
    if (N == 16) elv_pie_dc16(dst, dst_stride, 16, halves, PIE_CONST);
    else         elv_pie_dc8(dst, dst_stride, 8, halves, PIE_CONST);
    return;
  }
#endif
  const uint32_t lanes = residual_lanes(dc, dc);
  for (int y = 0; y < N; y++, dst += dst_stride)
    for (int x = 0; x < N; x += 4)
      *(PixelWord*)(dst + x) = add_residual4(*(PixelWord*)(dst + x), lanes, lanes);
}

#ifdef ELV_PIE
// Multiplier tables of the SIMD inverse DCT: the matrix form of HalfIdct, derived from it at compile time.
// The odd half of the 16-point transform takes two steps: r0..r7 (re0, im0, ... im3) are computed and
// shifted by 11 bits, then the output is formed linearly from them and the even inputs.
template <int N, int M>
struct IdctTables {
  // Terms: even inputs (all inputs for 8-point), then the r's that are nonzero with M inputs
  static constexpr int INPUTS = N == 8 ? M : M / 2;
  static constexpr int R_COUNT = N == 8 ? 0 : M == 2 ? 2 : M == 4 ? 4 : 8;
  static constexpr int TERMS = (INPUTS + R_COUNT + 1) & ~1;  // padded to even, the extra multiplier is 0
  static constexpr int ODD = N == 8 ? 0 : (M / 2 + 1) & ~1;
  static constexpr int ROW_WIDTH = TERMS > 8 ? 16 : 8;

  // Common start of both passes: rounding, second pass rounding added to DC, upper limit
  int16_t cols_head[3][8] = {}, r_matrix[N == 16 ? 8 : 0][8];
  int16_t cols[N][ROW_WIDTH] = {};                   // [output][term]
  int16_t rows_head[3][8] = {}, rows[ODD + TERMS * (N / 8)][8] = {};  // [term][output]

  static constexpr int r_index(int k) { return M == 4 && k >= 2 ? k + 4 : k; }

  constexpr IdctTables() : r_matrix() {
    for (int i = 0; i < 8; i++) {
      cols_head[0][i] = rows_head[0][i] = 1024;
      cols_head[2][i] = rows_head[2][i] = 255;
    }
    rows_head[1][0] = N == 8 ? 64 : 128;

    int matrix[16][16] = {};  // [output][term]
    for (int term = 0; term < INPUTS + R_COUNT; term++) {
      int even[8] = {}, odd[8] = {};
      if (term < INPUTS) {
        int32_t in[16] = {};
        in[N == 8 ? term : term * 2] = 1;
        HalfIdct<N, N>::run(in, 1, even, odd);
      } else {
        int r[8] = {};
        r[r_index(term - INPUTS)] = 1;
        odd_from_r(r, odd);
      }
      for (int n = 0; n < N / 2; n++) {
        matrix[n][term] = even[n] + odd[n];
        matrix[N - 1 - n][term] = even[n] - odd[n];
      }
    }
    for (int n = 0; n < N; n++)
      for (int term = 0; term < TERMS; term++) {
        cols[n][term] = matrix[n][term];
        rows[ODD + n / 8 * TERMS + term][n % 8] = matrix[n][term];
      }
    if (N == 16) fill_r_matrix();
  }

 private:
  static constexpr void odd_from_r(const int* r, int* odd) { HalfIdct<16, 16>::finish(r, odd); }
  constexpr void fill_r_matrix() {
    for (int k = 0; k < 8; k++) {
      int32_t in[16] = {};
      in[2 * k + 1] = 1;
      int r[8] = {};
      HalfIdct<16, 16>::rotate(in, 1, r);
      for (int j = 0; j < 8; j++) {
        r_matrix[j][k] = r[j];
        if (k < M / 2) rows[k][j] = r[j];
      }
    }
  }
};
template <int N, int M>
static ELV_TAB constexpr IdctTables<N, M> IDCT_TABLES ELV_ALIGN16 = IdctTables<N, M>();

template <int N, int M>
ELV_AI void idct_columns_simd(int32_t* coef, int16_t* tmp, int columns, void* scratch) {
  const void* k = IDCT_TABLES<N, M>.cols_head;
  for (int x = 0; x < columns; x += 8, coef += 8, tmp += 8 * N) {
    if (N == 8)       (M == 2 ? elv_pie_idct_cols8_2 : M == 4 ? elv_pie_idct_cols8_4 : elv_pie_idct_cols8_8)(tmp, coef, k, scratch);
    else if (M <= 4)  (M == 2 ? elv_pie_idct_cols16_2 : elv_pie_idct_cols16_4)(tmp, coef, k, scratch);
    else              (M == 8 ? elv_pie_idct_cols16_8 : elv_pie_idct_cols16_16)(tmp, coef, k, scratch);
  }
}

template <int N, int M>
ELV_AI void idct_rows_simd(const int16_t* tmp, uint8_t* dst, int dst_stride) {
  const void* k = IDCT_TABLES<N, M>.rows_head;
  if (N == 8)       (M == 2 ? elv_pie_idct_rows8_2 : M == 4 ? elv_pie_idct_rows8_4 : elv_pie_idct_rows8_8)(dst, tmp, dst_stride, k);
  else if (M <= 4)  (M == 2 ? elv_pie_idct_rows16_2 : elv_pie_idct_rows16_4)(dst, tmp, dst_stride, k);
  else              (M == 8 ? elv_pie_idct_rows16_8 : elv_pie_idct_rows16_16)(dst, tmp, dst_stride, k);
}

template <int N>
ELV_FAST static void idct_add_simd(int32_t* coef, int max_x, int max_y, uint8_t* dst, int dst_stride) {
  const int Mid = N > 8 ? 8 : 4, Full = N;
  int16_t tmp[N * N] ELV_ALIGN16;
  int16_t scratch[16 * 8] ELV_ALIGN16;
  const int columns = max_x + 1;
  if (max_y < 2)        idct_columns_simd<N, 2>(coef, tmp, columns, scratch);
  else if (max_y < 4)   idct_columns_simd<N, 4>(coef, tmp, columns, scratch);
  else if (max_y < Mid) idct_columns_simd<N, Mid>(coef, tmp, columns, scratch);
  else                  idct_columns_simd<N, Full>(coef, tmp, columns, scratch);

  if (max_x < 2)        idct_rows_simd<N, 2>(tmp, dst, dst_stride);
  else if (max_x < 4)   idct_rows_simd<N, 4>(tmp, dst, dst_stride);
  else if (max_x < Mid) idct_rows_simd<N, Mid>(tmp, dst, dst_stride);
  else                  idct_rows_simd<N, Full>(tmp, dst, dst_stride);
}
#endif  // ELV_PIE

// Very rare blocks that do not fit in SIMD's 16 bits. Does not skip zeros: same result, small code.
template <int N, int Shift>
ELV_FAST __attribute__((noinline)) static void idct_add_large(int32_t* coef, uint8_t* dst, int dst_stride) {
  int32_t tmp[N * N];
  idct_columns<N, N>(coef, tmp, N);
  idct_rows<N, N, Shift>(tmp, dst, dst_stride);
  for (int i = 0; i < N * N; i++) coef[i] = 0;
}

// Apply the inverse DCT, add the result to dst and zero the used coefficients.
// max_x, max_y: largest column and row of nonzero coefficients, magnitude: sum of their absolute values.
template <int N>
ELV_FAST static void idct_add(int32_t* coef, int max_x, int max_y, int magnitude, uint8_t* dst,
                              int dst_stride) {
  const int Shift = N == 4 ? 17 : N == 8 ? 18 : 19;
  const int Mid = N > 8 ? 8 : N;  // pruned intermediate size of the 16-point transform
  if (!(max_x | max_y)) {
    idct_add_dc<N, Shift>(coef, dst, dst_stride);
    return;
  }
#ifdef ELV_PIE
  // The largest multiplier is 2896/2048, so below this limit the intermediates fit in 16 bits.
  if (N > 4) {
    if (ELV_LIKELY(magnitude < 22000)) idct_add_simd<(N > 4 ? N : 8)>(coef, max_x, max_y, dst, dst_stride);
    else idct_add_large<N, Shift>(coef, dst, dst_stride);
    return;
  }
#endif

  // Zero the columns that the row pass will read but the column pass will not write.
  int32_t tmp[N * N];
  const int columns_read = N == 4 || max_x >= 8 ? N : max_x < 2 ? 2 : max_x < 4 ? 4 : 8;
  for (int x = max_x + 1; x < columns_read; x++)
    for (int y = 0; y < N; y++) tmp[y * N + x] = 0;

  const bool all_rows = N == 4 || (N == 8 && max_y >= 4) || (N == 16 && max_y >= 8);
  if (all_rows)       idct_columns<N, N>(coef, tmp, max_x + 1);
  else if (max_y < 2) idct_columns<N, 2>(coef, tmp, max_x + 1);
  else if (max_y < 4) idct_columns<N, 4>(coef, tmp, max_x + 1);
  else                idct_columns<N, Mid>(coef, tmp, max_x + 1);

  const bool all_columns = N == 4 || (N == 8 && max_x >= 4) || (N == 16 && max_x >= 8);
  if (all_columns)    idct_rows<N, N, Shift>(tmp, dst, dst_stride);
  else if (max_x < 2) idct_rows<N, 2, Shift>(tmp, dst, dst_stride);
  else if (max_x < 4) idct_rows<N, 4, Shift>(tmp, dst, dst_stride);
  else                idct_rows<N, Mid, Shift>(tmp, dst, dst_stride);

  for (int y = 0; y <= max_y; y++)
    for (int x = 0; x <= max_x; x++) coef[y * N + x] = 0;
}

}  // namespace elv
