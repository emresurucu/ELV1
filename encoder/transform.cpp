#include "transform.h"

#include "metrics.h"
#include "syntax.h"

float BIT_COST[4097];
// Forward DCT in 16-bit integers. Each pass is a partial butterfly: folding the input around its middle
// halves the work, and the even half is folded again. `Vec` holds 8 columns.
#ifdef __ARM_NEON
typedef int16x8_t Vec;
typedef int32x4_t Wide;
static Vec add(Vec a, Vec b) { return vaddq_s16(a, b); }
static Vec sub(Vec a, Vec b) { return vsubq_s16(a, b); }
static Wide add32(Wide a, Wide b) { return vaddq_s32(a, b); }
static Vec zip_low(Vec a, Vec b) { return vzip1q_s16(a, b); }
static Vec zip_high(Vec a, Vec b) { return vzip2q_s16(a, b); }
static Vec pair(int16_t a, int16_t b) { return vreinterpretq_s16_s32(vdupq_n_s32(uint16_t(a) | uint32_t(uint16_t(b)) << 16)); }
static Wide madd(Vec a, Vec b) { return vpaddq_s32(vmull_s16(vget_low_s16(a), vget_low_s16(b)), vmull_high_s16(a, b)); }
template <int Shift>
static Vec narrow(Wide low, Wide high) { return vcombine_s16(vqrshrn_n_s32(low, Shift), vqrshrn_n_s32(high, Shift)); }
static Vec load(const int16_t* p) { return vld1q_s16(p); }
static void store(int16_t* p, Vec v) { vst1q_s16(p, v); }
static Vec difference(const u8* a, const u8* b) { return vreinterpretq_s16_u16(vsubl_u8(vld1_u8(a), vld1_u8(b))); }
static int sum_squares(Vec v) { return vaddvq_s32(madd(v, v)); }
#else
typedef __m128i Vec;
typedef __m128i Wide;
static Vec add(Vec a, Vec b) { return _mm_add_epi16(a, b); }
static Vec sub(Vec a, Vec b) { return _mm_sub_epi16(a, b); }
static Wide add32(Wide a, Wide b) { return _mm_add_epi32(a, b); }
static Vec zip_low(Vec a, Vec b) { return _mm_unpacklo_epi16(a, b); }
static Vec zip_high(Vec a, Vec b) { return _mm_unpackhi_epi16(a, b); }
static Vec pair(int16_t a, int16_t b) { return _mm_set1_epi32(uint16_t(a) | uint32_t(uint16_t(b)) << 16); }
static Wide madd(Vec a, Vec b) { return _mm_madd_epi16(a, b); }
template <int Shift>
static Vec narrow(Wide low, Wide high) {
  const Wide half = _mm_set1_epi32(1 << (Shift - 1));
  return _mm_packs_epi32(_mm_srai_epi32(_mm_add_epi32(low, half), Shift), _mm_srai_epi32(_mm_add_epi32(high, half), Shift));
}
static Vec load(const int16_t* p) { return _mm_load_si128((const __m128i*)p); }
static void store(int16_t* p, Vec v) { _mm_store_si128((__m128i*)p, v); }
static Vec difference(const u8* a, const u8* b) {
  const Vec zero = _mm_setzero_si128();
  return _mm_sub_epi16(_mm_unpacklo_epi8(load8(a), zero), _mm_unpacklo_epi8(load8(b), zero));
}
static int sum_squares(Vec v) {
  Wide s = _mm_madd_epi16(v, v);
  s = _mm_add_epi32(s, _mm_shuffle_epi32(s, 0x4e));
  return _mm_cvtsi128_si32(_mm_add_epi32(s, _mm_shuffle_epi32(s, 0xb1)));
}
#endif

// Unit-norm DCT matrices with BASIS_BITS fraction bits
enum { BASIS_BITS = 14 };
static int16_t DCT_BASIS[3][16][16];  // [log2n - 2][frequency][sample]

void init_tables() {
  for (int i = 1; i <= 4096; i++) BIT_COST[i] = -log2f(i / 4096.f);
  BIT_COST[0] = 14;
  for (int size = 0; size < 3; size++) {
    const int N = 4 << size;
    for (int k = 0; k < N; k++)
      for (int n = 0; n < N; n++)
        DCT_BASIS[size][k][n] = lrint((1 << BASIS_BITS) * sqrt((k ? 2. : 1.) / N) * cos((2 * n + 1) * k * M_PI / (2 * N)));
  }
}

// Outputs Step * k + First of the N-point DCT of 8 columns, from `Terms` folded inputs.
template <int Terms, int First, int Step, int N, int Shift>
static void dct_outputs(const Vec* in, Vec* out, const int16_t (*basis)[16]) {
  for (int k = First; k < N; k += Step) {
    Wide low = madd(zip_low(in[0], in[1]), pair(basis[k][0], basis[k][1]));
    Wide high = madd(zip_high(in[0], in[1]), pair(basis[k][0], basis[k][1]));
    for (int i = 2; i < Terms; i += 2) {
      const Vec factors = pair(basis[k][i], basis[k][i + 1]);
      low = add32(low, madd(zip_low(in[i], in[i + 1]), factors));
      high = add32(high, madd(zip_high(in[i], in[i + 1]), factors));
    }
    out[k] = narrow<Shift>(low, high);
  }
}

template <int N, int Shift>
static void dct_columns(const Vec* in, Vec* out, const int16_t (*basis)[16]) {
  Vec even[N / 2], odd[N / 2];
  for (int i = 0; i < N / 2; i++) {
    even[i] = add(in[i], in[N - 1 - i]);
    odd[i] = sub(in[i], in[N - 1 - i]);
  }
  dct_outputs<N / 2, 1, 2, N, Shift>(odd, out, basis);
  if (N == 4) {
    dct_outputs<N / 2, 0, 2, N, Shift>(even, out, basis);
    return;
  }
  Vec even2[N / 4 + 1], odd2[N / 4 + 1];
  for (int i = 0; i < N / 4; i++) {
    even2[i] = add(even[i], even[N / 2 - 1 - i]);
    odd2[i] = sub(even[i], even[N / 2 - 1 - i]);
  }
  dct_outputs<N / 4, 2, 4, N, Shift>(odd2, out, basis);
  dct_outputs<N / 4, 0, 4, N, Shift>(even2, out, basis);
}

int residual_energy(const u8* src, int src_stride, const u8* pred, int pred_stride, int log2n, int16_t* diff) {
  const int N = 1 << log2n;
  int energy = 0;
  if (log2n == 2) {
    for (int y = 0; y < 4; y++)
      for (int x = 0; x < 4; x++) {
        const int d = src[y * src_stride + x] - pred[y * pred_stride + x];
        diff[y * 8 + x] = d;
        diff[y * 8 + x + 4] = 0;
        energy += d * d;
      }
    return energy;
  }
  for (int y = 0; y < N; y++)
    for (int x = 0; x < N; x += 8) {
      const Vec d = difference(src + y * src_stride + x, pred + y * pred_stride + x);
      store(diff + y * N + x, d);
      energy += sum_squares(d);
    }
  return energy;
}

// The first pass keeps 3 fraction bits: a flat residual of 255 grows to 255 * 4 * 8 in a 16-point pass, and the
// second pass adds four of those before multiplying (32640, just inside 16 bits).
void forward_dct(const int16_t* diff, int log2n, int16_t* out) {
  const int first = BASIS_BITS - 3, second = BASIS_BITS + 3 - COEF_BITS;
  if (log2n == 2) {
    Vec a[4], b[8];
    for (int i = 0; i < 4; i++) a[i] = load(diff + i * 8);
    dct_columns<4, first>(a, b, DCT_BASIS[0]);
    for (int i = 4; i < 8; i++) b[i] = b[0];  // unused columns
    transpose8x8(b);
    dct_columns<4, second>(b, a, DCT_BASIS[0]);
    alignas(16) int16_t row[4][8];
    for (int i = 0; i < 4; i++) store(row[i], a[i]);
    for (int y = 0; y < 4; y++)
      for (int x = 0; x < 4; x++) out[y * 4 + x] = row[x][y];
  } else if (log2n == 3) {
    Vec a[8], b[8];
    for (int i = 0; i < 8; i++) a[i] = load(diff + i * 8);
    dct_columns<8, first>(a, b, DCT_BASIS[1]);
    transpose8x8(b);
    dct_columns<8, second>(b, a, DCT_BASIS[1]);
    transpose8x8(a);
    for (int i = 0; i < 8; i++) store(out + i * 8, a[i]);
  } else {
    Vec a[16], half[2][16], b[2][16];  // [left or right 8 columns][row]
    for (int s = 0; s < 2; s++) {
      for (int i = 0; i < 16; i++) a[i] = load(diff + i * 16 + s * 8);
      dct_columns<16, first>(a, half[s], DCT_BASIS[2]);
      transpose8x8(half[s]);
      transpose8x8(half[s] + 8);
    }
    for (int s = 0; s < 2; s++) {  // rows 0-7 and 8-15 of the first pass, as columns
      for (int i = 0; i < 8; i++) {
        a[i] = half[0][s * 8 + i];
        a[i + 8] = half[1][s * 8 + i];
      }
      dct_columns<16, second>(a, b[s], DCT_BASIS[2]);
      transpose8x8(b[s]);
      transpose8x8(b[s] + 8);
      for (int i = 0; i < 8; i++) {
        store(out + (s * 8 + i) * 16, b[s][i]);
        store(out + (s * 8 + i) * 16 + 8, b[s][i + 8]);
      }
    }
  }
}

void CoefCosts::build(const Contexts& c, int cls) {
  float ones = 0;
  for (int e = 0; e < 9; e++) {
    // The longest exponent of a transform size has no terminating zero.
    last_open[e] = ones + (e > 1 ? e - 2 : 0);
    last_closed[e] = last_open[e] + bit_cost(c.last_exponent[cls][e], 0);
    ones += bit_cost(c.last_exponent[cls][e], 1);
    for (int b = 0; b < 2; b++) last_top_bit[e][b] = e > 1 ? bit_cost(c.last_top_bit[cls][e], b) : 0;
  }
  for (int s = 0; s < 7; s++) {
    for (int b = 0; b < 2; b++)
      for (int d = 0; d < 5; d++) significant[d][s][b] = bit_cost(c.significant[cls][d][s], b);
    for (int p = 0; p < 3; p++) {
      const float above1 = 1 + bit_cost(c.greater1[cls][p][s], 1);
      level[p][s][0] = 1 + bit_cost(c.greater1[cls][p][s], 0);
      level[p][s][1] = above1 + bit_cost(c.greater2[cls][p][s], 0);
      level[p][s][2] = above1 + bit_cost(c.greater2[cls][p][s], 1);
    }
  }
}

// Scan index of the last coefficient whose magnitude exceeds the threshold, -1 if there is none
static int last_above(const int16_t* coefs, int log2n, int threshold) {
  static u8 scan_index[3][256];
  [[maybe_unused]] static const bool ready = [] {
    for (int size = 0; size < 3; size++)
      for (int i = 0; i < 16 << (2 * size); i++) scan_index[size][scan_table(size + 2)[i]] = i;
    return true;
  }();
  int last = -1;
  for (int at = 0; at < 1 << (2 * log2n); at += 8) {
#ifdef __ARM_NEON
    const uint16x8_t above = vcgtq_s16(vabsq_s16(vld1q_s16(coefs + at)), vdupq_n_s16(threshold));
    uint32_t mask = 0;
    if (vmaxvq_u16(above))
      for (int i = 0; i < 8; i++) mask |= uint32_t(abs(coefs[at + i]) > threshold) << i;
#else
    const __m128i v = _mm_load_si128((const __m128i*)(coefs + at)), limit = _mm_set1_epi16(threshold);
    const __m128i above = _mm_or_si128(_mm_cmpgt_epi16(v, limit), _mm_cmplt_epi16(v, _mm_sub_epi16(_mm_setzero_si128(), limit)));
    uint32_t mask = _mm_movemask_epi8(_mm_packs_epi16(above, above)) & 255;
#endif
    for (; mask; mask &= mask - 1) last = std::max<int>(last, scan_index[log2n - 2][at + __builtin_ctz(mask)]);
  }
  return last;
}

float quantize_rdo(const int16_t* coefs, int log2n, float step, float lambda, float energy,
                   const CoefCosts& costs, int16_t* levels, int& last) {
  const u8* scan = scan_table(log2n);
  const int n = 1 << log2n, count = n * n, stride = n + 2;
  const float step2 = step * step, unit = 1 / (step * (1 << COEF_BITS));
  const float start_threshold = zero_threshold(step, lambda);

  last = -1;
  const int highest = last_above(coefs, log2n, int(start_threshold / unit));
  if (highest < 0) return energy;

  float magnitude[256];  // in scan order, in units of the quantization step
  for (int i = 0; i <= highest; i++) magnitude[i] = abs(coefs[scan[i]]) * unit;
  memset(levels, 0, count * sizeof *levels);

  // All costs below are in units divided by step2.
  const float scaled_lambda = lambda / step2;
  u8 level_map[18 * 18];
  memset(level_map, 0, sizeof level_map);
  float energy_above = energy / step2;  // distortion of zeroing all coefficients after i
  for (int i = 0; i <= highest; i++) energy_above -= magnitude[i] * magnitude[i];
  energy_above = std::max(0.f, energy_above);
  float tail_cost = INFINITE_COST;  // cost of the chosen tail (i+1..last)

  for (int i = highest; i >= 0; i--) {
    const float v = magnitude[i];
    if (last < 0 && v <= start_threshold) {
      energy_above += v * v;
      continue;
    }
    const int x = scan[i] & (n - 1), y = scan[i] >> log2n;
    u8* a = level_map + y * stride + x;
    const int rounded = int(v + 0.5f), position = position_class(i);

    // Option 1: continue the tail; level 0, rounded or rounded-1
    int keep_level = 0;
    float keep_cost = INFINITE_COST;
    if (last >= 0) {
      const int sum = neighbor_sum(a, stride), sum_class = SUM_CLASS[sum];
      const float* significant = costs.significant[DIAGONAL_CLASS[x + y]][sum_class];
      keep_cost = tail_cost + v * v + scaled_lambda * significant[0];
      for (int l = rounded; l >= 1 && l >= rounded - 1; l--) {
        const float d = v - l;
        const float cost = tail_cost + d * d + scaled_lambda * (significant[1] + costs.level_bits(position, sum, l));
        if (cost < keep_cost) {
          keep_cost = cost;
          keep_level = l;
        }
      }
    }

    // Option 2: the last coefficient is here
    float restart_cost = INFINITE_COST;
    int restart_level = 0;
    if (rounded && energy_above < keep_cost) {
      const float last_bits = costs.last_position_bits(i, 2 * log2n);
      for (int l = rounded; l >= 1 && l >= rounded - 1; l--) {
        const float d = v - l;
        const float cost = energy_above + d * d + scaled_lambda * (last_bits + costs.level_bits(position, 0, l));
        if (cost < restart_cost) {
          restart_cost = cost;
          restart_level = l;
        }
      }
    }

    if (restart_cost < keep_cost) {
      if (last >= 0) {
        for (int k = i + 1; k <= last; k++) levels[k] = 0;
        memset(level_map, 0, sizeof level_map);
      }
      last = i;
      tail_cost = restart_cost;
      levels[i] = restart_level;
      *a = std::min<int>(restart_level, MAX_CONTEXT_LEVEL);
    } else if (last >= 0) {
      tail_cost = keep_cost;
      levels[i] = keep_level;
      *a = std::min<int>(keep_level, MAX_CONTEXT_LEVEL);
    }
    energy_above += v * v;
  }

  if (last < 0 || tail_cost * step2 >= energy) {
    last = -1;
    return energy;
  }
  for (int i = 0; i <= last; i++)
    if (coefs[scan[i]] < 0) levels[i] = -levels[i];
  return tail_cost * step2;
}

void reconstruct_block(const int16_t* levels, int last, int log2n, int qstep, u8* dst,
                              int stride) {
  if (last < 0) return;
  int32_t coefs[256] = {0};
  const u8* scan = scan_table(log2n);
  int max_x = 0, max_y = 0;
  const int n = 1 << log2n;
  for (int i = 0; i <= last; i++) {
    if (!levels[i]) continue;
    const int position = scan[i];
    coefs[position] = levels[i] * qstep;
    max_x = std::max(max_x, position & (n - 1));
    max_y = std::max(max_y, position >> log2n);
  }
  if (log2n == 2)      idct_add<4>(coefs, max_x, max_y, 0, dst, stride);
  else if (log2n == 3) idct_add<8>(coefs, max_x, max_y, 0, dst, stride);
  else                 idct_add<16>(coefs, max_x, max_y, 0, dst, stride);
}
