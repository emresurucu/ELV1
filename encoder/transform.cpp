#include "transform.h"

#include "syntax.h"

float BIT_COST[4097];
static float DCT_BASIS[3][16][16];  // [log2n - 2][frequency][sample]

void init_tables() {
  for (int i = 1; i <= 4096; i++) BIT_COST[i] = -log2f(i / 4096.f);
  BIT_COST[0] = 14;
  for (int size = 0; size < 3; size++) {
    const int N = 4 << size;
    for (int k = 0; k < N; k++)
      for (int n = 0; n < N; n++)
        DCT_BASIS[size][k][n] = sqrtf((k ? 2.f : 1.f) / N) * cosf((2 * n + 1) * k * M_PI / (2 * N));
  }
}

// 1-D DCT on the columns, result written transposed; applying it twice gives the 2-D DCT.
// Basis is symmetric at even frequencies, antisymmetric at odd ones: halves the multiplications.
template <int N>
static void dct_columns(const float* in, float* out, const float (*basis)[16]) {
  alignas(32) float folded[2][N / 2][N], row[N];
  for (int n = 0; n < N / 2; n++)
    for (int x = 0; x < N; x++) {
      const float a = in[n * N + x], b = in[(N - 1 - n) * N + x];
      folded[0][n][x] = a + b;
      folded[1][n][x] = a - b;
    }
  for (int k = 0; k < N; k++) {
    const float(*half)[N] = folded[k & 1];
    for (int x = 0; x < N; x++) {
      float sum = 0;
      for (int n = 0; n < N / 2; n++) sum += half[n][x] * basis[k][n];
      row[x] = sum;
    }
    for (int x = 0; x < N; x++) out[x * N + k] = row[x];
  }
}

template <int N>
static void forward_dct_n(const float* in, float* out, const float (*basis)[16]) {
  alignas(32) float tmp[N * N];
  dct_columns<N>(in, tmp, basis);
  dct_columns<N>(tmp, out, basis);
}

void forward_dct(const u8* src, int src_stride, const u8* pred, int pred_stride, int log2n,
                        float* out) {
  const int N = 1 << log2n;
  alignas(32) float diff[256];
  for (int y = 0; y < N; y++)
    for (int x = 0; x < N; x++)
      diff[y * N + x] = int(src[y * src_stride + x]) - pred[y * pred_stride + x];
  if (log2n == 2)      forward_dct_n<4>(diff, out, DCT_BASIS[0]);
  else if (log2n == 3) forward_dct_n<8>(diff, out, DCT_BASIS[1]);
  else                 forward_dct_n<16>(diff, out, DCT_BASIS[2]);
}

// Bit costs used inside rate-distortion optimized quantization (RDOQ)
struct CoefCosts {
  Contexts& c;
  int cls;
  float last_prefix[10];  // [exponent] -> cost of the exponent part of the last position

  CoefCosts(Contexts& contexts, int cls, int log2n) : c(contexts), cls(cls) {
    const int max_exponent = 2 * log2n;
    float ones = 0;
    for (int e = 0; e <= max_exponent; e++) {
      last_prefix[e] = ones + (e < max_exponent ? bit_cost(c.last_exponent[cls][e], 0) : 0);
      if (e < max_exponent) ones += bit_cost(c.last_exponent[cls][e], 1);
    }
  }
  float last_position(int position) const {
    const int e = last_exponent(position);
    float bits = last_prefix[e];
    if (e > 1) bits += bit_cost(c.last_top_bit[cls][e], position >> (e - 2) & 1) + (e - 2);
    return bits;
  }
  // Including the sign bit
  float level(int scan_index, int sum, int level) const {
    const int pos_class = position_class(scan_index), sum_class = SUM_CLASS[sum];
    float bits = 1 + bit_cost(c.greater1[cls][pos_class][sum_class], level > 1);
    if (level > 1) {
      bits += bit_cost(c.greater2[cls][pos_class][sum_class], level > 2);
      if (level > 2) {
        int e = RICE_START[sum], rest = level - 3;
        while (rest >= (1 << e)) {
          bits += 1;
          rest -= 1 << e;
          e++;
        }
        bits += 1 + e;
      }
    }
    return bits;
  }
};

float quantize_rdo(const float* coefs, int log2n, int cls, float step, float lambda,
                          Contexts& c, int16_t* levels, int& last, float& energy) {
  const u8* scan = scan_table(log2n);
  const int n = 1 << log2n, count = n * n, stride = n + 2;
  const float inverse_step = 1 / step, step2 = step * step;

  float raster[256];     // magnitudes, in units of the quantization step
  float largest = 0;
  energy = 0;
  for (int i = 0; i < count; i++) {
    const float v = fabsf(coefs[i]) * inverse_step;
    raster[i] = v;
    energy += v * v;
    largest = std::max(largest, v);
  }
  energy *= step2;
  last = -1;
  // A coefficient not worth coding on its own cannot start the tail: v*v - (v-1)^2 <= lambda * at least 2 bits
  const float start_threshold = std::min(1.5f, 0.5f + lambda / step2);
  if (largest <= start_threshold) return energy;

  int highest = count - 1;
  while (raster[scan[highest]] <= start_threshold) highest--;
  float magnitude[256];  // in scan order
  for (int i = 0; i <= highest; i++) magnitude[i] = raster[scan[i]];
  memset(levels, 0, count * sizeof *levels);

  // All costs below are in units divided by step2.
  const float scaled_lambda = lambda / step2;
  const CoefCosts costs(c, cls, log2n);
  u8 level_map[18 * 18];
  memset(level_map, 0, sizeof level_map);
  float energy_above = 0;  // distortion of zeroing all coefficients after i
  for (int i = highest + 1; i < count; i++) energy_above += raster[scan[i]] * raster[scan[i]];
  float tail_cost = INFINITE_COST;  // cost of the chosen tail (i+1..last)

  for (int i = highest; i >= 0; i--) {
    const int x = scan[i] & (n - 1), y = scan[i] >> log2n;
    u8* a = level_map + y * stride + x;
    const float v = magnitude[i];
    if (last < 0 && v <= start_threshold) {
      energy_above += v * v;
      continue;
    }
    const int rounded = int(v + 0.5f);
    const int sum = neighbor_sum(a, stride);

    // Option 1: continue the tail; level 0, rounded or rounded-1
    int keep_level = 0;
    float keep_cost = INFINITE_COST;
    if (last >= 0) {
      BitModel& significant = c.significant[cls][DIAGONAL_CLASS[x + y]][SUM_CLASS[sum]];
      keep_cost = tail_cost + v * v + scaled_lambda * bit_cost(significant, 0);
      const float significant_bits = bit_cost(significant, 1);
      for (int l = rounded; l >= 1 && l >= rounded - 1; l--) {
        float d = v - l;
        float cost = tail_cost + d * d + scaled_lambda * (significant_bits + costs.level(i, sum, l));
        if (cost < keep_cost) {
          keep_cost = cost;
          keep_level = l;
        }
      }
    }

    // Option 2: the last coefficient is here
    float restart_cost = INFINITE_COST;
    int restart_level = 0;
    for (int l = rounded; l >= 1 && l >= rounded - 1; l--) {
      float d = v - l;
      float cost = energy_above + d * d + scaled_lambda * (costs.last_position(i) + costs.level(i, 0, l));
      if (cost < restart_cost) {
        restart_cost = cost;
        restart_level = l;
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
