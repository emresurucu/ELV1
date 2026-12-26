// Forward DCT, rate-distortion optimized quantization and reconstruction.
#pragma once
#include "bit_writers.h"

void init_tables();

// Source - prediction; returns its sum of squares. diff has a stride of N, or 8 for 4x4 blocks; 16-byte aligned.
int residual_energy(const u8* src, int src_stride, const u8* pred, int pred_stride, int log2n, int16_t* diff);

// Unit-norm DCT of diff, with COEF_BITS fraction bits. out: 16-byte aligned
enum { COEF_BITS = 3 };
void forward_dct(const int16_t* diff, int log2n, int16_t* out);

// Magnitude (in quantization steps) below which a coefficient is not worth coding on its own:
// v*v - (v-1)^2 <= lambda * at least 2 bits. A block whose total energy is below its square is therefore empty.
inline float zero_threshold(float step, float lambda) { return std::min(1.5f, 0.5f + lambda / (step * step)); }

// Bit costs of the coefficients of one block class, for quantize_rdo
struct CoefCosts {
  float last_closed[9], last_open[9];  // [exponent] of the last position: with and without the terminating zero
  float last_top_bit[9][2];
  float significant[5][7][2];  // [diagonal class][neighbor class][value]
  float level[3][7][3];        // [position class][neighbor class][1, 2, more], with the sign bit

  void build(const Contexts& c, int cls);

  float last_position_bits(int position, int max_exponent) const {
    const int e = position ? 32 - __builtin_clz(position) : 0;
    const float bits = e < max_exponent ? last_closed[e] : last_open[e];
    return e > 1 ? bits + last_top_bit[e][position >> (e - 2) & 1] : bits;
  }
  float level_bits(int position_class, int sum, int value) const {
    const float* bits = level[position_class][SUM_CLASS[sum]];
    if (value <= 2) return bits[value - 1];
    int e = RICE_START[sum], rest = value - 3, escape = 1;
    for (; rest >= (1 << e); e++) {
      escape++;
      rest -= 1 << e;
    }
    return bits[2] + escape + e;
  }
};

// Greedy RDOQ. In reverse scan the context depends only on already chosen coefficients, so one pass
// is enough. Two options compete at each position: continue the chosen tail, or drop the tail and make
// this the last coefficient of the block.
// energy: distortion of leaving the block empty. Returns: D + lambda * R (excluding the cbf bit).
// If last = -1 the block is zero, the return value is its energy and levels may be left unwritten.
float quantize_rdo(const int16_t* coefs, int log2n, float step, float lambda, float energy, const CoefCosts& costs,
                   int16_t* levels, int& last);

// Reconstruct the quantized block as the decoder will and add it to dst.
void reconstruct_block(const int16_t* levels, int last, int log2n, int qstep, u8* dst, int stride);
