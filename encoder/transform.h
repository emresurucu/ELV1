// Forward DCT, rate-distortion optimized quantization and reconstruction.
#pragma once
#include "bit_writers.h"

void init_tables();

// Unit-norm DCT of the (source - prediction) difference
void forward_dct(const u8* src, int src_stride, const u8* pred, int pred_stride, int log2n, float* out);

// Greedy RDOQ. In reverse scan the context depends only on already chosen coefficients, so one pass
// is enough. Two options compete at each position: continue the chosen tail, or drop the tail and make
// this the last coefficient of the block.
// Returns: D + lambda * R (excluding the cbf bit); energy = distortion of leaving the block empty.
// If last = -1 the block is zero, the return value is its energy and levels may be left unwritten.
float quantize_rdo(const float* coefs, int log2n, int cls, float step, float lambda, Contexts& c, int16_t* levels,
                   int& last, float& energy);

// Reconstruct the quantized block as the decoder will and add it to dst.
void reconstruct_block(const int16_t* levels, int last, int log2n, int qstep, u8* dst, int stride);
