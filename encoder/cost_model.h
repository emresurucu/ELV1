// Decoder cycle model: the encoder uses it to predict how many cycles a choice will cost on the board.
//
// The BOARD coefficients are a linear fit to 858 frames (800x448 and 800x320, q 20 to 28) measured on an ESP32-S3
// (240 MHz, SIMD, PSRAM at 80 MHz, everything on one core, decoder running from internal RAM, no screen or audio);
// error is within +-10% for 99% of frames. The ratios between the transform and motion kernels come from instruction
// counts in an Xtensa emulator.
// SCALAR (-scalar) is for the plain C++ decoder; not calibrated on the board.

#pragma once
#include "common.h"

static const double CPI = 1.3;  // cycles per instruction, in kernel costs

struct CostModel {
  double bit;                    // each bit of the bitstream
  double mb, mb_ref, mb_deblock; // per MB: constant, extra in non-I frames, extra if the filter is on
  double intra_mb;               // extra for intra MBs
  double motion, transform;      // multipliers for the kernel costs below
  double tile, patch;            // each 64-byte tile read from PSRAM; each prediction window planned
};
static const CostModel BOARD = {54.8, 1019, 4, 827, 3024, 0.361, 0.917, 36, 355};
static const CostModel SCALAR = {59.8, 4600, 1600, 1400, 4490, 1, 1, 0, 0};

extern bool SIMD;
extern CostModel cost_model;  // the model in use: BOARD unless -scalar

// Inverse DCT cost of one transform block. It depends on how far nonzero coefficients are from the corner.
static inline double cycles_transform(const int16_t* levels, int last, int log2n) {
  // [4x4, 8x8, 16x16]
  static const double dc_only[3] = {153, 733, 2057};
  static const double low_freq[3] = {373, 1380, 5730};
  static const double full[3] = {560, 2830, 9200};

  const uint8_t* scan = log2n == 2 ? SCAN4 : log2n == 3 ? SCAN8 : SCAN16;
  int max_x = 0, max_y = 0;
  const int n = 1 << log2n;
  for (int i = 0; i <= last; i++) {
    if (!levels[i]) continue;
    int x = scan[i] & (n - 1), y = scan[i] >> log2n;
    if (x > max_x) max_x = x;
    if (y > max_y) max_y = y;
  }
  const int extent = max_x > max_y ? max_x : max_y;

  if (SIMD && log2n > 2) {
    if (extent == 0) return cost_model.transform * (CPI * 250 + (log2n == 4 ? 190 : 120));
    // Kernel cycles in the simulator, [nonzero rows: 2, 4, 8, 16][nonzero columns]
    static const double simd8[3][3] = {{276, 292, 324}, {306, 322, 354}, {366, 382, 414}};
    static const double simd16[4][4] = {
      {841, 905, 1129, 1537}, {903, 967, 1191, 1661}, {1076, 1140, 1364, 2007}, {1212, 1276, 1500, 2279}};
    const int row = max_y < 2 ? 0 : max_y < 4 ? 1 : max_y < 8 ? 2 : 3;
    const int column = max_x < 2 ? 0 : max_x < 4 ? 1 : max_x < 8 ? 2 : 3;
    return cost_model.transform * (CPI * 250 + (log2n == 4 ? simd16[row][column] : simd8[row][column]));
  }
  const int size = log2n - 2;
  double instructions = extent == 0  ? dc_only[size]
                        : extent < 2 ? low_freq[size]
                        : extent < 4 ? low_freq[size] * 1.25
                                     : full[size];
  return cost_model.transform * CPI * (instructions + 250);
}

// Motion compensation cost of a single-reference w x h luma block (with its chroma)
static inline double cycles_motion(int mvx, int mvy, int w, int h) {
  const int luma_x = (mvx & 3) != 0, luma_y = (mvy & 3) != 0;
  const int chroma_x = (mvx & 7) != 0, chroma_y = (mvy & 7) != 0;
  const bool is_8x8 = w == 8 && h == 8;
  const double area = w * h / 256.;  // relative to 16x16

  if (SIMD) {
    const double rows = h / 16.;
    double luma = luma_x && luma_y ? 160 + 1380 * rows
                  : luma_x         ? 120 + 950 * rows
                  : luma_y         ? 80 + 560 * rows
                                   : 35 + 90 * rows;
    double chroma = chroma_x && chroma_y   ? 90 + 500 * rows
                    : chroma_x || chroma_y ? 70 + 300 * rows
                                           : 35 + 45 * rows;
    // 4x4 chroma of 8x8 blocks does not go through SIMD
    return CPI * 330 + luma +
           (is_8x8 ? 2 * CPI * 450 * area * (chroma_x || chroma_y ? 2 : 1) : 2 * chroma);
  }
  double luma = luma_x && luma_y ? 10200 : luma_x || luma_y ? 4700 : 500;
  double chroma = chroma_x && chroma_y ? 1250 : chroma_x || chroma_y ? 720 : 260;
  return CPI * (250 + (luma + 2 * chroma) * area * (is_8x8 ? 1.25 : 1));
}

// Inter prediction cost of one MB; m = motion of the four 8x8s
static inline double cycles_prediction(const MotionInfo* m) {
  double sum = 0;
  const bool whole = same_motion(m[0], m[1]) && same_motion(m[0], m[2]) && same_motion(m[0], m[3]);
  const int size = whole ? 16 : 8;
  for (int i = 0; i < (whole ? 1 : 4); i++) {
    for (int l = 0; l < 2; l++)
      if (m[i].ref == REF_BI || m[i].ref == l)
        sum += cycles_motion(m[i].mv[l][0], m[i].mv[l][1], size, size);
    if (m[i].ref == REF_BI)  // average of two predictions
      sum += SIMD ? CPI * 150 + (whole ? 450 : 230) : CPI * (whole ? 700 : 180);
  }
  return sum * cost_model.motion;
}

// Cost of one MB excluding the bitstream and per-frame constant
template <class MbChoice>
static inline double cycles_macroblock(const MbChoice& mb) {
  double sum = mb.intra ? cost_model.intra_mb : cycles_prediction(mb.motion);
  if (mb.skip) return sum;

  const int log2n = 4 - mb.tx;
  for (int k = 0; k < (1 << (2 * mb.tx)); k++)
    if (mb.last[k] >= 0) sum += cycles_transform(mb.levels + (k << (2 * log2n)), mb.last[k], log2n);
  for (int p = 0; p < 2; p++)
    if (mb.last[16 + p] >= 0) sum += cycles_transform(mb.levels + 256 + p * 64, mb.last[16 + p], 3);
  return sum;
}

// Frame cost independent of MB contents
static inline double cycles_frame(size_t bytes, int type, int deblock, int mb_count) {
  return bytes * 8 * cost_model.bit +
         mb_count * (cost_model.mb + (type == FRAME_I ? 0 : cost_model.mb_ref) + (deblock ? cost_model.mb_deblock : 0));
}
