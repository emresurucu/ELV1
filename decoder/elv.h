// ELV shared core.
//
// Holds the bitstream constants and, in the files included at the end, every function that the encoder and
// decoder must compute bit-exactly: motion compensation, inverse DCT, intra prediction, deblocking filter and
// motion vector prediction. Changing any arithmetic here changes the bitstream.
//
// Common abbreviations:
//   MB       : 16x16 macroblock
//   W, H     : luma plane width and height
//   stride   : step between two rows; the parameter says whether it is in bytes or words
//   mv       : motion vector, in 1/4 pixel units for luma
//   qp, tc   : quantization parameter, correction limit of the deblocking filter
#pragma once
#include <stdint.h>

// ---- Build settings -----------------------------------------------------------------------------

#ifndef ELV_FAST  // ESP32: can be defined as IRAM_ATTR
#define ELV_FAST
#endif
#ifndef ELV_TAB  // ESP32: can be defined as DRAM_ATTR (keeps tables out of flash)
#define ELV_TAB
#endif
#define ELV_AI static inline __attribute__((always_inline))
// Stages of the decoder and rarely executed paths. If the compiler merges them into their callers, the result
// is one huge function: its variables no longer fit in registers, its stack frame is out of reach of short
// loads (3 instructions per spilled variable on Xtensa), and it does not fit in the instruction cache.
#define ELV_STAGE ELV_FAST static __attribute__((noinline))
#ifndef ELV_SLOW
#define ELV_SLOW ELV_STAGE
#endif
#define ELV_LIKELY(x) __builtin_expect(!!(x), 1)
#define ELV_UNLIKELY(x) __builtin_expect(!!(x), 0)
#ifndef ELV_MAXW  // maximum frame width; sets the size of Work, lower it on the board to fit the video
#define ELV_MAXW 2048
#endif
#define ELV_ALIGN16 __attribute__((aligned(16)))

namespace elv {

#include "tables.inc"

// ---- Bitstream constants ------------------------------------------------------------------------

enum {
  MAXW = ELV_MAXW,  // largest width this build can decode (multiple of 16)
  MAX_SIDE = 2048,  // largest width and height the format allows
  NREF = 12,        // number of frame slots
  NMODE = 12,       // number of intra modes
  HDR = 10,         // frame header, bytes
  FILE_HDR = 32,    // file header, bytes
  GROUP_HDR = 20,   // group header, bytes
  MAX_GROUP_AUDIO = 100000,  // audio of one group, bytes; must fit in the player's buffer
  SLOT_PAD = 64,    // SIMD reads overrun the slot end by up to 47 bytes; this padding covers it
  SLOT_ALIGN = 64,
};

// Bytes to allocate for each frame slot (including SLOT_PAD).
static inline int slot_bytes(int W, int H) { return W * H * 3 / 2 + SLOT_PAD; }

enum FrameType {
  FRAME_I = 0,
  FRAME_P = 1,
  FRAME_B = 2,
  FRAME_B_NONREF = 3,  // B that no other frame references
};

enum IntraMode {
  MODE_DC,
  MODE_VERTICAL,
  MODE_HORIZONTAL,
  MODE_PLANAR,
  MODE_TRUE_MOTION,
  MODE_ANGULAR,  // 7 directions starting here
};

// ---- Probability model --------------------------------------------------------------------------

// A binary context: the probability of "bit = 0" in 16 bits.
struct BitModel {
  uint16_t p;
};

ELV_AI uint32_t prob_zero12(const BitModel& m) { return m.p >> 4; }
ELV_AI void adapt_to_zero(BitModel& m) { m.p += (65535 - m.p) >> 6; }
ELV_AI void adapt_to_one(BitModel& m) { m.p -= m.p >> 6; }

// The part of the range that belongs to "bit = 0"
ELV_AI uint32_t zero_bound(uint32_t range, const BitModel& m) { return (range >> 16) * m.p; }

// Block class of the coefficient contexts (first index of the [4] dimension).
enum BlockClass { CLASS_LUMA4, CLASS_LUMA8, CLASS_LUMA16, CLASS_CHROMA };

// All contexts of one frame type. Must contain only BitModel: reset() walks it as a flat array.
struct Contexts {
  // Macroblock header
  BitModel skip[3];          // [number of skipped left+top neighbors]
  BitModel merge;
  BitModel merge_index[3];
  BitModel intra[3];         // [number of intra left+top neighbors]
  BitModel partition[3];
  BitModel ref_list[2][2];   // [P:0, B:1][ref>0, bidirectional]

  // Motion vector difference, first index: 0 = x, 1 = y
  BitModel mvd_nonzero[2];
  BitModel mvd_exponent[2][14];
  BitModel mvd_top_bit[2][14];

  // Residual header
  BitModel tx_size[2][2];    // [intra][not 16x16, 4x4]
  BitModel cbf_luma[4];      // 16x16, 8x8, joint bit of four 4x4s, single 4x4
  BitModel cbf_chroma[2][3]; // [plane][number of blocks already coded]

  // Intra modes
  BitModel mode_predicted[2];
  BitModel mode_tree[16];
  BitModel chroma_mode_explicit;
  BitModel chroma_mode_tree[4];

  // Coefficients, first index: BlockClass
  BitModel last_exponent[4][9];
  BitModel last_top_bit[4][9];
  BitModel significant[4][5][7];   // [diagonal class][neighbor class]
  BitModel greater1[4][3][7];      // [position class][neighbor class]
  BitModel greater2[4][3][7];

  // 32x32 blocks
  BitModel block32[3];             // [number of 32x32 neighbors left+top]
  BitModel block32_coded, block32_merge;
  BitModel block32_merge_index[3];
  BitModel block32_residual[3];    // [number of left+top MBs without residual]
};

// Probabilities at the start of a group, in 1/256; trained on a few films. [I, P, B][context]
static ELV_TAB const uint8_t CONTEXT_START[3][sizeof(Contexts) / sizeof(BitModel)] = {
#include "init_contexts.inc"
};

// type: I, P or B
inline void reset(Contexts& contexts, int type) {
  BitModel* models = (BitModel*)&contexts;
  for (unsigned i = 0; i < sizeof(contexts) / sizeof(BitModel); i++) models[i].p = CONTEXT_START[type][i] << 8;
}

// ---- Coefficient context selection --------------------------------------------------------------

// A coefficient's context comes from the sum of the absolute values, clipped to 15, of 5 already
// coded neighbors (right, right+1, below, below right, below+1); the sum is in 0..75.
enum { MAX_CONTEXT_LEVEL = 15 };

// Neighbor sum -> 7 context classes
static const uint8_t SUM_CLASS[76] = {
  0, 1, 2, 3, 4, 5, 5, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
  6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
  6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
  6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
};

// Neighbor sum -> Exp-Golomb starting order for large levels
static const uint8_t RICE_START[76] = {
  0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2,
  2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3,
  3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3,
  3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3,
};

// Diagonal (x + y) -> 5 classes
static const uint8_t DIAGONAL_CLASS[32] = {
  0, 1, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4,
  4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4,
};

// Scan index -> 3 position classes (DC, first three AC, the rest)
ELV_AI int position_class(int scan_index) { return scan_index == 0 ? 0 : scan_index < 4 ? 1 : 2; }

// `a`: position of the coefficient in the zero-bordered absolute level map with stride (n+2)
ELV_AI int neighbor_sum(const uint8_t* a, int stride) {
  return a[1] + a[2] + a[stride] + a[stride + 1] + a[2 * stride];
}

// 4 adjacent pixels; may_alias so that byte arrays can be accessed as words.
typedef uint32_t __attribute__((may_alias)) PixelWord;

// ---- Motion information -------------------------------------------------------------------------

enum RefKind {
  REF_OUTSIDE = -2,  // outside the frame or not yet decoded
  REF_INTRA = -1,
  REF_LIST0 = 0,
  REF_LIST1 = 1,
  REF_BI = 2,        // average of two references
};

enum ResidualKind { RESIDUAL_NONE = 0, RESIDUAL_CODED = 1, RESIDUAL_TX16 = 2 };

// Motion information per 8x8 block. Word aligned: it is copied and compared often.
struct __attribute__((aligned(4))) MotionInfo {
  int16_t mv[2][2];  // [reference list][0 = x, 1 = y]
  int8_t ref;        // RefKind
  uint8_t residual;  // ResidualKind; used by the deblocking filter
};

// Four MBs (2x2, aligned) with one motion: 32x32 blocks. They exist only where all four are inside the frame.
enum Block32 {
  BLOCK32_NONE = 0,   // separate MBs
  BLOCK32_SKIP = 1,   // no residual
  BLOCK32_CODED = 2,  // each MB has a bit that tells whether it has a residual
};

// Lists used by a vector: for (l = first_list(m); l <= last_list(m); l++)
ELV_AI int first_list(const MotionInfo& m) { return m.ref == REF_LIST1; }
ELV_AI int last_list(const MotionInfo& m) { return m.ref > REF_LIST0; }

ELV_AI bool same_motion(const MotionInfo& a, const MotionInfo& b) {
  if (a.ref != b.ref) return false;
  if (a.ref != REF_LIST1 && *(const PixelWord*)a.mv[0] != *(const PixelWord*)b.mv[0]) return false;
  if (a.ref >= REF_LIST1 && *(const PixelWord*)a.mv[1] != *(const PixelWord*)b.mv[1]) return false;
  return true;
}

// Motion partitions: 0 = 16x16, 1 = two 16x8, 2 = two 8x16, 3 = four 8x8.
// Positions and sizes are in 8x8 block units; [partitioning][part].
static const uint8_t PART_COUNT[4] = {1, 2, 2, 4};
static const uint8_t PART_W[4] = {2, 2, 1, 1};
static const uint8_t PART_H[4] = {2, 1, 2, 1};
static const uint8_t PART_X[4][4] = {{0, 0, 0, 0}, {0, 0, 0, 0}, {0, 1, 0, 0}, {0, 1, 0, 1}};
static const uint8_t PART_Y[4][4] = {{0, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 0, 0}, {0, 0, 1, 1}};

// ---- Pixel helpers ------------------------------------------------------------------------------

ELV_AI int clip_u8(int v) {
  if ((unsigned)v > 255) v = v < 0 ? 0 : 255;
  return v;
}
ELV_AI int abs_int(int v) { return v < 0 ? -v : v; }
ELV_AI int clamp_symmetric(int v, int limit) { return v < -limit ? -limit : v > limit ? limit : v; }

ELV_AI uint32_t splat4(uint32_t byte) { return byte * 0x01010101u; }

ELV_AI uint32_t load4(const uint8_t* p) {
  return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

// Shift the 64 bits {high:low} right and return the low 32 bits (shift: 0..31).
ELV_AI uint32_t funnel_shift(uint32_t low, uint32_t high, int shift) {
#ifdef __XTENSA__
  uint32_t r;
  __asm__("ssr %3\n\tsrc %0,%2,%1" : "=r"(r) : "r"(low), "r"(high), "r"(shift));
  return r;
#else
  return shift ? (low >> shift) | (high << (32 - shift)) : low;
#endif
}

ELV_AI uint32_t funnel_shift16(uint32_t low, uint32_t high) {
#ifdef __XTENSA__
  uint32_t r;
  __asm__("ssai 16\n\tsrc %0,%2,%1" : "=r"(r) : "r"(low), "r"(high));
  return r;
#else
  return (low >> 16) | (high << 16);
#endif
}

}  // namespace elv

#include "elv_motion.h"
#include "elv_idct.h"
#include "elv_intra.h"
#include "elv_deblock.h"
#include "elv_mvpred.h"
