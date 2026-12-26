// ELV shared core.
//
// Holds the bitstream constants and every function that the encoder and decoder must compute
// bit-exactly: motion compensation, inverse DCT, intra prediction, deblocking filter and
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

// A binary context. Uses the average of two counters, one adapting fast (1/16) and one slowly
// (1/128); both hold the probability of "bit = 0" in 16 bits.
struct BitModel {
  uint16_t fast, slow;
};

ELV_AI uint32_t prob_zero12(const BitModel& m) { return (uint32_t(m.fast) + m.slow) >> 5; }

ELV_AI void adapt_to_zero(BitModel& m) {
  m.fast += (65535 - m.fast) >> 4;
  m.slow += (65535 - m.slow) >> 7;
}

ELV_AI void adapt_to_one(BitModel& m) {
  m.fast -= m.fast >> 4;
  m.slow -= m.slow >> 7;
}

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
};

inline void reset(Contexts& contexts) {
  BitModel* models = (BitModel*)&contexts;
  for (unsigned i = 0; i < sizeof(contexts) / sizeof(BitModel); i++)
    models[i].fast = models[i].slow = 32768;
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

// ---- Intra prediction ---------------------------------------------------------------------------

// Neighbor pixels of an n x n block; missing ones are filled in by load_edge.
struct Edge {
  uint8_t top[36];   // [0] = top left corner, [1..n] = top, [n+1..2n] = top right
  uint8_t left[36];  // [0] = top left corner, [1..n] = left, [n+1..2n] = repeat of left[n]
  bool has_top, has_left;
};

// above: the row above the block, block: the block itself. Passed separately because the unfiltered
// row above the MB row lives in another buffer.
ELV_STAGE void load_edge(Edge& edge, const uint8_t* above, const uint8_t* block, int stride,
                               int n, bool has_top, bool has_left, int has_top_right) {
  edge.has_top = has_top;
  edge.has_left = has_left;
  if (has_top)
    for (int i = 0; i < n; i++) edge.top[1 + i] = above[i];
  if (has_left)
    for (int i = 0; i < n; i++) edge.left[1 + i] = block[i * stride - 1];

  // Fill a missing edge with the first pixel of the other edge, or mid gray if both are missing.
  if (!has_top) {
    int fill = has_left ? edge.left[1] : 128;
    for (int i = 0; i < n; i++) edge.top[1 + i] = fill;
  }
  if (!has_left) {
    int fill = has_top ? edge.top[1] : 128;
    for (int i = 0; i < n; i++) edge.left[1 + i] = fill;
  }

  if (has_top && has_top_right) {
    for (int i = 0; i < n; i++) edge.top[1 + n + i] = above[n + i];
  } else {
    int fill = edge.top[n];
    for (int i = 0; i < n; i++) edge.top[1 + n + i] = fill;
  }
  int fill = edge.left[n];
  for (int i = 0; i < n; i++) edge.left[1 + n + i] = fill;

  edge.top[0] = edge.left[0] = (has_top && has_left) ? above[-1] : has_top ? edge.top[1] : edge.left[1];
}

// Has the top right neighbor been decoded? (bx, by, n4): position and size within the MB in 4x4 units.
ELV_AI int has_top_right(int bx, int by, int n4, bool right_mb_ready) {
  if (by == 0) return bx + n4 < 4 || right_mb_ready;
  if (bx + n4 >= 4) return 0;
  if (n4 == 2) return 1;
  return !((bx & 1) && (by & 1));
}

ELV_AI void fill_row(uint8_t* dst, int n, uint32_t pixels) {
  for (int x = 0; x < n; x += 4) *(PixelWord*)(dst + x) = pixels;
}

ELV_AI void intra_dc(const Edge& edge, int n, int log2n, uint8_t* dst, int stride) {
  const uint8_t *top = edge.top + 1, *left = edge.left + 1;
  int sum;
  if (edge.has_top == edge.has_left) {
    sum = n;
    for (int i = 0; i < n; i++) sum += top[i] + left[i];
    sum >>= log2n + 1;
  } else {
    const uint8_t* available = edge.has_top ? top : left;
    sum = n / 2;
    for (int i = 0; i < n; i++) sum += available[i];
    sum >>= log2n;
  }
  const uint32_t pixels = splat4(sum);
  for (int y = 0; y < n; y++, dst += stride) fill_row(dst, n, pixels);
}

ELV_AI void intra_vertical(const Edge& edge, int n, uint8_t* dst, int stride) {
  const uint8_t* top = edge.top + 1;
  uint32_t words[4];
  for (int x = 0; x < n; x += 4) words[x >> 2] = load4(top + x);
  for (int y = 0; y < n; y++, dst += stride)
    for (int x = 0; x < n; x += 4) *(PixelWord*)(dst + x) = words[x >> 2];
}

ELV_AI void intra_horizontal(const Edge& edge, int n, uint8_t* dst, int stride) {
  for (int y = 0; y < n; y++, dst += stride) fill_row(dst, n, splat4(edge.left[1 + y]));
}

ELV_AI void intra_planar(const Edge& edge, int n, int log2n, uint8_t* dst, int stride) {
  const uint8_t *top = edge.top + 1, *left = edge.left + 1;
  const int top_right = top[n - 1], bottom_left = left[n - 1];
  for (int y = 0; y < n; y++, dst += stride) {
    int horizontal = left[y] * n + n;
    const int step = top_right - left[y];
    for (int x = 0; x < n; x++) {
      horizontal += step;
      dst[x] = (horizontal + top[x] * (n - 1 - y) + bottom_left * (y + 1)) >> (log2n + 1);
    }
  }
}

// TrueMotion: top + left - corner
ELV_AI void intra_true_motion(const Edge& edge, int n, uint8_t* dst, int stride) {
  const uint8_t *top = edge.top + 1, *left = edge.left + 1;
  const int corner = edge.top[0];
  uint32_t words[4];
  for (int x = 0; x < n; x += 4) words[x >> 2] = load4(top + x);
  for (int y = 0; y < n; y++, dst += stride) {
    const int delta = left[y] - corner;
    const uint32_t lanes = residual_lanes(delta, delta);
    for (int x = 0; x < n; x += 4)
      *(PixelWord*)(dst + x) = add_residual4(words[x >> 2], lanes, lanes);
  }
}

// Shift per row, 1/32 pixel. The first 4 directions predict from the top edge, the last 3 from the left.
static const int8_t ANGLES[7] = {32, 13, -13, -26, 13, -13, -26};

ELV_AI void intra_angular(const Edge& edge, int direction, int n, uint8_t* dst, int stride) {
  const int angle = ANGLES[direction];
  const bool from_left = direction >= 4;
  const uint8_t* main_edge = from_left ? edge.left : edge.top;
  const uint8_t* side_edge = from_left ? edge.top : edge.left;

  // Negative angles reach behind the main edge; the side edge is projected there.
  uint8_t extended[56];
  uint8_t* ref = extended + 18;
  if (angle > 0) {
    ref = (uint8_t*)main_edge;
  } else {
    for (int i = 0; i <= n; i++) ref[i] = main_edge[i];
    const int lowest = (n * angle) >> 5;
    const int inverse_angle = angle == -13 ? 630 : 315;  // 256 * 32 / |angle|
    for (int i = -1; i >= lowest; i--) ref[i] = side_edge[(-i * inverse_angle + 128) >> 8];
  }

  for (int line = 0, position = angle; line < n; line++, position += angle) {
    const int frac = position & 31;
    const uint8_t* src = ref + (position >> 5) + 1;
    if (from_left) {
      uint8_t* out = dst + line;
      for (int i = 0; i < n; i++, out += stride)
        *out = (src[i] * (32 - frac) + src[i + 1] * frac + 16) >> 5;
    } else {
      uint8_t* out = dst + line * stride;
      for (int i = 0; i < n; i++) out[i] = (src[i] * (32 - frac) + src[i + 1] * frac + 16) >> 5;
    }
  }
}

ELV_STAGE void intra_predict(const Edge& edge, int mode, int n, int log2n, uint8_t* dst,
                                   int stride) {
  switch (mode) {
    case MODE_DC:          intra_dc(edge, n, log2n, dst, stride); return;
    case MODE_VERTICAL:    intra_vertical(edge, n, dst, stride); return;
    case MODE_HORIZONTAL:  intra_horizontal(edge, n, dst, stride); return;
    case MODE_PLANAR:      intra_planar(edge, n, log2n, dst, stride); return;
    case MODE_TRUE_MOTION: intra_true_motion(edge, n, dst, stride); return;
  }
  intra_angular(edge, mode - MODE_ANGULAR, n, dst, stride);
}

// ---- Deblocking filter --------------------------------------------------------------------------

// Strength of the edge between two 8x8 blocks: 0 = no filter, 1 = weak, 2 = strong (intra).
ELV_AI int edge_strength(const MotionInfo& a, const MotionInfo& b) {
  if (a.ref < 0 || b.ref < 0) return 2;
  if (a.residual | b.residual) return 1;
  if (a.ref != b.ref) return 1;
  for (int l = first_list(a); l <= last_list(a); l++)
    if (abs_int(a.mv[l][0] - b.mv[l][0]) >= 4 || abs_int(a.mv[l][1] - b.mv[l][1]) >= 4) return 1;
  return 0;
}

// The middle MB edge is not filtered if it lies inside a 16x16 transform or prediction.
ELV_AI bool inside_tx16(const MotionInfo& before, const MotionInfo& after) {
  return after.residual == RESIDUAL_TX16 && (after.ref < 0 || same_motion(before, after));
}

// Filter an edge. q: first pixel right of/below the edge, across: step across the edge,
// along: step along the edge, n: pixel count. alpha and beta preserve real edges.
ELV_AI void filter_edge(uint8_t* q, int across, int along, int n, int alpha, int beta, int tc) {
  for (; n--; q += along) {
    int p0 = q[-across], q0 = q[0], step = q0 - p0;
    if (abs_int(step) >= alpha || !step) continue;
    int p1 = q[-2 * across], q1 = q[across];
    if (abs_int(p1 - p0) >= beta || abs_int(q1 - q0) >= beta) continue;
    int delta = clamp_symmetric((4 * step + (p1 - q1) + 4) >> 3, tc);
    q[-across] = clip_u8(p0 + delta);
    q[0] = clip_u8(q0 - delta);
  }
}

#ifdef ELV_PIE
// Tables for elv_pie_dbh*. Rebuilt only when qp or strength changes.
struct DeblockTables {
  int8_t params[11][16];  // sign flipper, ±alpha, ±beta (twice), 4, -4, 1, -1
  int8_t tc[9][2][16];    // [left 8 strength * 3 + right 8 strength][+tc, -tc]
  int key;
};

ELV_AI DeblockTables& deblock_simd_tables(int qp, int db, int alpha, int beta, int tc_base) {
  static DeblockTables tables ELV_ALIGN16;
  const int key = qp * 8 + db;
  if (tables.key == key) return tables;
  tables.key = key;

  const int values[11] = {-128, alpha, -alpha, beta, -beta, beta, -beta, 4, -4, 1, -1};
  for (int i = 0; i < 11; i++) {
    PixelWord* out = (PixelWord*)tables.params[i];
    out[0] = out[1] = out[2] = out[3] = splat4(values[i] & 255);
  }
  for (int i = 0; i < 9; i++) {
    const int left = tc_base * (i / 3), right = tc_base * (i % 3);
    PixelWord* out = (PixelWord*)tables.tc[i];
    out[0] = out[1] = splat4(left);
    out[2] = out[3] = splat4(right);
    out[4] = out[5] = splat4(-left & 255);
    out[6] = out[7] = splat4(-right & 255);
  }
  return tables;
}
#endif

// Filter one MB row: all vertical edges first, then horizontal.
//   Y, U, V   : first pixels of the row; stride is the luma step, chroma's is half of it
//   has_above : there is an MB row above
//   mi        : first 8x8 block of the row, mi_stride: 8x8 row step
//   db        : frame filter strength, 0..7 (0 = off)
//   uniform   : optional speedup. If uniform[mb] is true the MB has one motion and no residual, so no
//               inner edges; 2 = also nothing to filter toward the MB on its left.
//               uniform[MAXW/16 + mb] is the same information for the row above.
// Many branches and few loops: -O3 only adds code here, and makes it about 10% slower.
#ifdef __XTENSA__
__attribute__((optimize("O2")))
#endif
ELV_STAGE void deblock_row(uint8_t* Y, uint8_t* U, uint8_t* V, int stride, int mbw,
                                 bool has_above, const MotionInfo* mi, int mi_stride, int qp, int db,
                                 const uint8_t* uniform = 0) {
  if (!db) return;
  const int qstep = QSTEP[qp];
  const int alpha = (qstep * db) >> 6;
  const int beta = ((qstep * db) >> 8) + 2;
  const int tc_base = (alpha >> 3) + 1;
  const int c_stride = stride >> 1;
  if (alpha < 2) return;

  // ---- Vertical edges. (bx, by): 8x8 units; in chroma only MB boundaries are filtered.
  auto vertical_edge_scalar = [&](int bx, int by, int strength) {
    const int tc = tc_base * strength;
    filter_edge(Y + by * 8 * stride + bx * 8, 1, stride, 8, alpha, beta, tc);
    if (!(bx & 1)) {
      const int offset = by * 4 * c_stride + bx * 4;
      filter_edge(U + offset, 1, c_stride, 4, alpha, beta, tc);
      filter_edge(V + offset, 1, c_stride, 4, alpha, beta, tc);
    }
  };
#ifdef ELV_PIE
  const bool simd = alpha <= 120;  // thresholds fit in int8
  DeblockTables& tables = deblock_simd_tables(qp, db, simd ? alpha : 0, beta, simd ? tc_base : 0);
#else
  const bool simd = false;
#endif
  // Two halves of 8 rows, with their strengths
  auto vertical_edge = [&](int bx, int upper, int lower) {
    if (!(upper | lower)) return;
#ifdef ELV_PIE
    if (simd) {
      alignas(16) uint32_t scratch[16];
      const int8_t(*tc)[16] = tables.tc[upper * 3 + lower];
      uint8_t* q = Y + bx * 8;
      elv_pie_dbv16(q, q + 8 * stride, stride, tables.params, tc, scratch);
      if (!(bx & 1)) {  // 8 rows of U and 8 of V together; tc changes every 4 rows
        const PixelWord* full = (const PixelWord*)tc;
        alignas(16) uint32_t tc_chroma[8];
        tc_chroma[0] = tc_chroma[2] = full[0];
        tc_chroma[1] = tc_chroma[3] = full[2];
        tc_chroma[4] = tc_chroma[6] = full[4];
        tc_chroma[5] = tc_chroma[7] = full[6];
        elv_pie_dbv16(U + bx * 4, V + bx * 4, c_stride, tables.params, tc_chroma, scratch);
      }
      return;
    }
#endif
    if (upper) vertical_edge_scalar(bx, 0, upper);
    if (lower) vertical_edge_scalar(bx, 1, lower);
  };
  for (int mb = 0; mb < mbw; mb++) {
    const bool is_uniform = uniform && uniform[mb];
    const MotionInfo* m = mi + mb * 2;
    int strength[2];
    if (mb && !(uniform && uniform[mb] == 2)) {  // left boundary of the MB
      if (is_uniform && uniform[mb - 1]) {
        strength[0] = strength[1] = edge_strength(m[-1], m[0]);
      } else {
        for (int by = 0; by < 2; by++) {
          const MotionInfo* right = m + by * mi_stride;
          strength[by] = edge_strength(right[-1], right[0]);
        }
      }
      vertical_edge(mb * 2, strength[0], strength[1]);
    }
    if (!is_uniform) {  // middle of the MB
      for (int by = 0; by < 2; by++) {
        const MotionInfo* right = m + by * mi_stride + 1;
        strength[by] = inside_tx16(right[-1], *right) ? 0 : edge_strength(right[-1], right[0]);
      }
      vertical_edge(mb * 2 + 1, strength[0], strength[1]);
    }
  }

  // ---- Horizontal edges. by = 0: top boundary of the MB, by = 1: middle.
#ifdef ELV_PIE
  if (simd) {
    for (int by = has_above ? 0 : 1; by < 2; by++) {
      for (int mb = 0; mb < mbw; mb++) {
        if (by && uniform && uniform[mb]) continue;
        int strength[2];
        if (!by && uniform && uniform[mb] && uniform[MAXW / 16 + mb]) {
          strength[0] = strength[1] = edge_strength(mi[mb * 2 - mi_stride], mi[mb * 2]);
        } else {
          for (int k = 0; k < 2; k++) {
            const MotionInfo* below = mi + by * mi_stride + mb * 2 + k;
            const MotionInfo* above = below - mi_stride;
            strength[k] = by && inside_tx16(*above, *below) ? 0 : edge_strength(*above, *below);
          }
        }
        if (!(strength[0] | strength[1])) continue;

        const int8_t(*tc)[16] = tables.tc[strength[0] * 3 + strength[1]];
        elv_pie_dbh16(Y + by * 8 * stride + mb * 16, stride, tables.params, tc);
        if (!by) {
          // Chroma is 8 pixels wide: the tc values of the two halves shrink to 4 bytes each.
          const PixelWord* full = (const PixelWord*)tc;
          alignas(16) uint32_t tc_chroma[8];
          tc_chroma[0] = full[0];
          tc_chroma[1] = full[2];
          tc_chroma[4] = full[4];
          tc_chroma[5] = full[6];
          tc_chroma[2] = tc_chroma[3] = tc_chroma[6] = tc_chroma[7] = 0;
          elv_pie_dbh8(U + mb * 8, c_stride, tables.params, tc_chroma);
          elv_pie_dbh8(V + mb * 8, c_stride, tables.params, tc_chroma);
        }
      }
    }
    return;
  }
#endif
  for (int by = has_above ? 0 : 1; by < 2; by++) {
    for (int bx = 0; bx < mbw * 2; bx++) {
      if (by && uniform && uniform[bx >> 1]) continue;
      const MotionInfo* below = mi + by * mi_stride + bx;
      const MotionInfo* above = below - mi_stride;
      if (by && inside_tx16(*above, *below)) continue;
      int strength = edge_strength(*above, *below);
      if (!strength) continue;

      const int planes = by ? 1 : 3;
      for (int plane = 0; plane < planes; plane++) {
        uint8_t* q = plane == 0 ? Y + by * 8 * stride + bx * 8 : (plane == 1 ? U : V) + bx * 4;
        filter_edge(q, plane ? c_stride : stride, 1, plane ? 4 : 8, alpha, beta, tc_base * strength);
      }
    }
  }
}

// ---- Motion vector prediction -------------------------------------------------------------------

// Build 4 candidates for merge/skip: neighbors first, then zero vectors; duplicates are skipped.
//   m         : top left 8x8 block of the MB, stride: 8x8 row step
//   is_b      : B frame
//   want      : build only up to this candidate (speeds up the decoder); the encoder wants all
ELV_FAST static void merge_list(const MotionInfo* m, int stride, bool is_b, MotionInfo* out,
                                int want = 3) {
  const MotionInfo* neighbors[6] = {
    m + stride - 1,  // bottom left
    m - stride + 1,  // top, right half
    m - stride + 2,  // top right
    m - stride - 1,  // top left
    m - 1,           // left
    m - stride,      // top
  };
  int count = 0;
  for (int i = 0; i < 6 && count <= want; i++) {
    if (neighbors[i]->ref < 0) continue;
    int k = 0;
    for (; k < count; k++)
      if (same_motion(out[k], *neighbors[i])) break;
    if (k == count) {
      out[count] = *neighbors[i];
      count++;
    }
  }

  // Zero vectors: first three with different references (duplicates skipped), then unconditionally.
  for (int z = 0; count <= want; z++) {
    const int ref = z == 0 ? REF_LIST0 : z == 1 ? (is_b ? REF_BI : REF_LIST1) : z == 2 ? REF_LIST1 : REF_LIST0;
    MotionInfo zero = {{{0, 0}, {0, 0}}, (int8_t)ref, RESIDUAL_NONE};
    int k = 0;
    if (z < 3)
      for (; k < count; k++)
        if (same_motion(out[k], zero)) break;
    if (z >= 3 || k == count) out[count++] = zero;
  }
  for (int i = 0; i <= want; i++) out[i].residual = RESIDUAL_NONE;
}

// Vector prediction: median of the left, top and top right (else top left) neighbors. If not all three
// use the same list, the first one that does is taken.
//   m : top left 8x8 block of the MB; (bx, by, bw): part position and width in 8x8 units
ELV_FAST static void mv_pred(const MotionInfo* m, int stride, int bx, int by, int bw, int list,
                             int& pred_x, int& pred_y) {
  const MotionInfo* block = m + by * stride + bx;
  const MotionInfo* above_left = block - stride - 1;
  const MotionInfo* neighbors[3] = {
    block - 1,
    block - stride,
    (by == 0 || bx + bw < 2) ? block - stride + bw : above_left,
  };
  if (neighbors[2]->ref == REF_OUTSIDE) neighbors[2] = above_left;

  const MotionInfo* usable[3];
  int count = 0;
  for (int i = 0; i < 3; i++) {
    int ref = neighbors[i]->ref;
    if (ref == list || ref == REF_BI) usable[count++] = neighbors[i];
  }
  if (!count) {
    pred_x = pred_y = 0;
    return;
  }
  if (count < 3) {
    pred_x = usable[0]->mv[list][0];
    pred_y = usable[0]->mv[list][1];
    return;
  }
  int median[2];
  for (int k = 0; k < 2; k++) {
    int a = usable[0]->mv[list][k], b = usable[1]->mv[list][k], c = usable[2]->mv[list][k];
    int low = a < b ? a : b, high = a < b ? b : a;
    median[k] = c < low ? low : c > high ? high : c;
  }
  pred_x = median[0];
  pred_y = median[1];
}

}  // namespace elv
