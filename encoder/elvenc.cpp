// ELV encoder (PC; x86 SSE2 or ARM NEON).
//
// Every decision minimizes J = distortion + lambda * bits + mu * decoder_cycles (RDO).
// Sections of this file:
//   1. Settings             command line options
//   2. Bit writers          actual range coder and bit estimator
//   3. Syntax               writing counterparts of the readers in elv_dec.h
//   4. Frames and metrics   Picture, SAD, SATD, SSE
//   5. Transform            forward DCT, RDOQ quantization, reconstruction
//   6. Frame encoder        motion search, intra/inter decision, FrameEncoder
//   7. GOP and rate control hierarchical B, mini-GOP of 8, decoder queue
//   8. Output file          audio and video groups, index
//   9. Program              input, scene cuts, parallel encoding of segments
//
// The film is split into segments at I frames; segments are independent and encoded in parallel. Input
// is read as a stream, only segments being encoded are held in memory. Output does not depend on thread count.
#include "elv_dec.h"

#ifdef __ARM_NEON
#include <arm_neon.h>
#else
#include <emmintrin.h>
#endif
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace elv;
using std::vector;
typedef uint8_t u8;

static const float INFINITE_COST = 1e30f;

// ==== 1. Settings ================================================================================

struct Options {
  vector<std::string> inputs;
  std::string output = "o.elv";        // -o
  std::string audio;                   // -audio  the film's audio (.ela, see audio_enc)
  int max_frames = 1 << 30;            // -n
  int threads = 0;                     // -j    0 = number of CPU cores
  int qp = 28;                         // -q    lower = better quality
  double min_psnr = 0;                 // -min  lowest per-frame PSNR (Y)
  double cycle_weight = 2;             // -mu   bits / thousand cycles: rate-cost weight (vs 0.2: +3% bits, -8% cycles)
  double tick_cycles = 0;              // -tick budget per frame; 0 = 90% of one core (240 MHz)
  int key_interval = 240;              // -k    largest distance between two I frames
  int min_key_interval = 8;            //       avoids back-to-back expensive I frames on flashes and fast transitions
  int gop = 8;                         // -g    mini-GOP size; 8 beats 4 and 2 in almost every group of a film
  float lambda_scale = 0.13f;          // -l
  float lambda_b = 1.25f;              // -lb   lambda multiplier for B frames
  float lambda_b_nonref = 1.25f;       //       for non-reference B
  int qp_offset_i = -4;                // -ofs  I, then levels 1, 2, 3 of the B hierarchy
  int qp_offset_b1 = 3, qp_offset_b2 = 4, qp_offset_b3 = 5;
};
static Options opt;

#include "cost.inc"  // decoder cycle model

// ==== 2. Bit writers =============================================================================

static float BIT_COST[4097];  // -log2(p / 4096)

static float bit_cost(const BitModel& model, int value) {
  unsigned p = prob_zero12(model);
  return BIT_COST[value ? 4096 - p : p];
}

// Only counts bits without writing; does not adapt contexts. Same interface as RangeEncoder.
struct BitEstimator {
  float bits = 0;
  void bit(BitModel& model, int value) { bits += bit_cost(model, value); }
  void bypass(int) { bits += 1; }
};

struct RangeEncoder {
  vector<u8> out;
  uint64_t low = 0;
  uint32_t range = 0xffffffffu;
  u8 cache = 0;                // byte held back because a carry may reach it
  uint64_t pending = 1;        // number of cache + the 0xff bytes following it

  void shift_low() {
    if ((uint32_t)low < 0xff000000u || (low >> 32)) {
      u8 byte = cache;
      do {
        out.push_back(u8(byte + (low >> 32)));
        byte = 0xff;
      } while (--pending);
      cache = u8(low >> 24);
    }
    pending++;
    low = (low & 0x00ffffff) << 8;
  }
  void normalize() {
    while (range < (1u << 24)) {
      range <<= 8;
      shift_low();
    }
  }
  void bit(BitModel& model, int value) {
    uint32_t bound = (range >> 12) * prob_zero12(model);
    if (!value) {
      range = bound;
      adapt_to_zero(model);
    } else {
      low += bound;
      range -= bound;
      adapt_to_one(model);
    }
    normalize();
  }
  void bypass(int value) {
    range >>= 1;
    if (value) low += range;
    normalize();
  }
  // The decoder reads 0 past the end of data, so trailing zeros can be dropped.
  void finish() {
    for (int i = 0; i < 5; i++) shift_low();
    while (out.size() > 5 && out.back() == 0) out.pop_back();
  }
};

// ==== 3. Syntax ==================================================================================
// Writer: RangeEncoder or BitEstimator. Each function matches its read_* counterpart in elv_dec.h.

static const u8* scan_table(int log2n) { return log2n == 2 ? SCAN4 : log2n == 3 ? SCAN8 : SCAN16; }

// e such that position is in [2^(e-1), 2^e)
static int last_exponent(int position) {
  int e = 0;
  while ((1 << e) <= position) e++;
  return e;
}

template <class Writer>
static void write_last_position(Writer& w, Contexts& c, int cls, int log2n, int position) {
  const int max_exponent = 2 * log2n;
  const int e = last_exponent(position);
  for (int i = 0; i < e; i++) w.bit(c.last_exponent[cls][i], 1);
  if (e < max_exponent) w.bit(c.last_exponent[cls][e], 0);
  if (e > 1) {
    w.bit(c.last_top_bit[cls][e], position >> (e - 2) & 1);
    for (int i = e - 3; i >= 0; i--) w.bypass(position >> i & 1);
  }
}

// Absolute value of a nonzero coefficient
template <class Writer>
static void write_level(Writer& w, Contexts& c, int cls, int scan_index, int sum, int level) {
  const int pos_class = position_class(scan_index), sum_class = SUM_CLASS[sum];
  w.bit(c.greater1[cls][pos_class][sum_class], level > 1);
  if (level <= 1) return;
  w.bit(c.greater2[cls][pos_class][sum_class], level > 2);
  if (level <= 2) return;
  int e = RICE_START[sum], rest = level - 3;
  while (rest >= (1 << e) && e < 20) {
    w.bypass(1);
    rest -= 1 << e;
    e++;
  }
  if (e < 20) w.bypass(0);
  for (int i = e - 1; i >= 0; i--) w.bypass(rest >> i & 1);
}

// levels: signed levels in scan order; last: last nonzero coefficient
template <class Writer>
static void write_coefs(Writer& w, Contexts& c, int cls, int log2n, const int16_t* levels, int last) {
  const u8* scan = scan_table(log2n);
  const int n = 1 << log2n, stride = n + 2;
  u8 level_map[18 * 18] = {0};
  write_last_position(w, c, cls, log2n, last);
  for (int i = last; i >= 0; i--) {
    const int x = scan[i] & (n - 1), y = scan[i] >> log2n;
    u8* a = level_map + y * stride + x;
    const int sum = neighbor_sum(a, stride), level = abs(levels[i]);
    if (i != last) w.bit(c.significant[cls][DIAGONAL_CLASS[x + y]][SUM_CLASS[sum]], level > 0);
    if (!level) continue;
    write_level(w, c, cls, i, sum, level);
    w.bypass(levels[i] < 0);
    *a = std::min<int>(level, MAX_CONTEXT_LEVEL);
  }
}

template <class Writer>
static void write_tree(Writer& w, BitModel* tree, int bits, int value) {
  int node = 1;
  for (int i = bits - 1; i >= 0; i--) {
    int b = value >> i & 1;
    w.bit(tree[node], b);
    node = node * 2 + b;
  }
}

template <class Writer>
static void write_intra_mode(Writer& w, Contexts& c, int left, int top, int mode) {
  if (left == top) top = left == MODE_DC ? MODE_PLANAR : MODE_DC;
  if (mode == left || mode == top) {
    w.bit(c.mode_predicted[0], 1);
    w.bit(c.mode_predicted[1], mode == top);
  } else {
    w.bit(c.mode_predicted[0], 0);
    write_tree(w, c.mode_tree, 4, mode);
  }
}

template <class Writer>
static void write_mvd(Writer& w, Contexts& c, int axis, int diff) {
  w.bit(c.mvd_nonzero[axis], diff != 0);
  if (!diff) return;
  const int magnitude = abs(diff);
  int e = 0;
  while ((2 << e) <= magnitude) e++;
  for (int i = 0; i < e; i++) w.bit(c.mvd_exponent[axis][i], 1);
  if (e < 12) w.bit(c.mvd_exponent[axis][e], 0);
  if (e) {
    w.bit(c.mvd_top_bit[axis][e], magnitude >> (e - 1) & 1);
    for (int i = e - 2; i >= 0; i--) w.bypass(magnitude >> i & 1);
  }
  w.bypass(diff < 0);
}

template <class Writer>
static void write_partition(Writer& w, Contexts& c, int partition) {
  w.bit(c.partition[0], partition > 0);
  if (!partition) return;
  w.bit(c.partition[1], partition == 3);
  if (partition < 3) w.bit(c.partition[2], partition == 2);
}

// Reference and vector differences of one partition. m: top-left 8x8 of the MB
template <class Writer>
static void write_part_motion(Writer& w, Contexts& c, const MotionInfo* m, int mi_stride, int bx,
                              int by, int bw, const MotionInfo& motion, int frame_type) {
  const int ref_context = frame_type == FRAME_P ? 0 : 1;
  w.bit(c.ref_list[ref_context][0], motion.ref > 0);
  if (motion.ref > 0) w.bit(c.ref_list[ref_context][1], motion.ref == REF_BI);
  for (int l = first_list(motion); l <= last_list(motion); l++) {
    int pred_x, pred_y;
    mv_pred(m, mi_stride, bx, by, bw, l, pred_x, pred_y);
    write_mvd(w, c, 0, motion.mv[l][0] - pred_x);
    write_mvd(w, c, 1, motion.mv[l][1] - pred_y);
  }
}

// ==== 4. Frames and metrics ======================================================================

static int clamp_index(int v, int size) { return std::min(std::max(v, 0), size - 1); }

struct Picture {
  enum { PAD = 48 };  // padding on each side of the quarter-pel planes

  int W, H;
  vector<u8> pixels;       // consecutive Y, U, V
  vector<u8> quarter[16];  // [fy * 4 + fx] planes for motion search, padded
  int quarter_stride;
  vector<u8> low;          // 1/4 resolution luma

  void alloc(int w, int h) {
    W = w;
    H = h;
    pixels.assign(w * h * 3 / 2 + 64, 0);
  }
  u8* plane(int p) { return pixels.data() + (p == 0 ? 0 : p == 1 ? W * H : W * H * 5 / 4); }
  const u8* plane(int p) const { return const_cast<Picture*>(this)->plane(p); }
  int stride(int p) const { return p ? W / 2 : W; }

  void build_low_res() {
    low.resize(W / 4 * (H / 4));
    for (int y = 0; y < H / 4; y++)
      for (int x = 0; x < W / 4; x++) {
        int sum = 8;
        for (int j = 0; j < 4; j++)
          for (int i = 0; i < 4; i++) sum += pixels[(y * 4 + j) * W + x * 4 + i];
        low[y * (W / 4) + x] = sum >> 4;
      }
  }

  // Single-pixel form of the luma filter in elv.h; q = quarter position (1..3)
  static u8 interpolate(int q, int a, int b, int c, int d, int e, int f) {
    int half = (a - 5 * b + 20 * c + 20 * d - 5 * e + f + 16) >> 5;
    half = half < 0 ? 0 : half > 255 ? 255 : half;
    return u8(q == 2 ? half : q == 1 ? (half + c + 1) >> 1 : (half + d + 1) >> 1);
  }

  void build_quarter_planes() {
    const int S = quarter_stride = W + 2 * PAD;
    const int rows = H + 2 * PAD;
    for (auto& q : quarter) q.assign(S * rows, 0);

    // Full-pel plane: copy with replicated edges
    u8* full = quarter[0].data();
    for (int y = 0; y < rows; y++) {
      const u8* src = pixels.data() + clamp_index(y - PAD, H) * W;
      u8* dst = full + y * S;
      memset(dst, src[0], PAD);
      memcpy(dst + PAD, src, W);
      memset(dst + PAD + W, src[W - 1], PAD);
    }
    // Horizontal quarters, then vertical quarters from each of them
    for (int q = 1; q < 4; q++)
      for (int y = 0; y < rows; y++) {
        const u8* a = full + y * S;
        u8* dst = quarter[q].data() + y * S;
        for (int x = 2; x < S - 3; x++)
          dst[x] = interpolate(q, a[x - 2], a[x - 1], a[x], a[x + 1], a[x + 2], a[x + 3]);
      }
    for (int fx = 0; fx < 4; fx++)
      for (int q = 1; q < 4; q++)
        for (int y = 2; y < rows - 3; y++) {
          const u8* a = quarter[fx].data() + y * S;
          u8* dst = quarter[q * 4 + fx].data() + y * S;
          for (int x = 0; x < S; x++)
            dst[x] = interpolate(q, a[x - 2 * S], a[x - S], a[x], a[x + S], a[x + 2 * S], a[x + 3 * S]);
        }
  }

  // Prediction of block (x, y) displaced by quarter-pel (mvx, mvy); its stride is quarter_stride
  const u8* predicted(int x, int y, int mvx, int mvy) const {
    return quarter[(mvy & 3) * 4 + (mvx & 3)].data() + (y + PAD + (mvy >> 2)) * quarter_stride + x +
           PAD + (mvx >> 2);
  }
};
typedef std::shared_ptr<Picture> PicturePtr;

// Both implementations give the same result:
//   sad       sum of absolute differences; w = 16 or 8
//   sad_quads sads of the four 8x8s of a 16x16, separately
//   sad8x4_x16  8x4 sads at 16 adjacent positions (b, b + 1, ...)
//   satd8x8   sum of absolute values in the Hadamard transform of an 8x8 difference / 8
//   average16 rounded average of two predictions; dst stride 16, w = 16 or 8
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

// ==== 5. Transform ===============================================================================

static float DCT_BASIS[3][16][16];  // [log2n - 2][frequency][sample]

static void init_tables() {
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

// Unit-norm DCT of the (source - prediction) difference
static void forward_dct(const u8* src, int src_stride, const u8* pred, int pred_stride, int log2n,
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

// Greedy RDOQ. In reverse scan the context depends only on already chosen coefficients, so one pass
// is enough. Two options compete at each position: continue the chosen tail, or drop the tail and make
// this the last coefficient of the block.
// Returns: D + lambda * R (excluding the cbf bit); energy = distortion of leaving the block empty.
// If last = -1 the block is zero, the return value is its energy and levels may be left unwritten.
static float quantize_rdo(const float* coefs, int log2n, int cls, float step, float lambda,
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

// Reconstruct the quantized block as the decoder will and add it to dst.
static void reconstruct_block(const int16_t* levels, int last, int log2n, int qstep, u8* dst,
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

// ==== 6. Frame encoder ===========================================================================

struct Mv {
  int x, y;
};

// A coding choice tried (or selected) for one macroblock
struct MbChoice {
  // Header
  bool skip = false, intra = false, merge = false;
  int merge_index = 0;
  int partition = 0;
  MotionInfo motion[4];  // per 8x8
  // Residual
  int tx = 0;            // 0 = 16x16, 1 = 8x8, 2 = 4x4
  int16_t levels[384];   // 256 luma, 64 U, 64 V; each block in its own scan order
  int last[18];          // last nonzero coefficient per block, -1 = empty; [16], [17] = U, V
  // Intra
  u8 luma_modes[16];     // in transform block order (for tx = 2, 4x4s within each 8x8)
  bool chroma_from_luma = true;
  int chroma_mode = 0;
  // Prediction, then reconstructed pixels
  alignas(16) u8 Y[256], U[64], V[64];

  float cost = INFINITE_COST;

  void clear_residual() {
    for (int& l : last) l = -1;
  }
};

// Position of the k-th luma transform block within the MB, in pixels
struct BlockPosition {
  int x, y;
};
static BlockPosition block_position(int tx, int k) {
  if (tx == 2) return {(k >> 2 & 1) * 8 + (k & 1) * 4, (k >> 3) * 8 + (k >> 1 & 1) * 4};
  return {(k & 1) * 8, (k >> 1) * 8};
}

struct EncodedFrame {
  int type, deblock, qp;
  int refs[2], store;  // slots
  int disp;            // display order, from the start of the segment
  vector<u8> payload;  // without header
  double cycles = 0;   // estimated decode cost; 0 = unknown
  double sse[3] = {0};
};

// Encoder state carried between frames
struct CodecState {
  int W, H, mbw, mbh;
  Contexts contexts[3];
  std::array<PicturePtr, NREF> slots;
};

// sads and satds of the vectors tried for one MB, per 8x8. The 16x16, 16x8, 8x16 and 8x8 searches
// mostly look at the same vectors; each 8x8 is computed once.
struct MotionCostCache {
  enum { SIZE = 1024 };
  struct Entry {
    uint32_t generation = 0;
    int x, y;
    u8 known;  // which 8x8s have been computed
    int cost[4];
  };
  vector<Entry> entries = vector<Entry>(SIZE);
  uint32_t generation = 0;

  void clear() { generation++; }
  Entry& find(int x, int y) {
    Entry& e = entries[(x * 37 + y * 409) & (SIZE - 1)];
    if (e.generation != generation || e.x != x || e.y != y) {
      e.generation = generation;
      e.x = x;
      e.y = y;
      e.known = 0;
    }
    return e;
  }
};

// Motion found between source frames at 1/4 resolution. Shared by repeated attempts.
struct CoarseMotion {
  typedef std::shared_ptr<const vector<Mv>> Field;  // one vector per MB
  std::mutex mutex;
  std::map<std::pair<int, int>, Field> fields;       // (frame, reference)

  Field get(const vector<PicturePtr>& source, int t, int ref);
  void forget_before(int t) {
    std::lock_guard<std::mutex> lock(mutex);
    fields.erase(fields.begin(), fields.lower_bound({t, 0}));
  }
};

struct FrameEncoder {
  CodecState& codec;
  const Picture& source;
  const int W, H;
  double cycle_weight = 0;  // bits / thousand cycles

  // Per-frame settings (set up in encode)
  int type, qstep;
  float step;               // qstep, in pixel units
  float lambda;             // price of a bit in SSE terms
  float sqrt_lambda;        // price of a bit in SAD/SATD terms
  double cycle_lambda = 0;  // price of a cycle in SSE terms
  Contexts* c;
  RangeEncoder rc;
  const Picture* refs[2];
  RefPic ref_planes[2];
  CoarseMotion::Field coarse[2];
  MotionCostCache sad_cache[2], satd_cache[2], bi_cache;
  float cycle_cost[4][64];  // motion_cost_table
  Scratch scratch;
  PicturePtr recon;         // unfiltered reconstruction

  // Grids kept over the whole frame
  int mi_stride;
  vector<MotionInfo> motion_grid;  // per 8x8; padded with one row on top and one column each on left and right
  vector<u8> skip_grid, intra_grid;  // per MB
  vector<u8> mode_grid;              // intra mode per 4x4
  double cycles = 0;
  float inter_estimate = 0;          // preliminary SATD-scale cost of the MB's best inter candidate

  FrameEncoder(CodecState& state, const Picture& src)
      : codec(state), source(src), W(state.W), H(state.H) {}

  MotionInfo* motion_at(int mx, int my) { return &motion_grid[(my * 2 + 1) * mi_stride + 1 + mx * 2]; }

  const u8* source_at(int plane, int mx, int my) const {
    const int n = plane ? 8 : 16;
    return source.plane(plane) + my * n * source.stride(plane) + mx * n;
  }

  // ---- Bitstream writing (Writer: RangeEncoder or BitEstimator) ----------------------------------

  // For non-merge inter MBs also fills the `m` grid: the next partition's prediction looks at the previous.
  template <class Writer>
  void write_header(Writer& w, const MbChoice& mb, int mx, int my, MotionInfo* m) {
    if (type != FRAME_I) {
      const int index = my * codec.mbw + mx;
      auto neighbors = [&](const vector<u8>& grid) {
        return (mx ? grid[index - 1] : 0) + (my ? grid[index - codec.mbw] : 0);
      };
      w.bit(c->skip[neighbors(skip_grid)], mb.skip);
      if (!mb.skip) w.bit(c->intra[neighbors(intra_grid)], mb.intra);
    }
    if (mb.intra) return;

    if (!mb.skip) w.bit(c->merge, mb.merge);
    if (mb.skip || mb.merge) {
      for (int i = 0; i < 3; i++) {
        w.bit(c->merge_index[i], mb.merge_index > i);
        if (mb.merge_index <= i) break;
      }
      return;
    }
    write_partition(w, *c, mb.partition);
    for (int part = 0; part < PART_COUNT[mb.partition]; part++) {
      const int bx = PART_X[mb.partition][part], by = PART_Y[mb.partition][part];
      const int bw = PART_W[mb.partition], bh = PART_H[mb.partition];
      const MotionInfo& motion = mb.motion[by * 2 + bx];
      write_part_motion(w, *c, m, mi_stride, bx, by, bw, motion, type);
      for (int y = 0; y < bh; y++)
        for (int x = 0; x < bw; x++) m[(by + y) * mi_stride + bx + x] = motion;
    }
  }

  // Intra mode grid; coordinates are in 4x4 units within the frame
  int mode_left_of(int x4, int y4) { return x4 ? mode_grid[y4 * (W / 4) + x4 - 1] : MODE_DC; }
  int mode_above(int x4, int y4) { return y4 ? mode_grid[(y4 - 1) * (W / 4) + x4] : MODE_DC; }
  void set_modes(int x4, int y4, int n4, int mode) {
    for (int y = 0; y < n4; y++)
      for (int x = 0; x < n4; x++) mode_grid[(y4 + y) * (W / 4) + x4 + x] = mode;
  }

  template <class Writer>
  void write_residual(Writer& w, const MbChoice& mb, int mx, int my) {
    w.bit(c->tx_size[mb.intra][0], mb.tx > 0);
    if (mb.tx) w.bit(c->tx_size[mb.intra][1], mb.tx == 2);

    const int log2n = 4 - mb.tx, n = 1 << log2n, cls = CLASS_LUMA16 - mb.tx;
    const int blocks = 1 << (2 * mb.tx);
    bool any = false, group_coded = true;
    for (int k = 0; k < blocks; k++) {
      if (mb.tx == 2 && (k & 3) == 0) {  // shared bit of four 4x4s
        group_coded = false;
        for (int i = 0; i < 4; i++) group_coded |= mb.last[k + i] >= 0;
        w.bit(c->cbf_luma[2], group_coded);
      }
      if (mb.intra) {
        const BlockPosition pos = block_position(mb.tx, k);
        const int x4 = mx * 4 + pos.x / 4, y4 = my * 4 + pos.y / 4;
        const int mode = mb.luma_modes[mb.tx == 1 ? k * 4 : k];
        write_intra_mode(w, *c, mode_left_of(x4, y4), mode_above(x4, y4), mode);
        set_modes(x4, y4, n / 4, mode);
      }
      if (!group_coded) continue;
      const bool coded = mb.last[k] >= 0;
      w.bit(c->cbf_luma[mb.tx == 2 ? 3 : mb.tx], coded);
      if (coded) write_coefs(w, *c, cls, log2n, mb.levels + k * n * n, mb.last[k]);
      any |= coded;
    }

    if (mb.intra) {
      w.bit(c->chroma_mode_explicit, !mb.chroma_from_luma);
      if (!mb.chroma_from_luma) write_tree(w, c->chroma_mode_tree, 2, mb.chroma_mode);
    }
    int coded_before = any;
    for (int p = 0; p < 2; p++) {
      const int last = mb.last[16 + p];
      w.bit(c->cbf_chroma[p][coded_before], last >= 0);
      if (last >= 0) write_coefs(w, *c, CLASS_CHROMA, 3, mb.levels + 256 + p * 64, last);
      coded_before = p ? 0 : coded_before + (last >= 0);
    }
  }

  // ---- Residual coding ---------------------------------------------------------------------------

  struct BlockResult {
    float cost;    // including the cbf bit
    int last;      // -1 = leaving it empty is cheaper
    float energy;  // distortion of leaving it empty
  };

  // Quantize one transform block and compare with leaving it empty.
  BlockResult code_block(const u8* src, int src_stride, const u8* pred, int pred_stride, int log2n,
                         int cls, BitModel& cbf, int16_t* levels) {
    float coefs[256];
    forward_dct(src, src_stride, pred, pred_stride, log2n, coefs);
    int last;
    float energy;
    float coded = quantize_rdo(coefs, log2n, cls, step, lambda, *c, levels, last, energy);
    double block_cycles = last >= 0 ? cycles_transform(levels, last, log2n) : 0;
    float empty_cost = energy + lambda * bit_cost(cbf, 0);
    float coded_cost = coded + lambda * bit_cost(cbf, 1) + cycle_lambda * block_cycles;
    if (last < 0 || empty_cost <= coded_cost) return {empty_cost, -1, energy};
    return {coded_cost, last, energy};
  }

  // Chroma residuals: the prediction is in mb.U/V, reconstruction overwrites it. Returns the cost.
  float code_chroma(MbChoice& mb, int mx, int my, bool luma_coded) {
    float cost = 0;
    int coded_before = luma_coded;
    for (int p = 0; p < 2; p++) {
      u8* pixels = p ? mb.V : mb.U;
      int16_t* levels = mb.levels + 256 + p * 64;
      BlockResult r = code_block(source_at(p + 1, mx, my), W / 2, pixels, 8, 3, CLASS_CHROMA,
                                 c->cbf_chroma[p][coded_before], levels);
      cost += r.cost;
      mb.last[16 + p] = r.last;
      reconstruct_block(levels, r.last, 3, qstep, pixels, 8);
      coded_before = p ? 0 : coded_before + (r.last >= 0);
    }
    return cost;
  }

  // Code the inter luma residual with the given transform size (without reconstructing).
  // Stops early if the cost exceeds `limit`.
  float code_inter_luma(const MbChoice& mb, MbChoice& out, int mx, int my, float limit) {
    const u8* src = source_at(0, mx, my);
    const int tx = out.tx, log2n = 4 - tx, n = 1 << log2n, cls = CLASS_LUMA16 - tx;
    float cost = lambda * (bit_cost(c->tx_size[0][0], tx > 0) +
                           (tx ? bit_cost(c->tx_size[0][1], tx == 2) : 0));
    auto code = [&](int k, BitModel& cbf) {
      const BlockPosition pos = block_position(tx, k);
      BlockResult r = code_block(src + pos.y * W + pos.x, W, mb.Y + pos.y * 16 + pos.x, 16, log2n,
                                 cls, cbf, out.levels + k * n * n);
      out.last[k] = r.last;
      return r;
    };

    if (tx < 2) {
      for (int k = 0; k < (tx ? 4 : 1) && cost < limit; k++) cost += code(k, c->cbf_luma[tx]).cost;
      return cost;
    }
    for (int group = 0; group < 4 && cost < limit; group++) {  // four 4x4s share a cbf bit
      float energy = 0, coded_cost = lambda * bit_cost(c->cbf_luma[2], 1);
      for (int i = 0; i < 4; i++) {
        BlockResult r = code(group * 4 + i, c->cbf_luma[3]);
        coded_cost += r.cost;
        energy += r.energy;
      }
      float empty_cost = energy + lambda * bit_cost(c->cbf_luma[2], 0);
      if (empty_cost <= coded_cost) {
        cost += empty_cost;
        for (int i = 0; i < 4; i++) out.last[group * 4 + i] = -1;
      } else {
        cost += coded_cost;
      }
    }
    return cost;
  }

  // Inter residual: mb.Y/U/V come in as prediction, return as reconstruction. Returns cost (no header).
  // If it cannot come out cheaper than `limit`, stops early and returns INFINITE_COST.
  float code_inter_residual(MbChoice& mb, int mx, int my, float limit) {
    float best_cost = limit;
    MbChoice best = mb;
    for (int tx = 0; tx < 3; tx++) {
      MbChoice trial;
      trial.tx = tx;
      trial.clear_residual();
      float cost = code_inter_luma(mb, trial, mx, my, best_cost);
      if (cost < best_cost) {
        best_cost = cost;
        best.tx = tx;
        memcpy(best.levels, trial.levels, 256 * sizeof(int16_t));
        memcpy(best.last, trial.last, 16 * sizeof(int));
      }
      if (tx == 0 && trial.last[0] < 0 && cost < lambda * 3) break;  // already almost perfect
      if (tx == 1 && best.tx == 0 && cost > best_cost * 1.15f) break;             // getting more expensive as it shrinks
    }

    if (best_cost >= limit) return INFINITE_COST;

    bool any = false;
    const int log2n = 4 - best.tx, n = 1 << log2n;
    for (int k = 0; k < (1 << (2 * best.tx)); k++) {
      const BlockPosition pos = block_position(best.tx, k);
      if (best.last[k] >= 0) any = true;
      reconstruct_block(best.levels + k * n * n, best.last[k], log2n, qstep,
                        best.Y + pos.y * 16 + pos.x, 16);
    }
    best_cost += code_chroma(best, mx, my, any);
    mb = best;
    return best_cost;
  }

  void predict_inter(MbChoice& mb, int mx, int my) {
    const MotionInfo* m = mb.motion;
    if (same_motion(m[0], m[1]) && same_motion(m[0], m[2]) && same_motion(m[0], m[3])) {
      predict_part(ref_planes, W, H, m[0], mx * 16, my * 16, 16, 16, (PixelWord*)mb.Y, 4,
                   (PixelWord*)mb.U, (PixelWord*)mb.V, 2, scratch);
      return;
    }
    for (int i = 0; i < 4; i++) {
      const int bx = i & 1, by = i >> 1;
      const int chroma_offset = by * 32 + bx * 4;
      predict_part(ref_planes, W, H, m[i], mx * 16 + bx * 8, my * 16 + by * 8, 8, 8,
                   (PixelWord*)(mb.Y + by * 128 + bx * 8), 4, (PixelWord*)(mb.U + chroma_offset),
                   (PixelWord*)(mb.V + chroma_offset), 2, scratch);
    }
  }

  // ---- Motion search -----------------------------------------------------------------------------

  // Approximate bit cost of a vector difference
  static float mvd_bits(int diff) {
    diff = abs(diff);
    return diff ? 2.2f + 1.7f * (31 - __builtin_clz(diff)) : 0.6f;
  }

  // Clip the vector so it stays inside the padded planes.
  Mv clamp_mv(int x, int y, int w, int h, Mv mv) const {
    const int margin = Picture::PAD - 20;
    const int limit = 4092;  // the difference of two vectors must also be writable (write_mvd: at most 8191)
    auto clamp = [](int v, int low, int high) { return std::min(std::max(v, low), high); };
    return {clamp(mv.x, std::max(-limit, -(x + margin) * 4), std::min(limit, (W + margin - x - w) * 4)),
            clamp(mv.y, std::max(-limit, -(y + margin) * 4), std::min(limit, (H + margin - y - h) * 4))};
  }

  // SATD-scale price of motion compensation cycles; depends only on vector fraction and block size.
  void build_cycle_cost() {
    for (int size = 0; size < 4; size++)
      for (int i = 0; i < 64; i++)
        cycle_cost[size][i] = !(cycle_lambda > 0) ? 0 : float(cycle_lambda / lambda * sqrt_lambda *
            cycles_motion(i & 7, i >> 3, size & 1 ? 8 : 16, size & 2 ? 8 : 16));
  }
  float motion_cycle_cost(Mv mv, int w, int h) const {
    return cycle_cost[(w == 8) + 2 * (h == 8)][(mv.y & 7) * 8 + (mv.x & 7)];
  }

  // sad or satd of a block, as a sum over 8x8s. (px, py) = MB, (bx, by) = block position within the MB.
  int cached_cost(MotionCostCache& cache, bool precise, int list, int px, int py, int bx, int by, int w, int h,
                  Mv mv, const u8* other) {
    MotionCostCache::Entry& e = cache.find(mv.x, mv.y);
    const int first = by / 8 * 2 + bx / 8;
    const int wanted = ((w == 16 ? 3 : 1) | (h == 16 ? (w == 16 ? 12 : 4) : 0)) << first;
    int missing = wanted & ~e.known;
    if (missing) {
      const u8* src = source.plane(0) + py * W + px;
      const u8* p = refs[list]->predicted(px, py, mv.x, mv.y);
      int stride = refs[list]->quarter_stride;
      alignas(16) u8 average[256];
      if (other) {
        average16(average, p, stride, other, 16, 16, 16);
        p = average;
        stride = 16;
      }
      if (!precise && missing == 15) {
        sad_quads(src, W, p, stride, e.cost);
      } else {
        for (int i = 0; i < 4; i++) {
          if (!(missing >> i & 1)) continue;
          const int x = (i & 1) * 8, y = (i >> 1) * 8;
          const u8 *a = src + y * W + x, *b = p + y * stride + x;
          e.cost[i] = precise ? satd8x8(a, W, b, stride) : sad(a, W, b, stride, 8, 8);
        }
      }
      e.known |= missing;
    }
    int sum = 0;
    for (int i = 0; i < 4; i++)
      if (wanted >> i & 1) sum += e.cost[i];
    return sum;
  }

  // Find the best vector for block (bx, by, w, h) of the MB; returns its cost.
  //   pred  : vector prediction (for the difference cost)
  //   other : bidirectional search. The other list's prediction (stride 16); in this case only a fine
  //           search around `best` is done.
  float search_motion(int list, int px, int py, int bx, int by, int w, int h, Mv pred,
                      const vector<Mv>& candidates, Mv& best, const u8* other = nullptr) {
    const int x = px + bx, y = py + by;
    float best_cost = INFINITE_COST;
    auto try_mv = [&](Mv mv, bool precise) {
      mv = clamp_mv(x, y, w, h, mv);
      const float rate = sqrt_lambda * (mvd_bits(mv.x - pred.x) + mvd_bits(mv.y - pred.y)) +
                         (precise ? motion_cycle_cost(mv, w, h) : 0);
      if (rate >= best_cost) return;
      MotionCostCache& cache = other ? bi_cache : precise ? satd_cache[list] : sad_cache[list];
      const float cost = rate + cached_cost(cache, precise, list, px, py, bx, by, w, h, mv, other);
      if (cost < best_cost) {
        best_cost = cost;
        best = mv;
      }
    };

    // Full-pel: start from the candidates, scan 8 neighbors (SAD). Step goes from 8 pixels to 1 at 16x16;
    // smaller blocks start from the 16x16 result, so 1 pixel is enough for them.
    if (!other) {
      for (Mv mv : candidates) try_mv({(mv.x + 2) & ~3, (mv.y + 2) & ~3}, false);
      static const Mv directions[8] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
      for (int size = w + h == 32 ? 32 : 4; size >= 4; size >>= 1)
        for (int iteration = 0; iteration < 8; iteration++) {
          const Mv center = best;
          for (Mv d : directions) try_mv({center.x + d.x * size, center.y + d.y * size}, false);
          if (center.x == best.x && center.y == best.y) break;
        }
    }

    // Half and quarter pel (SATD)
    best_cost = INFINITE_COST;
    try_mv(best, true);
    if (!other)
      for (Mv mv : candidates) try_mv(mv, true);
    for (int size = 2; size; size >>= 1)
      for (int iteration = 0; iteration < 3; iteration++) {
        const Mv center = best;
        for (int dy = -1; dy <= 1; dy++)
          for (int dx = -1; dx <= 1; dx++)
            if (dx || dy) try_mv({center.x + dx * size, center.y + dy * size}, true);
        if (center.x == best.x && center.y == best.y) break;
      }
    return best_cost;
  }

  // ---- Intra decision ----------------------------------------------------------------------------

  // Choose a luma block's mode, write reconstruction to `recon` and mode to the grid. Returns the cost.
  float code_intra_block(MbChoice& mb, int k, int mx, int my) {
    const int tx = mb.tx, log2n = 4 - tx, n = 1 << log2n, n4 = n / 4, cls = CLASS_LUMA16 - tx;
    const BlockPosition pos = block_position(tx, k);
    const int bx = pos.x / 4, by = pos.y / 4, x4 = mx * 4 + bx, y4 = my * 4 + by;
    const u8* src = source_at(0, mx, my) + pos.y * W + pos.x;
    u8* dst = recon->plane(0) + (my * 16 + pos.y) * W + mx * 16 + pos.x;

    Edge edge;
    const bool has_top = my > 0 || by, right_mb_ready = my > 0 && mx + 1 < codec.mbw;
    load_edge(edge, dst - W, dst, W, n, has_top, mx > 0 || bx,
              has_top && has_top_right(bx, by, n4, right_mb_ready));

    // Rank all modes by SATD...
    const int left = mode_left_of(x4, y4), above = mode_above(x4, y4);
    auto mode_bits = [&](int mode) {
      BitEstimator e;
      write_intra_mode(e, *c, left, above, mode);
      return e.bits;
    };
    struct Candidate {
      float cost;
      int mode;
    } candidates[NMODE];
    alignas(16) u8 predictions[NMODE][256];
    for (int mode = 0; mode < NMODE; mode++) {
      const u8* pred = predictions[mode];
      intra_predict(edge, mode, n, log2n, predictions[mode], 16);
      int distortion = n == 4 ? satd4x4(src, W, pred, 16) : satd(src, W, pred, 16, n, n);
      candidates[mode] = {distortion + sqrt_lambda * mode_bits(mode), mode};
    }
    std::sort(candidates, candidates + NMODE,
              [](const Candidate& a, const Candidate& b) { return a.cost < b.cost; });

    // ...and actually code the best few.
    float best_cost = INFINITE_COST;
    int best_last = -1, best_mode = 0;
    int16_t best_levels[256];
    for (int t = 0; t < (tx == 2 ? 3 : 4); t++) {
      const int mode = candidates[t].mode;
      int16_t levels[256];
      BlockResult r = code_block(src, W, predictions[mode], 16, log2n, cls,
                                 c->cbf_luma[tx == 2 ? 3 : tx], levels);
      float cost = r.cost + lambda * mode_bits(mode);
      if (cost < best_cost) {
        best_cost = cost;
        best_last = r.last;
        best_mode = mode;
        memcpy(best_levels, levels, n * n * sizeof(int16_t));
      }
    }

    mb.last[k] = best_last;
    memcpy(mb.levels + k * n * n, best_levels, n * n * sizeof(int16_t));
    if (tx == 0)      memset(mb.luma_modes, best_mode, 16);
    else if (tx == 1) memset(mb.luma_modes + k * 4, best_mode, 4);
    else              mb.luma_modes[k] = best_mode;
    for (int y = 0; y < n; y++) memcpy(dst + y * W, predictions[best_mode] + y * 16, n);
    reconstruct_block(best_levels, best_last, log2n, qstep, dst, W);
    set_modes(x4, y4, n4, best_mode);
    return best_cost;
  }

  // Preliminary SATD-scale intra cost: 8x8 prediction from the source's own neighbors, no mode bits
  float estimate_intra(int mx, int my) {
    const u8* src = source_at(0, mx, my);
    float total = 0;
    for (int k = 0; k < 4; k++) {
      const int x = k & 1, y = k >> 1;
      const u8* block = src + y * 8 * W + x * 8;
      const bool has_top = my > 0 || y, right_mb_ready = my > 0 && mx + 1 < codec.mbw;
      Edge edge;
      load_edge(edge, block - W, block, W, 8, has_top, mx > 0 || x,
                has_top && has_top_right(x * 2, y * 2, 2, right_mb_ready));
      int best = 1 << 30;
      for (int mode = 0; mode < NMODE; mode++) {
        alignas(16) u8 pred[256];
        intra_predict(edge, mode, 8, 3, pred, 16);
        best = std::min(best, satd8x8(block, W, pred, 16));
      }
      total += best;
    }
    return total;
  }

  // Try coding the MB as intra; if cheaper than `best`, replace it.
  void try_intra(MbChoice& best, int mx, int my, MotionInfo* m) {
    const bool has_left = mx > 0, has_top = my > 0, has_tr = has_top && mx + 1 < codec.mbw;
    const u8* recon_y = recon->plane(0) + my * 16 * W + mx * 16;
    u8 saved_modes[16];
    for (int i = 0; i < 16; i++) saved_modes[i] = mode_grid[(my * 4 + i / 4) * (W / 4) + mx * 4 + i % 4];

    // Luma: the cheapest of the three transform sizes
    MbChoice luma;
    float luma_cost = INFINITE_COST;
    for (int tx = 0; tx < 3; tx++) {
      MbChoice trial;
      trial.intra = true;
      trial.tx = tx;
      trial.clear_residual();
      BitEstimator e;
      e.bit(c->tx_size[1][0], tx > 0);
      if (tx) e.bit(c->tx_size[1][1], tx == 2);
      float cost = lambda * e.bits;
      for (int k = 0; k < 1 << (2 * tx) && cost < luma_cost; k++) {
        cost += code_intra_block(trial, k, mx, my);
        if (tx == 2 && (k & 3) == 0) cost += lambda * 0.3f;  // shared cbf bit of four 4x4s, approximate
      }
      if (cost < luma_cost) {
        luma_cost = cost;
        luma = trial;
        for (int y = 0; y < 16; y++) memcpy(luma.Y + y * 16, recon_y + y * W, 16);
      }
      for (int i = 0; i < 16; i++) mode_grid[(my * 4 + i / 4) * (W / 4) + mx * 4 + i % 4] = saved_modes[i];
    }

    // Chroma: one mode shared by both planes
    bool any = false;
    for (int i = 0; i < 16; i++) any |= luma.last[i] >= 0;
    // Counterpart of mode_left[0] in the decoder: luma mode at the MB's top-right corner
    const int derived_mode = luma.luma_modes[luma.tx == 0 ? 0 : luma.tx == 1 ? 4 : 5];
    Edge edges[2];
    for (int p = 0; p < 2; p++) {
      const u8* d = recon->plane(p + 1) + my * 8 * (W / 2) + mx * 8;
      load_edge(edges[p], d - W / 2, d, W / 2, 8, has_top, has_left, has_tr);
    }
    float chroma_cost = INFINITE_COST;
    MbChoice choice = luma;
    for (int t = 0; t < 5; t++) {  // 0 = derive from luma, 1..4 = first four modes, signaled explicitly
      const int mode = t == 0 ? derived_mode : t - 1;
      if (t && mode == derived_mode) continue;
      MbChoice trial = luma;
      trial.chroma_from_luma = t == 0;
      trial.chroma_mode = mode;
      intra_predict(edges[0], mode, 8, 3, trial.U, 8);
      intra_predict(edges[1], mode, 8, 3, trial.V, 8);
      BitEstimator e;
      e.bit(c->chroma_mode_explicit, t > 0);
      if (t) write_tree(e, c->chroma_mode_tree, 2, mode);
      float cost = code_chroma(trial, mx, my, any) + lambda * e.bits;
      if (cost < chroma_cost) {
        chroma_cost = cost;
        choice = trial;
      }
    }

    BitEstimator e;
    choice.intra = true;
    write_header(e, choice, mx, my, m);
    choice.cost = luma_cost + chroma_cost + lambda * e.bits +
                  cycle_lambda * (cost_model.coded_mb + cost_model.intra_mb);
    for (auto& motion : choice.motion) motion.ref = REF_INTRA;
    if (choice.cost < best.cost) best = choice;
  }

  // ---- Inter decision ----------------------------------------------------------------------------

  // Bit cost of the header. write_header may modify the grid, so the previous state is restored.
  float header_bits(const MbChoice& mb, int mx, int my, MotionInfo* m) {
    MotionInfo saved[4] = {m[0], m[1], m[mi_stride], m[mi_stride + 1]};
    BitEstimator e;
    write_header(e, mb, mx, my, m);
    m[0] = saved[0];
    m[1] = saved[1];
    m[mi_stride] = saved[2];
    m[mi_stride + 1] = saved[3];
    return e.bits;
  }

  struct InterCandidate {
    MbChoice mb;
    float cost;  // preliminary SATD-scale cost
  };

  // The 9 blocks searched for motion: 0 = 16x16, 1-2 = 16x8, 3-4 = 8x16, 5-8 = 8x8
  struct SearchBlock {
    int x, y, w, h;
  };
  static const SearchBlock& search_block(int k) {
    static const SearchBlock blocks[9] = {
      {0, 0, 16, 16},
      {0, 0, 16, 8}, {0, 8, 16, 8},
      {0, 0, 8, 16}, {8, 0, 8, 16},
      {0, 0, 8, 8}, {8, 0, 8, 8}, {0, 8, 8, 8}, {8, 8, 8, 8},
    };
    return blocks[k];
  }

  // Collect merge candidates, 16x16 (uni and bi) and partitioned options with preliminary costs.
  vector<InterCandidate> collect_inter_candidates(int mx, int my, MotionInfo* m) {
    const u8* src = source_at(0, mx, my);
    const int px = mx * 16, py = my * 16;
    vector<InterCandidate> result;
    result.reserve(24);
    auto add = [&](MbChoice& mb) {
      predict_inter(mb, mx, my);
      float bits = header_bits(mb, mx, my, m);
      float cost = satd(src, W, mb.Y, 16, 16, 16) + sqrt_lambda * bits +
                   (cycle_lambda > 0 ? cycle_lambda / lambda * sqrt_lambda * cycles_prediction(mb.motion) : 0);
      result.push_back({mb, cost});
    };
    auto add_whole = [&](const MotionInfo& motion) {
      MbChoice mb;
      for (auto& k : mb.motion) k = motion;
      add(mb);
    };

    // Merge
    MotionInfo merge[4];
    merge_list(m, mi_stride, type != FRAME_P, merge);
    for (int i = 0; i < 4; i++) {
      bool duplicate = false;
      for (int k = 0; k < i; k++) duplicate |= same_motion(merge[k], merge[i]);
      if (duplicate) continue;
      MbChoice mb;
      mb.merge = true;
      mb.merge_index = i;
      for (auto& k : mb.motion) k = merge[i];
      add(mb);
    }

    const int list_count = refs[1] == refs[0] ? 1 : 2;
    Mv best_mv[2][9], pred[2];
    float best_cost[2][9];
    vector<Mv> starts[2];
    auto search = [&](int l, int k) {
      const SearchBlock& b = search_block(k);
      best_cost[l][k] = search_motion(l, px, py, b.x, b.y, b.w, b.h, pred[l], starts[l], best_mv[l][k]);
    };
    auto single_cost = [&](int k) { return list_count == 2 ? std::min(best_cost[0][k], best_cost[1][k]) : best_cost[0][k]; };

    auto make_motion = [&](int ref, int k) {
      MotionInfo motion;
      motion.ref = ref;
      motion.residual = RESIDUAL_NONE;
      for (int l = 0; l < 2; l++) {
        const bool used = ref == REF_BI || ref == l;
        motion.mv[l][0] = used ? best_mv[l][k].x : 0;
        motion.mv[l][1] = used ? best_mv[l][k].y : 0;
      }
      return motion;
    };

    // 16x16
    for (int l = 0; l < list_count; l++) {
      sad_cache[l].clear();
      satd_cache[l].clear();
      starts[l].push_back({0, 0});
      for (int i = 0; i < 4; i++)
        if (merge[i].ref == l || merge[i].ref == REF_BI) starts[l].push_back({merge[i].mv[l][0], merge[i].mv[l][1]});
      starts[l].push_back((*coarse[l])[my * codec.mbw + mx]);
      mv_pred(m, mi_stride, 0, 0, 2, l, pred[l].x, pred[l].y);
      starts[l].push_back(pred[l]);
      search(l, 0);
    }
    for (int l = 0; l < list_count; l++) add_whole(make_motion(l, 0));
    if (list_count == 2) add_whole(refine_bidirectional(make_motion(REF_BI, 0), px, py, m));

    // If the whole MB already fits well, the header bits of splitting are not won back.
    float whole_cost = INFINITE_COST;
    for (const auto& candidate : result) whole_cost = std::min(whole_cost, candidate.cost);
    if (whole_cost < sqrt_lambda * 50) return result;

    // Four 8x8s first; if even their sum cannot beat 16x16, 16x8 and 8x16 are not searched.
    float quarters_cost = 0;
    for (int k = 5; k < 9; k++) {
      for (int l = 0; l < list_count; l++) {
        if (k == 5) {
          pred[l] = best_mv[l][0];
          starts[l].push_back(best_mv[l][0]);
        }
        search(l, k);
      }
      quarters_cost += single_cost(k);
    }
    const bool try_halves = quarters_cost < single_cost(0);
    for (int l = 0; l < list_count && try_halves; l++) {
      starts[l].assign(&best_mv[l][5], &best_mv[l][9]);
      starts[l].push_back(best_mv[l][0]);
      for (int k = 1; k < 5; k++) search(l, k);
    }

    // Partitions: best reference for each part (0, 1 or bidirectional)
    auto pick = [&](int k) {
      const SearchBlock& b = search_block(k);
      int ref = REF_LIST0;
      if (list_count == 2) {
        ref = best_cost[1][k] < best_cost[0][k];
        const Mv mv0 = best_mv[0][k], mv1 = best_mv[1][k];
        const u8* p0 = refs[0]->predicted(px + b.x, py + b.y, mv0.x, mv0.y);
        const u8* p1 = refs[1]->predicted(px + b.x, py + b.y, mv1.x, mv1.y);
        const int stride0 = refs[0]->quarter_stride, stride1 = refs[1]->quarter_stride;
        alignas(16) u8 average[256];
        average16(average, p0, stride0, p1, stride1, b.w, b.h);
        float bi_cost = satd(src + b.y * W + b.x, W, average, 16, b.w, b.h) + sqrt_lambda * 8 +
                        motion_cycle_cost(mv0, b.w, b.h) + motion_cycle_cost(mv1, b.w, b.h);
        if (bi_cost < best_cost[ref][k]) ref = REF_BI;
      }
      return make_motion(ref, k);
    };
    if (try_halves) {
      MbChoice mb;
      mb.partition = 1;
      mb.motion[0] = mb.motion[1] = pick(1);
      mb.motion[2] = mb.motion[3] = pick(2);
      if (!same_motion(mb.motion[0], mb.motion[2])) add(mb);
    }
    if (try_halves) {
      MbChoice mb;
      mb.partition = 2;
      mb.motion[0] = mb.motion[2] = pick(3);
      mb.motion[1] = mb.motion[3] = pick(4);
      if (!same_motion(mb.motion[0], mb.motion[1])) add(mb);
    }
    {
      MbChoice mb;
      mb.partition = 3;
      for (int i = 0; i < 4; i++) mb.motion[i] = pick(5 + i);
      add(mb);
    }
    return result;
  }

  // Bidirectional 16x16: keep one vector fixed and refine the other, in turn.
  MotionInfo refine_bidirectional(MotionInfo motion, int px, int py, const MotionInfo* m) {
    Mv pred[2];
    for (int l = 0; l < 2; l++) mv_pred(m, mi_stride, 0, 0, 2, l, pred[l].x, pred[l].y);
    for (int iteration = 0; iteration < 4; iteration++) {
      const int l = iteration & 1, o = 1 - l;
      alignas(16) u8 other[256];
      const u8* p = refs[o]->predicted(px, py, motion.mv[o][0], motion.mv[o][1]);
      for (int y = 0; y < 16; y++) memcpy(other + y * 16, p + y * refs[o]->quarter_stride, 16);

      Mv best = {motion.mv[l][0], motion.mv[l][1]};
      bi_cache.clear();
      search_motion(l, px, py, 0, 0, 16, 16, pred[l], {}, best, other);
      const bool changed = best.x != motion.mv[l][0] || best.y != motion.mv[l][1];
      motion.mv[l][0] = best.x;
      motion.mv[l][1] = best.y;
      if (iteration && !changed) break;
    }
    return motion;
  }

  void try_inter(MbChoice& best, int mx, int my, MotionInfo* m) {
    vector<InterCandidate> candidates = collect_inter_candidates(mx, my, m);
    std::sort(candidates.begin(), candidates.end(),
              [](const InterCandidate& a, const InterCandidate& b) { return a.cost < b.cost; });

    // Fully code the 4 candidates with the best preliminary cost; skip is tried for all merge candidates.
    inter_estimate = candidates[0].cost;
    const float limit = candidates[0].cost * 1.25f + sqrt_lambda * 4;
    int fully_coded = 0;
    for (auto& candidate : candidates) {
      const bool code_fully = fully_coded < 4 && candidate.cost < limit;
      const bool try_skip = candidate.mb.merge;
      if (!code_fully && !try_skip) continue;
      const double pred_cycles = cycles_prediction(candidate.mb.motion);
      if (try_skip) {
        MbChoice mb = candidate.mb;
        mb.skip = true;
        float bits = header_bits(mb, mx, my, m);
        mb.cost = sse(source_at(0, mx, my), W, mb.Y, 16, 16, 16) +
                  sse(source_at(1, mx, my), W / 2, mb.U, 8, 8, 8) +
                  sse(source_at(2, mx, my), W / 2, mb.V, 8, 8, 8) + lambda * bits +
                  cycle_lambda * pred_cycles;
        mb.clear_residual();
        if (mb.cost < best.cost) best = mb;
        if (best.skip && best.cost < lambda * 16) break;  // coding a residual cannot beat this
      }
      if (code_fully) {
        fully_coded++;
        MbChoice mb = candidate.mb;
        float bits = header_bits(mb, mx, my, m);
        const float fixed_cost = lambda * bits + cycle_lambda * pred_cycles;
        mb.cost = fixed_cost + code_inter_residual(mb, mx, my, best.cost - fixed_cost);
        if (mb.cost < best.cost) best = mb;
      }
    }
  }

  // ---- Macroblock and frame ----------------------------------------------------------------------

  void encode_macroblock(int mx, int my) {
    MotionInfo* m = motion_at(mx, my);
    MbChoice best;
    if (type != FRAME_I) try_inter(best, mx, my, m);
    if (type == FRAME_I || (best.cost > lambda * 12 && estimate_intra(mx, my) < 1.3f * inter_estimate)) try_intra(best, mx, my, m);

    // Bitstream
    write_header(rc, best, mx, my, m);
    skip_grid[my * codec.mbw + mx] = best.skip;
    intra_grid[my * codec.mbw + mx] = best.intra;
    if (!best.intra) set_modes(mx * 4, my * 4, 4, MODE_DC);
    int coded = 0;  // one bit per 8x8
    if (!best.skip) {
      write_residual(rc, best, mx, my);
      for (int k = 0; k < (1 << (2 * best.tx)); k++)
        if (best.last[k] >= 0) coded |= best.tx == 0 ? 15 : best.tx == 1 ? 1 << k : 1 << (k >> 2);
    }

    // State seen by later MBs
    for (int i = 0; i < 4; i++) {
      MotionInfo motion = best.motion[i];
      motion.residual = (coded >> i & 1) ? (best.tx == 0 ? RESIDUAL_TX16 : RESIDUAL_CODED) : RESIDUAL_NONE;
      m[(i >> 1) * mi_stride + (i & 1)] = motion;
    }
    cycles += cycles_macroblock(best);
    const u8* planes[3] = {best.Y, best.U, best.V};
    for (int p = 0; p < 3; p++) {
      const int n = p ? 8 : 16, stride = recon->stride(p);
      for (int y = 0; y < n; y++)
        memcpy(recon->plane(p) + (my * n + y) * stride + mx * n, planes[p] + y * n, n);
    }
  }

  // Choose filter strength (0..7) by trial: the one minimizing true SSE wins.
  PicturePtr choose_deblocking(int qp, int& best_strength, double best_sse[3]) {
    PicturePtr best;
    double best_total = 1e30;
    best_strength = 0;
    for (int strength = 0; strength < 8; strength++) {
      PicturePtr filtered = std::make_shared<Picture>();
      filtered->alloc(W, H);
      filtered->pixels = recon->pixels;
      for (int my = 0; my < codec.mbh; my++)
        deblock_row(filtered->plane(0) + my * 16 * W, filtered->plane(1) + my * 8 * (W / 2),
                    filtered->plane(2) + my * 8 * (W / 2), W, codec.mbw, my > 0, motion_at(0, my),
                    mi_stride, qp, strength);
      double plane_sse[3], total = 0;
      for (int p = 0; p < 3; p++) {
        plane_sse[p] = sse(source.plane(p), source.stride(p), filtered->plane(p), filtered->stride(p),
                           p ? W / 2 : W, p ? H / 2 : H);
        total += plane_sse[p];
      }
      if (total < best_total) {
        best_total = total;
        best_strength = strength;
        best = filtered;
        for (int p = 0; p < 3; p++) best_sse[p] = plane_sse[p];
      }
    }
    return best;
  }

  // ref0, ref1: reference slots; store: slot the result is written to
  EncodedFrame encode(int frame_type, int qp, int ref0, int ref1, int store, int disp) {
    type = frame_type;
    qstep = QSTEP[qp];
    step = qstep / 16.f;
    const float type_scale = type == FRAME_B_NONREF ? opt.lambda_b_nonref : type == FRAME_B ? opt.lambda_b : 1.f;
    lambda = type_scale * opt.lambda_scale * step * step;
    sqrt_lambda = sqrtf(lambda);
    cycle_lambda = cycle_weight * lambda / 1000;
    build_cycle_cost();
    if (type == FRAME_I)
      for (auto& contexts : codec.contexts) reset(contexts);
    c = &codec.contexts[type > FRAME_B ? FRAME_B : type];

    mi_stride = codec.mbw * 2 + 2;
    MotionInfo outside = {};
    outside.ref = REF_OUTSIDE;
    motion_grid.assign(mi_stride * (codec.mbh * 2 + 1), outside);
    skip_grid.assign(codec.mbw * codec.mbh, 0);
    intra_grid = skip_grid;
    mode_grid.assign(W / 4 * (H / 4), MODE_DC);

    if (type != FRAME_I) {
      refs[0] = codec.slots[ref0].get();
      refs[1] = codec.slots[ref1].get();
      for (int l = 0; l < 2; l++)
        for (int p = 0; p < 3; p++) ref_planes[l].plane[p] = refs[l]->plane(p);
    }
    recon = std::make_shared<Picture>();
    recon->alloc(W, H);
    for (int my = 0; my < codec.mbh; my++)
      for (int mx = 0; mx < codec.mbw; mx++) encode_macroblock(mx, my);
    rc.finish();

    EncodedFrame frame;
    int deblock;
    PicturePtr final_picture = choose_deblocking(qp, deblock, frame.sse);
    if (type != FRAME_B_NONREF) {
      final_picture->build_quarter_planes();
      final_picture->build_low_res();
    }
    codec.slots[store] = final_picture;

    cycles += cycles_frame(rc.out.size(), type, deblock, codec.mbw * codec.mbh);
    frame.type = type;
    frame.deblock = deblock;
    frame.qp = qp;
    frame.refs[0] = ref0;
    frame.refs[1] = ref1;
    frame.store = store;
    frame.disp = disp;
    frame.cycles = cycles;
    frame.payload = std::move(rc.out);
    return frame;
  }
};

// Full search at 1/4 resolution; 2 pixels around the MB are included too.
static Mv search_coarse(const Picture& source, const Picture& reference, int mx, int my) {
  const int w = source.W / 4, h = source.H / 4;
  const int x = std::max(0, std::min(mx * 4 - 2, w - 8)), y = std::max(0, std::min(my * 4 - 2, h - 8));
  const int bw = std::min(8, w), bh = std::min(8, h);
  const u8 *src = &source.low[y * w + x], *ref = &reference.low[y * w + x];
  const int dx0 = std::max(-28, -x), dx1 = std::min(28, w - bw - x);
  int best_cost = 1 << 30;
  Mv best = {0, 0};
  auto consider = [&](int dx, int dy, int cost) {
    cost += abs(dx) + abs(dy);
    if (cost < best_cost) {
      best_cost = cost;
      best = {dx, dy};
    }
  };
  for (int dy = std::max(-20, -y); dy <= std::min(20, h - bh - y); dy++) {
    const u8* row = ref + dy * w;
    if (bw < 8 || bh < 8 || dx1 - dx0 < 15) {
      for (int dx = dx0; dx <= dx1; dx++) {
        int cost = 0;
        for (int j = 0; j < bh; j++)
          for (int i = 0; i < bw; i++) cost += abs(src[j * w + i] - row[j * w + i + dx]);
        consider(dx, dy, cost);
      }
      continue;
    }
    for (int dx = dx0; dx <= dx1; dx += 16) {
      const int first = std::min(dx, dx1 - 15);
      uint16_t costs[16];
      sad8x4_x16(src, w * 2, row + first, w * 2, costs);  // 4 of the 8 rows are enough
      for (int i = 0; i < 16; i++) consider(first + i, dy, costs[i] * 2);
    }
  }
  return {best.x * 16, best.y * 16};  // 1/4 resolution -> quarter pel
}

CoarseMotion::Field CoarseMotion::get(const vector<PicturePtr>& source, int t, int ref) {
  {
    std::lock_guard<std::mutex> lock(mutex);
    auto it = fields.find({t, ref});
    if (it != fields.end()) return it->second;
  }
  const Picture &picture = *source[t], &reference = *source[ref];
  auto field = std::make_shared<vector<Mv>>();
  for (int my = 0; my < picture.H / 16; my++)
    for (int mx = 0; mx < picture.W / 16; mx++) field->push_back(search_coarse(picture, reference, mx, my));
  std::lock_guard<std::mutex> lock(mutex);
  return fields[{t, ref}] = field;
}

// ==== 7. GOP and rate control ====================================================================

// Frame rate (num / den); read from the Y4M header, 24 if absent.
struct FrameRate {
  int num = 24, den = 1;
  double fps() const { return double(num) / den; }
};
static FrameRate frame_rate;

static const int PREROLL_FRAMES = 6;  // decoder starts this many frames ahead of display

// Entire state of encoding at one point. Copyable: repeated attempts start from the same copy.
struct EncoderState {
  const vector<PicturePtr>* source;          // the segment's frames
  CoarseMotion* coarse;
  int qp = 0;
  CodecState codec;
  int last_anchor = 0, previous_anchor = 0;  // slots of the last two I/P frames
  vector<EncodedFrame> out;
  double cycle_weight = 0;
  int thrift = 0;                            // simplification level of the last group (encode_group_within_limits)
  bool stop_when_late = false;               // abandon a late group: it will be re-encoded anyway

  // Simulation of the decoder queue
  double clock = 0;                          // decoder's current time, cycles
  double worst_lateness = -1e30;             // > 0 means a frame missed its display time
  std::array<int, NREF> slot_display;        // display order of the frame in the slot

  double min_psnr = 99;

  EncoderState() { slot_display.fill(-1000); }
};

static void encode_frame(EncoderState& s, int t, int type, int qp_offset, int ref0, int ref1, int store) {
  FrameEncoder encoder(s.codec, *(*s.source)[t]);
  encoder.cycle_weight = s.cycle_weight;
  const int qp = std::min(63, std::max(0, s.qp + qp_offset));
  if (type != FRAME_I) {
    encoder.coarse[0] = s.coarse->get(*s.source, t, s.slot_display[ref0]);
    encoder.coarse[1] = ref1 == ref0 ? encoder.coarse[0] : s.coarse->get(*s.source, t, s.slot_display[ref1]);
  }
  s.out.push_back(encoder.encode(type, qp, ref0, ref1, store, t));
  const EncodedFrame& frame = s.out.back();

  const double samples = 65025. * s.codec.W * s.codec.H;
  s.min_psnr = std::min(s.min_psnr, 10 * log10(samples / std::max(1., frame.sse[0])));

  // Decoding cannot start before the old frame in the slot has been displayed.
  const double slot_free = (s.slot_display[store] + 1 + PREROLL_FRAMES) * opt.tick_cycles;
  s.clock = std::max(s.clock, slot_free) + frame.cycles;
  // Give the lead back toward the segment's end, so the next one can also start as far ahead.
  const double lead = PREROLL_FRAMES * (1 - double(t) / s.source->size());
  s.worst_lateness = std::max(s.worst_lateness, s.clock - (t + lead) * opt.tick_cycles);
  s.slot_display[store] = t;
}

// Of the slots not in `in_use`, the one whose display ends earliest
static int find_free_slot(const EncoderState& s, std::initializer_list<int> in_use) {
  int best = -1;
  for (int i = 0; i < NREF; i++) {
    const bool used = std::find(in_use.begin(), in_use.end(), i) != in_use.end();
    if (!used && (best < 0 || s.slot_display[i] < s.slot_display[best])) best = i;
  }
  return best;
}

// Code the frames between (low, high) as B by splitting at the middle.
// keep0..2: slots still needed by upper levels (-1 = none)
static void encode_b_hierarchy(EncoderState& s, int low, int high, int low_slot, int high_slot,
                               int depth, int keep0, int keep1, int keep2) {
  if (high - low < 2 || (s.stop_when_late && s.worst_lateness > 0)) return;
  const int middle = (low + high) / 2;
  const int type = high - low <= 2 ? FRAME_B_NONREF : FRAME_B;
  const int qp_offset = depth == 0 ? opt.qp_offset_b1 : depth == 1 ? opt.qp_offset_b2 : opt.qp_offset_b3;
  const int slot = find_free_slot(
      s, {s.previous_anchor, s.last_anchor, low_slot, high_slot, keep0, keep1, keep2});
  encode_frame(s, middle, type, qp_offset, low_slot, high_slot, slot);
  encode_b_hierarchy(s, low, middle, low_slot, slot, depth + 1, keep0 == -1 ? high_slot : keep0,
                     high_slot, keep2);
  encode_b_hierarchy(s, middle, high, slot, high_slot, depth + 1, keep0, keep1, keep2);
}

// Group of n frames after the anchor at t0: first the P at the end, then the Bs in between
static void encode_mini_gop(EncoderState& s, int t0, int n) {
  const int slot = find_free_slot(s, {s.previous_anchor, s.last_anchor});
  encode_frame(s, t0 + n, FRAME_P, 0, s.last_anchor, s.previous_anchor, slot);
  s.previous_anchor = s.last_anchor;
  s.last_anchor = slot;
  encode_b_hierarchy(s, t0, t0 + n, s.previous_anchor, slot, 0, -1, -1, -1);
}

// Code the `total` frames after t0 in mini-GOPs.
static void encode_group(EncoderState& s, int t0, int total) {
  while (total > 0) {
    const int n = std::min(opt.gop, total);
    encode_mini_gop(s, t0, n);
    t0 += n;
    total -= n;
  }
}

// If the decoder would be late, the group is simplified step by step: 0 = normal, 1 = cycle weight at its
// limit, each further step raises QP by one. If the weight grows past the limit the encoder writes no
// coefficients at all (gray frame); a late frame is better than a broken one.
static const double MAX_CYCLE_WEIGHT = 4;
static const int MAX_QP_RAISE = 8;
static const int MAX_THRIFT = 1 + MAX_QP_RAISE;
static const double THRIFT_GAIN = 0.04;  // fraction of cycles one step removes, approximate

static void encode_key_frame(EncoderState& s, int t) {
  s.cycle_weight = opt.cycle_weight;  // don't carry the previous group's weight into the I frame
  const EncoderState start = s;
  for (int raise = 0;; raise += 2) {
    s = start;
    s.worst_lateness = -1e30;
    const int slot = find_free_slot(s, {});
    encode_frame(s, t, FRAME_I, opt.qp_offset_i + raise, 0, 0, slot);
    s.previous_anchor = s.last_anchor = slot;
    if (s.worst_lateness <= 0 || raise >= MAX_QP_RAISE) return;
  }
}

struct RateStats {
  int retries = 0;
  int late_groups = 0;          // groups the decoder cannot keep up with
  int low_quality_groups = 0;   // those below the -min threshold
  double worst_lateness = -1e30;

  void add(const RateStats& o) {
    retries += o.retries;
    late_groups += o.late_groups;
    low_quality_groups += o.low_quality_groups;
    worst_lateness = std::max(worst_lateness, o.worst_lateness);
  }
};

// Code the group at the lowest step the decoder keeps up with. Heavy scenes span several groups, so start
// slightly below the previous group's step; the next try is estimated from the size of the lateness (or
// slack). If quality is below the -min threshold, QP is lowered too.
static void encode_group_within_limits(EncoderState& s, int t, int count, RateStats& stats) {
  const int max_attempts = 14;
  const EncoderState start = s;
  int thrift = std::max(0, s.thrift - 2), too_low_thrift = -1, qp_drop = 0;

  EncoderState best;
  double least_penalty = 1e30;
  for (int attempt = 0; attempt < max_attempts; attempt++) {
    if (attempt) stats.retries++;
    s = start;
    s.thrift = thrift;
    s.cycle_weight = thrift ? std::max(MAX_CYCLE_WEIGHT, opt.cycle_weight) : opt.cycle_weight;
    s.qp = std::max(0, opt.qp + std::max(0, thrift - 1) - qp_drop);
    s.worst_lateness = -1e30;
    s.min_psnr = 99;
    s.stop_when_late = thrift < MAX_THRIFT && opt.min_psnr <= 0;
    encode_group(s, t, count);

    const bool complete = s.out.size() == start.out.size() + count;
    const bool late = s.worst_lateness > 0, low_quality = s.min_psnr < opt.min_psnr;
    const double penalty = std::max(0., s.worst_lateness) / 1e5 +
                           std::max(0., opt.min_psnr - s.min_psnr) * 10 + thrift * 1e-6;
    if (complete && penalty < least_penalty) {
      least_penalty = penalty;
      best = s;
    }

    double cycles = 0;
    for (size_t i = start.out.size(); i < s.out.size(); i++) cycles += s.out[i].cycles;
    const int steps = int(std::min(fabs(s.worst_lateness) / cycles / THRIFT_GAIN, double(MAX_THRIFT)));
    if (late) {
      if (thrift == MAX_THRIFT || low_quality) break;
      too_low_thrift = thrift;
      thrift = std::min(MAX_THRIFT, thrift + std::max(1, steps));
    } else if (low_quality) {
      if (!s.qp) break;
      qp_drop += opt.min_psnr - s.min_psnr > 1.5 ? 2 : 1;
    } else {  // on time; if there is slack, try a lower step too
      const int lower = std::max(too_low_thrift + 1, thrift - steps);
      if (lower >= thrift) break;
      thrift = lower;
    }
  }
  s = best;
  s.qp = opt.qp;

  if (s.min_psnr < opt.min_psnr) stats.low_quality_groups++;
  if (s.worst_lateness > 0) stats.late_groups++;
  stats.worst_lateness = std::max(stats.worst_lateness, s.worst_lateness);
}

// key[t]: frame t will be an I frame; key[0] always is.
static void encode_segment(EncoderState& s, const vector<char>& key, RateStats& stats) {
  const int frame_count = s.source->size();
  int t = 0;  // last coded anchor
  encode_key_frame(s, 0);
  while (t < frame_count - 1) {
    if (key[t + 1]) {
      encode_key_frame(s, ++t);
      continue;
    }
    int count = 1;
    while (count < 8 && t + count + 1 < frame_count && !key[t + count + 1]) count++;
    encode_group_within_limits(s, t, count, stats);
    t += count;
    s.coarse->forget_before(t);
  }
}

// ==== 8. Output file =============================================================================

static void put_u32(u8* out, uint32_t v) {
  for (int i = 0; i < 4; i++) out[i] = v >> 8 * i;
}

static bool read_file(const std::string& path, vector<u8>& data) {
  FILE* f = fopen(path.c_str(), "rb");
  if (!f) return false;
  u8 buffer[65536];
  while (size_t n = fread(buffer, 1, sizeof buffer, f)) data.insert(data.end(), buffer, buffer + n);
  fclose(f);
  return true;
}

// The film's entire audio
struct AudioTrack {
  int packet_ms = 0, skip = 0;  // 0 = no audio
  vector<u8> data;              // packets back to back: 16-bit length, data
  vector<size_t> packets;       // position of each packet in data, total size at the end

  int count() const { return packets.empty() ? 0 : packets.size() - 1; }

  // Append packets; false if there is a partial packet
  bool add(const u8* b, size_t size) {
    if (packets.empty()) packets.push_back(0);
    data.insert(data.end(), b, b + size);
    while (packets.back() < data.size()) {
      const size_t at = packets.back();
      const size_t end = at + 2 <= data.size() ? at + 2 + (data[at] | data[at + 1] << 8) : data.size() + 1;
      if (end > data.size()) return false;
      packets.push_back(end);
    }
    return true;
  }
  // Header: audio_enc/elvaenc.c
  bool load(const std::string& path) {
    vector<u8> file;
    if (!read_file(path, file) || file.size() < 16 || memcmp(file.data(), "ELA1", 4) || !file[15]) return false;
    skip = file[12] | file[13] << 8;
    packet_ms = file[15];
    return add(file.data() + 16, file.size() - 16);
  }
};

// Writes segments, each starting with an I frame, into a single file, placing their audio in the groups.
// File layout: elv_dec.h, FileHeader and GroupHeader
class Muxer {
 public:
  AudioTrack audio;
  uint64_t bytes = 0, audio_bytes = 0;
  int frame_count = 0, key_count = 0;
  int late_frames = 0;  // frames missing display time when the whole file is played continuously (estimate)

  bool open(const std::string& path, int W, int H) {
    file_ = fopen(path.c_str(), "wb");
    W_ = W;
    H_ = H;
    slot_display_.fill(-1000);
    const u8 empty[FILE_HDR] = {0};
    if (file_) write(empty, FILE_HDR);
    return file_;
  }

  void append(const vector<EncodedFrame>& frames, int count) {
    const std::array<int, NREF> slot = map_slots(frames);
    for (size_t i = 0; i < frames.size(); i++) {
      const EncodedFrame& frame = frames[i];
      const int disp = frame_count + frame.disp, store = slot[frame.store];
      if (frame.type == FRAME_I) {
        size_t next = i + 1;
        while (next < frames.size() && frames[next].type != FRAME_I) next++;
        begin_group(disp, frame_count + (next < frames.size() ? frames[next].disp : count));
      }
      const size_t size = frame.payload.size();
      const u8 header[HDR] = {  // fields: Decoder::peek
        u8(size), u8(size >> 8), u8(size >> 16), u8(frame.type | frame.deblock << 2), u8(frame.qp),
        u8(slot[frame.refs[0]] | slot[frame.refs[1]] << 4), u8(store), u8(disp), u8(disp >> 8), u8(disp >> 16),
      };
      write(header, HDR);
      write(frame.payload.data(), size);

      const double slot_free = (slot_display_[store] + 1 + PREROLL_FRAMES) * opt.tick_cycles;
      clock_ = std::max(clock_, slot_free) + frame.cycles;
      if (clock_ > (disp + PREROLL_FRAMES) * opt.tick_cycles) late_frames++;
      slot_display_[store] = disp;
    }
    frame_count += count;
  }

  bool close() {
    u8 header[FILE_HDR] = {
      'E', 'L', 'V', '3', u8(W_), u8(W_ >> 8), u8(H_), u8(H_ >> 8),
      u8(frame_rate.num), u8(frame_rate.num >> 8), u8(frame_rate.den), u8(frame_rate.den >> 8),
    };
    put_u32(header + 12, frame_count);
    put_u32(header + 16, bytes);
    put_u32(header + 20, key_count);
    header[24] = audio.packet_ms;
    header[26] = audio.skip;
    header[27] = audio.skip >> 8;
    write(index_.data(), index_.size());
    ok_ &= fseek(file_, 0, SEEK_SET) == 0 && fwrite(header, 1, FILE_HDR, file_) == FILE_HDR;
    ok_ &= fclose(file_) == 0;
    return ok_ && bytes < 1ull << 32 && frame_count < 1 << 24;
  }

 private:
  void write(const u8* data, size_t size) {
    ok_ &= fwrite(data, 1, size, file_) == size;
    bytes += size;
  }

  // Number of audio packets whose time falls before frame `frame`
  int packets_before(int frame) const {
    if (!audio.packet_ms) return 0;
    const int64_t ms = int64_t(frame) * 1000 * frame_rate.den, packet = int64_t(audio.packet_ms) * frame_rate.num;
    return std::min<int64_t>((ms + packet - 1) / packet, audio.count());
  }

  // Group header and audio of frames [first, end)
  void begin_group(int first, int end) {
    u8 entry[8];
    put_u32(entry, first);
    put_u32(entry + 4, bytes);
    index_.insert(index_.end(), entry, entry + 8);
    key_count++;

    const int packet = packets_before(first), packet_end = packets_before(end);
    const size_t size = packet_end > packet ? audio.packets[packet_end] - audio.packets[packet] : 0;
    u8 header[GROUP_HDR] = {'G', 'R', 'P', 0xFF};
    put_u32(header + 4, first);
    put_u32(header + 8, packet);
    put_u32(header + 12, packet_end - packet);
    put_u32(header + 16, size);
    write(header, GROUP_HDR);
    if (size) write(&audio.data[audio.packets[packet]], size);
    audio_bytes += size;
    if (size > MAX_GROUP_AUDIO) {
      puts("audio of one group is too large: lower -k or the audio bitrate");
      ok_ = false;
    }
  }

  // Segments number slots internally. Map the slot each uses first to the slot whose display in the
  // previous segment ends earliest, so the decoder does not wait at the boundary.
  std::array<int, NREF> map_slots(const vector<EncodedFrame>& frames) const {
    vector<int> used, free;
    for (auto& frame : frames)
      if (std::find(used.begin(), used.end(), frame.store) == used.end()) used.push_back(frame.store);
    for (int i = 0; i < NREF; i++) {
      free.push_back(i);
      if (std::find(used.begin(), used.end(), i) == used.end()) used.push_back(i);
    }
    std::stable_sort(free.begin(), free.end(), [&](int a, int b) { return slot_display_[a] < slot_display_[b]; });
    std::array<int, NREF> slot;
    for (int i = 0; i < NREF; i++) slot[used[i]] = free[i];
    return slot;
  }

  FILE* file_ = nullptr;
  int W_ = 0, H_ = 0;
  bool ok_ = true;
  vector<u8> index_;
  double clock_ = 0;
  std::array<int, NREF> slot_display_;
};

static bool load_audio(Muxer& muxer) {
  if (opt.audio.empty() || muxer.audio.load(opt.audio)) return true;
  printf("%s: cannot read audio or not ELA\n", opt.audio.c_str());
  return false;
}

// If audio and video lengths differ, most likely the wrong file or wrong frame rate was given.
static void check_audio_length(const Muxer& muxer) {
  if (!muxer.audio.packet_ms) return;
  const double video = muxer.frame_count / frame_rate.fps(), audio = muxer.audio.count() * muxer.audio.packet_ms / 1e3;
  printf("audio %.2f s, video %.2f s, %.1f kbps audio\n", audio, video, muxer.audio_bytes * 8e-3 / video);
  if (fabs(audio - video) > 0.5) printf("WARNING: audio and video durations differ by %.2f s\n", audio - video);
}

// Join .elv files without re-encoding. Old ELV1 and ELV2 files are also converted to ELV3.
// Audio is given with -audio; with a single input and no -audio, the input's audio is kept.
static int join_files() {
  Muxer muxer;
  if (!load_audio(muxer)) return 1;
  int W = 0, H = 0;
  for (auto& path : opt.inputs) {
    vector<u8> data;
    read_file(path, data);
    if (data.size() > 4 && !memcmp(data.data(), "ELV2", 4)) data[3] = '3';  // only difference is the missing group headers
    const bool old = data.size() > 16 && !memcmp(data.data(), "ELV1", 4);
    FileHeader header;
    if (old) {
      const u8* b = data.data();
      header = {b[4] | b[5] << 8, b[6] | b[7] << 8, b[8] | b[9] << 8, b[10] | b[11] << 8,
                uint32_t(b[12] | b[13] << 8 | b[14] << 16)};
    } else if (data.size() < FILE_HDR || !read_file_header(data.data(), header)) {
      printf("%s: not an ELV file\n", path.c_str());
      return 1;
    }
    if (!W) {
      W = header.W;
      H = header.H;
      frame_rate.num = header.fps_num;
      frame_rate.den = header.fps_den;
      if (!muxer.open(opt.output, W, H)) {
        puts("cannot open output");
        return 1;
      }
    }
    if (header.W != W || header.H != H || header.fps_num != frame_rate.num || header.fps_den != frame_rate.den) {
      printf("%s: different size or frame rate\n", path.c_str());
      return 1;
    }
    const bool keep_audio = opt.audio.empty() && header.audio_packet_ms;
    if (keep_audio && opt.inputs.size() > 1) {
      puts("when joining files with audio, give the film's audio with -audio");
      return 1;
    }
    if (keep_audio) {
      muxer.audio.packet_ms = header.audio_packet_ms;
      muxer.audio.skip = header.audio_skip;
    }
    vector<EncodedFrame> frames;
    const size_t header_size = old ? 8 : HDR;
    size_t pos = old ? 16 : FILE_HDR;
    for (uint32_t i = 0; i < header.frames; i++) {
      const size_t frame_pos = skip_group_header(data.data() + pos, data.size() - pos) - data.data();
      if (keep_audio && frame_pos > pos) muxer.audio.add(data.data() + pos + GROUP_HDR, frame_pos - pos - GROUP_HDR);
      pos = frame_pos;
      const u8* b = data.data() + pos;
      const size_t size = pos + header_size <= data.size() ? b[0] | b[1] << 8 | b[2] << 16 : 0;
      if (pos + header_size + size > data.size() || (!i && (b[3] & 3) != FRAME_I)) {
        printf("%s: corrupt, frame %u\n", path.c_str(), i);
        return 1;
      }
      EncodedFrame frame;
      frame.type = b[3] & 3;
      frame.deblock = b[3] >> 2 & 7;
      frame.qp = b[4];
      frame.refs[0] = b[5] & 15;
      frame.refs[1] = b[5] >> 4;
      frame.store = b[6] & 15;
      frame.disp = old ? b[6] >> 4 | b[7] << 4 : b[7] | b[8] << 8 | b[9] << 16;
      frame.payload.assign(b + header_size, b + header_size + size);
      frames.push_back(std::move(frame));
      pos += header_size + size;
    }
    muxer.append(frames, header.frames);
  }
  if (!muxer.close()) {
    puts("cannot write output");
    return 1;
  }
  check_audio_length(muxer);
  printf("%zu files, %d frames, %d I frames, %.1f MB\n", opt.inputs.size(), muxer.frame_count, muxer.key_count,
         muxer.bytes / 1e6);
  return 0;
}

// ==== 9. Program =================================================================================

static void parse_options(int argc, char** argv) {
  for (int i = 1; i < argc; i++) {
    const std::string name = argv[i];
    auto value = [&] { return i + 1 < argc ? argv[++i] : "0"; };
    if (name == "-q")          opt.qp = atoi(value());
    else if (name == "-o")     opt.output = value();
    else if (name == "-audio")   opt.audio = value();
    else if (name == "-n")     opt.max_frames = atoi(value());
    else if (name == "-j")     opt.threads = atoi(value());
    else if (name == "-mu")    opt.cycle_weight = atof(value());
    else if (name == "-tick")  opt.tick_cycles = atof(value()) * 1e6;
    else if (name == "-min")   opt.min_psnr = atof(value());
    else if (name == "-scalar") { SIMD = false; cost_model = SCALAR; }
    else if (name == "-simd")  {}  // now the default
    else if (name == "-lb")    sscanf(value(), "%f,%f", &opt.lambda_b, &opt.lambda_b_nonref);
    else if (name == "-g")     opt.gop = std::max(1, atoi(value()));
    else if (name == "-k")     opt.key_interval = std::max(1, atoi(value()));
    else if (name == "-l")     opt.lambda_scale = atof(value());
    else if (name == "-ofs")
      sscanf(value(), "%d,%d,%d,%d", &opt.qp_offset_i, &opt.qp_offset_b1, &opt.qp_offset_b2,
             &opt.qp_offset_b3);
    else opt.inputs.push_back(name);
  }
}

// Y4M (YUV420) reader
class Y4mReader {
 public:
  int W = 0, H = 0;

  bool open(const std::string& path) {
    file_ = fopen(path.c_str(), "rb");
    char line[512];
    if (!file_ || !fgets(line, 512, file_) || strncmp(line, "YUV4MPEG2", 9)) {
      puts("input missing or not Y4M");
      return false;
    }
    for (char* p = strtok(line, " "); p; p = strtok(0, " ")) {
      if (*p == 'W') W = atoi(p + 1);
      if (*p == 'H') H = atoi(p + 1);
      if (*p == 'F') sscanf(p + 1, "%d:%d", &frame_rate.num, &frame_rate.den);
    }
    if (frame_rate.num <= 0 || frame_rate.den <= 0) frame_rate = FrameRate();
    if (frame_rate.num > 65535 || frame_rate.den > 65535) {
      puts("frame rate does not fit in the header");
      return false;
    }
    if (W <= 0 || H <= 0 || W > MAX_SIDE || H > MAX_SIDE || W % 16 || H % 16) {
      printf("%dx%d not supported: width and height must be multiples of 16 and at most %d\n", W, H, MAX_SIDE);
      return false;
    }
    return true;
  }

  PicturePtr next() {
    char line[512];
    if (!fgets(line, 512, file_)) return nullptr;
    auto picture = std::make_shared<Picture>();
    picture->alloc(W, H);
    const size_t bytes = size_t(W) * H * 3 / 2;
    if (fread(picture->pixels.data(), 1, bytes, file_) != bytes) return nullptr;
    picture->build_low_res();
    return picture;
  }

 private:
  FILE* file_ = nullptr;
};

// Scene cut: when the motion-compensated difference at 1/4 resolution approaches the frame's own detail.
static bool is_scene_cut(const Picture& previous_picture, const Picture& picture) {
  const int w = picture.W / 4, h = picture.H / 4;
  const auto &current = picture.low, &previous = previous_picture.low;
  double temporal = 0, spatial = 0;
  for (int y = 0; y + 8 <= h; y += 8)
    for (int x = 0; x + 8 <= w; x += 8) {
      const u8* block = &current[y * w + x];
      int best = 1 << 30;
      for (int dy = -6; dy <= 6; dy++)
        for (int dx = -6; dx <= 6; dx++) {
          if (x + dx < 0 || y + dy < 0 || x + dx + 8 > w || y + dy + 8 > h) continue;
          best = std::min(best, sad(block, w, &previous[(y + dy) * w + x + dx], w, 8, 8));
        }
      int mean = 0;
      for (int j = 0; j < 8; j++)
        for (int i = 0; i < 8; i++) mean += block[j * w + i];
      mean /= 64;
      int activity = 0;
      for (int j = 0; j < 8; j++)
        for (int i = 0; i < 8; i++) activity += abs(block[j * w + i] - mean);
      temporal += best;
      spatial += std::min(activity, 64 * 30);
    }
  return temporal > spatial * 0.8 && temporal > w * h * 4;
}

struct Totals {
  double sse[3] = {0}, cycles = 0, max_cycles = 0;
  int count[4] = {0};
  double type_bytes[4] = {0}, type_cycles[4] = {0};

  void add(const EncodedFrame& frame) {
    const double bytes = HDR + frame.payload.size();
    for (int p = 0; p < 3; p++) sse[p] += frame.sse[p];
    cycles += frame.cycles;
    max_cycles = std::max(max_cycles, frame.cycles);
    count[frame.type]++;
    type_bytes[frame.type] += bytes;
    type_cycles[frame.type] += frame.cycles;
  }
};

// Distributes segments to threads, writes finished ones to the file in order.
class ParallelEncoder {
 public:
  RateStats stats;
  Totals totals;

  ParallelEncoder(int W, int H, Muxer& muxer) : W_(W), H_(H), muxer_(muxer) {
    // References held by one job: ~14 frames x 16 quarter-pel planes
    const double memory = double(sysconf(_SC_PHYS_PAGES)) * sysconf(_SC_PAGESIZE);
    const double worker_bytes = 14. * 16 * (W + 2 * Picture::PAD) * (H + 2 * Picture::PAD);
    const int cores = std::max(1u, std::thread::hardware_concurrency());
    int threads = opt.threads > 0 ? opt.threads : cores;
    threads = std::max(1, std::min(threads, int(memory * 0.3 / worker_bytes)));
    max_frames_ = std::max(1., memory * 0.2 / (W * H * 1.6));
    for (int i = 0; i < threads; i++) workers_.emplace_back([this] { work(); });
  }

  // Blocks until there is room if pending jobs are filling memory.
  void submit(vector<PicturePtr> frames, vector<char> key) {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait(lock, [&] { return !frames_held_ || frames_held_ + int(frames.size()) <= max_frames_; });
    frames_held_ += frames.size();
    queue_[submitted_++] = {std::move(frames), std::move(key)};
    changed_.notify_all();
  }

  void finish() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
    }
    changed_.notify_all();
    for (auto& worker : workers_) worker.join();
  }

 private:
  struct Job {
    vector<PicturePtr> frames;
    vector<char> key;
  };
  struct Result {
    vector<EncodedFrame> frames;
    int count;
  };

  void work() {
    std::unique_lock<std::mutex> lock(mutex_);
    for (;;) {
      changed_.wait(lock, [&] { return closed_ || !queue_.empty(); });
      if (queue_.empty()) return;
      const int number = queue_.begin()->first;
      Job job = std::move(queue_.begin()->second);
      queue_.erase(queue_.begin());
      lock.unlock();

      EncoderState state;
      RateStats job_stats;
      CoarseMotion coarse;
      state.source = &job.frames;
      state.coarse = &coarse;
      state.qp = opt.qp;
      state.codec.W = W_;
      state.codec.H = H_;
      state.codec.mbw = W_ / 16;
      state.codec.mbh = H_ / 16;
      encode_segment(state, job.key, job_stats);

      lock.lock();
      stats.add(job_stats);
      const int count = job.frames.size();
      frames_held_ -= count;
      frames_done_ += count;
      results_[number] = {std::move(state.out), count};
      for (auto it = results_.begin(); it != results_.end() && it->first == written_; it = results_.erase(it)) {
        for (auto& frame : it->second.frames) totals.add(frame);
        muxer_.append(it->second.frames, it->second.count);
        written_++;
      }
      const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_).count();
      if (isatty(2)) fprintf(stderr, "\r%d frames, %.1f frames/s ", frames_done_, frames_done_ / seconds);
      changed_.notify_all();
    }
  }

  const int W_, H_;
  Muxer& muxer_;
  int max_frames_;
  std::mutex mutex_;
  std::condition_variable changed_;
  std::map<int, Job> queue_;
  std::map<int, Result> results_;
  int submitted_ = 0, written_ = 0, frames_held_ = 0, frames_done_ = 0;
  bool closed_ = false;
  vector<std::thread> workers_;
  const std::chrono::steady_clock::time_point start_ = std::chrono::steady_clock::now();
};

static double psnr(double squared_error, double samples) {
  return 10 * log10(255. * 255 * samples / std::max(squared_error, 1.));
}

static void print_stats(const Muxer& muxer, const ParallelEncoder& encoder, int W, int H) {
  const RateStats& stats = encoder.stats;
  const Totals& t = encoder.totals;
  const int frames = muxer.frame_count;
  const double samples = double(frames) * W * H;
  printf("[retries %d, late groups %d, below-threshold groups %d, late frames %d] ", stats.retries, stats.late_groups,
         stats.low_quality_groups, muxer.late_frames);
  printf("%s q%d kbps %.1f Y %.2f U %.2f V %.2f YUV %.2f | Mcyc/f %.2f max %.2f | I%d P%d B%d b%d\n",
         opt.inputs[0].c_str(), opt.qp, (muxer.bytes - muxer.audio_bytes) * 8 * frame_rate.fps() / frames / 1000,
         psnr(t.sse[0], samples), psnr(t.sse[1], samples / 4), psnr(t.sse[2], samples / 4),
         psnr(t.sse[0] + t.sse[1] + t.sse[2], samples * 1.5), t.cycles / frames / 1e6, t.max_cycles / 1e6,
         t.count[0], t.count[1], t.count[2], t.count[3]);
  for (int i = 0; i < 4; i++)
    if (t.count[i])
      printf("   type%d: %.0f B/frame  %.2f Mcyc\n", i, t.type_bytes[i] / t.count[i], t.type_cycles[i] / t.count[i] / 1e6);
}

static bool is_elv(const std::string& path) {
  char magic[4] = {0};
  const size_t dot = path.rfind('.');
  if (dot == std::string::npos || strcasecmp(path.c_str() + dot, ".elv")) return false;
  FILE* f = fopen(path.c_str(), "rb");
  if (!f) return false;
  const bool ok = fread(magic, 1, 4, f) == 4 && !memcmp(magic, "ELV", 3);
  fclose(f);
  return ok;
}

int main(int argc, char** argv) {
  parse_options(argc, argv);
  if (opt.inputs.empty()) {
    puts("elvenc input.y4m [-q 26] [-min dB] [-j threads] [-audio audio.ela] -o output.elv     encode (/dev/stdin works)\n"
         "elvenc 1.elv 2.elv ... [-audio audio.ela] -o output.elv                              join without re-encoding");
    return 1;
  }
  if (is_elv(opt.inputs[0])) return join_files();

  init_tables();
  Y4mReader reader;
  if (!reader.open(opt.inputs[0])) return 1;
  if (!opt.tick_cycles) opt.tick_cycles = 0.90 * 240e6 / frame_rate.fps();
  Muxer muxer;
  if (!load_audio(muxer)) return 1;
  if (!muxer.open(opt.output, reader.W, reader.H)) {
    puts("cannot open output");
    return 1;
  }
  ParallelEncoder encoder(reader.W, reader.H, muxer);

  // Split into segments at I frames. Very short segments make the decoder queue harder to control.
  const int min_segment = 96;
  vector<PicturePtr> frames;
  vector<char> key;
  PicturePtr previous;
  int since_key = 0;
  for (int t = 0; t < opt.max_frames; t++) {
    PicturePtr picture = reader.next();
    if (!picture) break;
    const bool is_key = !previous || since_key + 1 >= opt.key_interval ||
                        (since_key + 1 >= opt.min_key_interval && is_scene_cut(*previous, *picture));
    since_key = is_key ? 0 : since_key + 1;
    if (is_key && (int)frames.size() >= min_segment) {
      encoder.submit(std::move(frames), std::move(key));
      frames.clear();
      key.clear();
    }
    frames.push_back(picture);
    key.push_back(is_key);
    previous = picture;
  }
  if (!frames.empty()) encoder.submit(std::move(frames), std::move(key));
  encoder.finish();
  if (!muxer.frame_count) {
    puts("no frames in input");
    return 1;
  }
  if (!muxer.close()) {
    puts("cannot write output");
    return 1;
  }
  check_audio_length(muxer);
  print_stats(muxer, encoder, reader.W, reader.H);
}
