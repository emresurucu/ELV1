// ELV decoder. Uses no dynamic memory, floating point, division or libc.
//
//   Work   : working memory; must be in INTERNAL SRAM (this is where the speed comes from)
//   slot[] : NREF frame buffers, each slot_bytes(W, H) bytes, SLOT_ALIGN aligned, PSRAM
//
// Usage:
//   decoder.init(&work, W, H, slots);
//   data = skip_group_header(data, bytes_left);
//   FrameInfo f = decoder.decode(data, bytes_left);   // pixels: slots[f.store]
//   data += HDR + f.size;
//
// Build options:
//   ELV_PIE       : use the ESP32-S3 SIMD kernels (elv_pie.S)
//   ELV_ROW_WORKER: work with two windows; filtering and writing decoded rows can go to the other core
#pragma once
#include <stddef.h>

#include "elv.h"

#define ELV_AI_M inline __attribute__((always_inline))  // ELV_AI for member functions

// Profiling hook (test only): ELV_T(k) reports that time from here on is charged to k.
#ifndef ELV_T
#define ELV_T(k)
#endif

namespace elv {

enum ProfileStage {
  STAGE_OTHER = 0,
  STAGE_COEFS = 1,
  STAGE_IDCT = 2,
  STAGE_MOTION = 3,
  STAGE_INTRA = 4,
  STAGE_DEBLOCK = 5,
  STAGE_OUTPUT = 6,
};

#ifdef ELV_ROW_WORKER
#define ELV_NWIN 2
#else
#define ELV_NWIN 1
#endif

// The last work on decoded MB rows (Decoder::finish_row: filtering and writing to the frame slot)
// can be done by a task on another core. Rows must be finished in the order they are posted.
struct RowWorker {
  void* ctx;
  void (*post)(void* ctx, int row);  // row is ready; returns immediately
  void (*wait)(void* ctx, int row);  // wait until `row` is done
  // Optional: finish_row() does not copy to the slot itself, it calls this for each plane (DMA). Before
  // wait() returns, the copy must be done and the cache lines of dst invalidated.
  void (*write)(void* ctx, void* dst, const void* src, uint32_t n);
};

// ---- Range decoder ------------------------------------------------------------------------------

struct RangeDecoder {
  uint32_t range, code;
  const uint8_t* pos;
  const uint8_t* end;

  void init(const uint8_t* data, uint32_t size) {
    pos = data;
    end = data + size;
    range = 0xffffffffu;
    code = 0;
    for (int i = 0; i < 5; i++) code = (code << 8) | next_byte();
  }

  // Returns 0 when data is exhausted: a corrupt stream cannot cause out-of-buffer reads.
  ELV_AI_M uint32_t next_byte() { return pos < end ? *pos++ : 0; }

  ELV_AI_M void normalize() {
    while (ELV_UNLIKELY(range < (1u << 24))) {
      range <<= 8;
      code = (code << 8) | next_byte();
    }
  }

  // Context coded bit
  ELV_AI_M int bit(BitModel& model) {
    uint32_t bound = (range >> 12) * prob_zero12(model);
    int value;
    if (code < bound) {
      range = bound;
      adapt_to_zero(model);
      value = 0;
    } else {
      code -= bound;
      range -= bound;
      adapt_to_one(model);
      value = 1;
    }
    normalize();
    return value;
  }

  // Equiprobable bit
  ELV_AI_M int bypass() {
    range >>= 1;
    int value = code >= range;
    if (value) code -= range;
    normalize();
    return value;
  }
};

// ---- Working memory -----------------------------------------------------------------------------

struct Work {
  RangeDecoder rc;
  Contexts contexts[3];  // I, P, B (non-reference B shares with B)
  int W, H, mbw, mbh;

  // Neighbor MB state: *_left is to the left, *_top[mb] above
  uint8_t skip_left, skip_top[MAXW / 16 + 1];
  uint8_t intra_left, intra_top[MAXW / 16 + 1];
  uint8_t mode_left[4] ELV_ALIGN16, mode_top[MAXW / 4] ELV_ALIGN16;  // intra mode per 4x4
  uint8_t block32[MAXW / 32 + 1];  // Block32 of each pair of MB columns, in this pair of MB rows

  // Unfiltered last row of the MB row above (Y, U, V). It starts at TOP_START, so that SIMD can copy it; the
  // pixels just before and after are read too, by blocks at the frame edges.
  static constexpr int TOP_START = 16;
  uint8_t top_rows[3][TOP_START + MAXW + 16] ELV_ALIGN16;

  // What one MB row and its filter need. Above the pixels, 8 luma (4 chroma) rows of the previous
  // row whose filtering is not finished yet are carried. With ELV_ROW_WORKER the next row is
  // decoded in one window while the other is being finished.
  struct Window {
    uint32_t Y[(8 + 16) * MAXW / 4] ELV_ALIGN16;
    uint32_t U[(4 + 8) * MAXW / 8] ELV_ALIGN16;
    uint32_t V[(4 + 8) * MAXW / 8] ELV_ALIGN16;
    // Motion info of 8x8 blocks: [0] bottom half of the MB row above, [1..2] this row.
    // There is one padding column on the left and right.
    MotionInfo mi[3][MAXW / 8 + 2];
    uint8_t uniform[2 * (MAXW / 16)];  // see deblock_row(); second half is the row above
  } windows[ELV_NWIN];

  Scratch scratch;
  int32_t coef[256];              // stays all zero between blocks (idct_add clears it)
  uint8_t levels[18 * 18 + 4] ELV_ALIGN16;  // clipped levels for context selection, with a zero border;
                                            // all zero between blocks
  Edge edge;
};

// File: header (FILE_HDR bytes), groups, index.
//   0-3 "ELV4" ("ELV3": the same without 32x32 blocks) | 4 width | 6 height | 8 frame rate numerator | 10 denominator (all 16 bit)
//   12 frame count | 16 index offset in the file | 20 number of I frames in the index (all 32 bit)
//   24 audio packet duration, ms (0 = no audio) | 26 samples to drop from the start of decoded audio (16 bit) | 28-31 zero
// Each group starts with an I frame and decodes on its own: group header, audio of that span, frames.
// The index has two 32-bit numbers per group: display index of its first frame and its file offset.
// All numbers are little-endian.
struct FileHeader {
  int W, H, fps_num, fps_den;
  uint32_t frames, index_offset, key_count;
  int audio_packet_ms, audio_skip;
};

ELV_AI uint32_t read_u32(const uint8_t* b) { return b[0] | b[1] << 8 | b[2] << 16 | (uint32_t)b[3] << 24; }

static inline bool read_file_header(const uint8_t* b, FileHeader& h) {
  h.W = b[4] | b[5] << 8;
  h.H = b[6] | b[7] << 8;
  h.fps_num = b[8] | b[9] << 8;
  h.fps_den = b[10] | b[11] << 8;
  h.frames = read_u32(b + 12);
  h.index_offset = read_u32(b + 16);
  h.key_count = read_u32(b + 20);
  h.audio_packet_ms = b[24] | b[25] << 8;
  h.audio_skip = b[26] | b[27] << 8;
  return b[0] == 'E' && b[1] == 'L' && b[2] == 'V' && (b[3] == '3' || b[3] == '4') && h.W > 0 && h.W <= MAXW && h.W % 16 == 0 &&
         h.H > 0 && h.H <= MAX_SIDE && h.H % 16 == 0 && h.fps_num && h.fps_den;
}

// Group header (GROUP_HDR bytes); its 3rd byte cannot be 0xFF in a frame header, which tells them apart.
//   0-3 "GRP" 0xFF | 4 display index of the first frame | 8 number of the first audio packet
//   12 audio packet count | 16 audio length, bytes (all 32 bit)
// Audio is back-to-back packets: 16-bit length, data. Packet n belongs to time n * audio_packet_ms of the
// movie; a group carries the packets whose time falls within the duration of its frames.
struct GroupHeader {
  uint32_t first_frame, first_packet, packet_count, audio_bytes;
};

ELV_AI bool is_group(const uint8_t* b) { return b[0] == 'G' && b[1] == 'R' && b[2] == 'P' && b[3] == 0xFF; }

static inline bool read_group_header(const uint8_t* b, GroupHeader& g) {
  g.first_frame = read_u32(b + 4);
  g.first_packet = read_u32(b + 8);
  g.packet_count = read_u32(b + 12);
  g.audio_bytes = read_u32(b + 16);
  return is_group(b) && g.audio_bytes <= MAX_GROUP_AUDIO;
}

// If data is at the start of a group, move to its first frame (skip audio); otherwise stay.
static inline const uint8_t* skip_group_header(const uint8_t* data, uint32_t available = 0xffffffffu) {
  GroupHeader g;
  if (available < GROUP_HDR || !read_group_header(data, g) || g.audio_bytes > available - GROUP_HDR) return data;
  return data + GROUP_HDR + g.audio_bytes;
}

// ok = false: bad header, frame not decoded
struct FrameInfo {
  int type;   // FrameType
  int qp;
  int store;  // slot the frame was written to
  int disp;   // display index from the start of the file (24 bit)
  int db;     // deblocking filter strength
  bool has_block32;  // MBs may be joined to 32x32 blocks
  uint32_t size;  // bytes excluding the header
  bool ok;
};

// ---- Syntax elements ----------------------------------------------------------------------------

// Scan position of the last nonzero coefficient
ELV_AI int read_last_position(RangeDecoder& rc, Contexts& c, int cls, int log2n) {
  int exponent = 0;
  const int max_exponent = 2 * log2n;
  while (exponent < max_exponent && rc.bit(c.last_exponent[cls][exponent])) exponent++;
  if (exponent == 0) return 0;
  if (exponent == 1) return 1;
  int position = 2 | rc.bit(c.last_top_bit[cls][exponent]);
  for (int i = exponent - 2; i > 0; i--) position = position * 2 + rc.bypass();
  return position;
}

// Absolute value of a coefficient known to be nonzero
ELV_AI int read_level(RangeDecoder& rc, Contexts& c, int cls, int scan_index, int sum) {
  const int pos_class = position_class(scan_index), sum_class = SUM_CLASS[sum];
  if (!rc.bit(c.greater1[cls][pos_class][sum_class])) return 1;
  if (!rc.bit(c.greater2[cls][pos_class][sum_class])) return 2;
  int exponent = RICE_START[sum], level = 3;
  while (exponent < 20 && rc.bypass()) {
    level += 1 << exponent;
    exponent++;
  }
  while (exponent--) level += rc.bypass() << exponent;
  return level;
}

// Read the block's coefficients into work.coef, scaled.
// max_x, max_y: largest column and row of nonzero coefficients, magnitude: sum of their absolute values
ELV_AI void read_coefs(Work& work, Contexts& c, int cls, int log2n, const uint8_t* scan,
                                int qstep, int& max_x, int& max_y, int& magnitude) {
  RangeDecoder rc = work.rc;  // local copy: keeps the fields in registers
  const int last = read_last_position(rc, c, cls, log2n);

  const int n = 1 << log2n, stride = n + 2;
  uint8_t* levels = work.levels;
  int32_t* coef = work.coef;
  max_x = max_y = magnitude = 0;
  bool first = true;  // the last coefficient is already known to be nonzero
  for (int i = last; i >= 0; i--) {
    const int position = scan[i], x = position & (n - 1), y = position >> log2n;
    uint8_t* a = levels + y * stride + x;
    const int sum = neighbor_sum(a, stride);
    if (!first && !rc.bit(c.significant[cls][DIAGONAL_CLASS[x + y]][SUM_CLASS[sum]])) continue;
    first = false;

    int level = read_level(rc, c, cls, i, sum);
    *a = level > MAX_CONTEXT_LEVEL ? MAX_CONTEXT_LEVEL : level;
    if (ELV_UNLIKELY(level > 8191)) level = 8191;  // prevents overflow on a corrupt stream
    int value = level * qstep;
    magnitude += value;
    if (rc.bypass()) value = -value;
    coef[position] = value;
    if (x > max_x) max_x = x;
    if (y > max_y) max_y = y;
  }
  // Coefficients cluster in the corner, so this is far less than the whole array.
  PixelWord* clear = (PixelWord*)levels;
  for (int i = (max_y * stride + max_x) >> 2; i >= 0; i--) *clear++ = 0;
  work.rc = rc;
}

// Read one transform block and add it to dst
template <int Log2N>
ELV_STAGE void decode_residual(Work& work, Contexts& c, int cls, int qstep, uint8_t* dst,
                                     int stride) {
  int max_x, max_y, magnitude;
  ELV_T(STAGE_COEFS);
  read_coefs(work, c, cls, Log2N, Log2N == 2 ? SCAN4 : Log2N == 3 ? SCAN8 : SCAN16, qstep, max_x,
             max_y, magnitude);
  ELV_T(STAGE_IDCT);
  idct_add<(1 << Log2N)>(work.coef, max_x, max_y, magnitude, dst, stride);
  ELV_T(STAGE_OTHER);
}

// `bits`-bit symbol; each node has its own context
ELV_AI int read_tree(RangeDecoder& rc, BitModel* tree, int bits) {
  int node = 1;
  for (int i = 0; i < bits; i++) node = node * 2 + rc.bit(tree[node]);
  return node - (1 << bits);
}

// Luma intra mode; the modes of the left and top neighbors are the preferred candidates.
ELV_FAST static int read_intra_mode(RangeDecoder& rc, Contexts& c, int left, int top) {
  if (top == left) top = left == MODE_DC ? MODE_PLANAR : MODE_DC;
  if (rc.bit(c.mode_predicted[0])) return rc.bit(c.mode_predicted[1]) ? top : left;
  int mode = read_tree(rc, c.mode_tree, 4);
  return mode < NMODE ? mode : MODE_DC;
}

// One component of the vector difference (axis: 0 = x, 1 = y); |diff| in [2^e, 2^(e+1))
ELV_FAST static int read_mvd(RangeDecoder& rc, Contexts& c, int axis) {
  if (!rc.bit(c.mvd_nonzero[axis])) return 0;
  int exponent = 0;
  while (exponent < 12 && rc.bit(c.mvd_exponent[axis][exponent])) exponent++;
  int magnitude = 1;
  if (exponent) {
    magnitude = 2 | rc.bit(c.mvd_top_bit[axis][exponent]);
    for (int i = 1; i < exponent; i++) magnitude = magnitude * 2 + rc.bypass();
  }
  return rc.bypass() ? -magnitude : magnitude;
}

// Reference and vectors of one part; m: top left 8x8 of the block, (bx, by, bw): the part, in 8x8 units
ELV_AI MotionInfo read_part_motion(RangeDecoder& rc, Contexts& c, const MotionInfo* m, int stride, int bx, int by,
                                   int bw, int frame_type) {
  const int ref_context = frame_type == FRAME_P ? 0 : 1;
  MotionInfo info;
  info.residual = RESIDUAL_NONE;
  info.ref = rc.bit(c.ref_list[ref_context][0]) ? 1 + rc.bit(c.ref_list[ref_context][1]) : 0;
  info.mv[0][0] = info.mv[0][1] = info.mv[1][0] = info.mv[1][1] = 0;
  for (int l = first_list(info); l <= last_list(info); l++) {
    int pred_x, pred_y;
    mv_pred(m, stride, bx, by, bw, l, pred_x, pred_y);
    info.mv[l][0] = pred_x + read_mvd(rc, c, 0);
    info.mv[l][1] = pred_y + read_mvd(rc, c, 1);
  }
  return info;
}

// Read the partitioning, references and vectors of a non-merge MB.
ELV_AI void read_motion(Work& work, Contexts& c, MotionInfo* m, int stride, int frame_type) {
  RangeDecoder& rc = work.rc;
  int partition = 0;
  if (rc.bit(c.partition[0])) partition = rc.bit(c.partition[1]) ? 3 : 1 + rc.bit(c.partition[2]);

  for (int part = 0; part < PART_COUNT[partition]; part++) {
    const int bx = PART_X[partition][part], by = PART_Y[partition][part];
    const int bw = PART_W[partition], bh = PART_H[partition];
    const MotionInfo info = read_part_motion(rc, c, m, stride, bx, by, bw, frame_type);
    for (int y = 0; y < bh; y++)
      for (int x = 0; x < bw; x++) m[(by + y) * stride + bx + x] = info;
  }
}

// ---- Macroblock decoding ------------------------------------------------------------------------

// Constant for the whole frame
struct FrameState {
  Work& work;
  RangeDecoder& rc;
  Contexts& c;
  const RefPic* refs;
  int type, qstep;
  int W, H, mbw;
  int mi_stride;
  int y_stride, c_stride;  // bytes
  uint8_t* uniform;        // Window::uniform

  // Skipped MBs with the same motion next to each other, not predicted yet
  struct {
    MotionInfo motion;
    int mx, count;
  } run;
};

struct Macroblock {
  int mx, my;
  MotionInfo* mi;        // top left 8x8
  uint8_t *y, *u, *v;    // pixels in the window
  bool has_left, has_top, has_top_right;
  bool skip, intra;
  int tx;                // 0 = 16x16, 1 = 8x8, 2 = 4x4
};

ELV_AI void predict_inter_block(FrameState& fs, Macroblock& mb, const MotionInfo& motion, int x,
                                int y, int w, int h) {
  const int S = fs.y_stride, C = fs.c_stride;
  predict_part(fs.refs, fs.W, fs.H, motion, mb.mx * 16 + x, mb.my * 16 + y, w, h,
               (PixelWord*)(mb.y + y * S + x), S / 4, (PixelWord*)(mb.u + y / 2 * C + x / 2),
               (PixelWord*)(mb.v + y / 2 * C + x / 2), C / 4, fs.work.scratch);
}

// Predict the pending run. mb: any MB of the row
ELV_AI void finish_run(FrameState& fs, const Macroblock& mb) {
  if (!fs.run.count) return;
  const int back = mb.mx - fs.run.mx;
  ELV_T(STAGE_MOTION);
  predict_run(fs.refs, fs.W, fs.H, fs.run.motion, fs.run.mx * 16, mb.my * 16, fs.run.count, mb.y - back * 16,
              fs.y_stride, mb.u - back * 8, mb.v - back * 8, fs.c_stride, fs.work.scratch);
  ELV_T(STAGE_OTHER);
  fs.run.count = 0;
}

// Motion of a skip or merge MB: an index into the candidate list
ELV_AI MotionInfo read_merge(FrameState& fs, const Macroblock& mb) {
  int index = 0;
  while (index < 3 && fs.rc.bit(fs.c.merge_index[index])) index++;
  MotionInfo candidates[4];
  merge_list(mb.mi, fs.mi_stride, fs.type != FRAME_P, candidates, index);
  return candidates[index];
}

// Note the motion of `count` MBs starting at mb; finish_run() predicts them together with their neighbors.
ELV_AI void add_to_run(FrameState& fs, const Macroblock& mb, const MotionInfo& motion, int count) {
  if (fs.run.count && same_motion(fs.run.motion, motion)) {
    fs.uniform[mb.mx] = 2;
  } else {
    finish_run(fs, mb);
    fs.uniform[mb.mx] = 1;
    fs.run.motion = motion;
    fs.run.mx = mb.mx;
  }
  fs.run.count += count;
}

// Skipped MB: only note the motion; finish_run() predicts it together with its neighbors.
ELV_AI void decode_skip(FrameState& fs, Macroblock& mb) {
  MotionInfo* m = mb.mi;
  const MotionInfo motion = read_merge(fs, mb);
  m[0] = m[1] = m[fs.mi_stride] = m[fs.mi_stride + 1] = motion;
  add_to_run(fs, mb, motion, 1);
}

// Other inter MBs: read the motion and write the prediction into the window.
ELV_STAGE void decode_inter_prediction(FrameState& fs, Macroblock& mb) {
  MotionInfo* m = mb.mi;
  const int ms = fs.mi_stride;

  bool whole = true;  // do all four 8x8s carry the same motion
  if (fs.rc.bit(fs.c.merge)) {
    m[0] = m[1] = m[ms] = m[ms + 1] = read_merge(fs, mb);
  } else {
    read_motion(fs.work, fs.c, m, ms, fs.type);
    whole = same_motion(m[0], m[1]) && same_motion(m[0], m[ms]) && same_motion(m[0], m[ms + 1]);
  }
  fs.uniform[mb.mx] = whole;

  // Merge blocks with the same motion for prediction: a large block is cheaper.
  ELV_T(STAGE_MOTION);
  if (whole) {
    predict_run(fs.refs, fs.W, fs.H, m[0], mb.mx * 16, mb.my * 16, 1, mb.y, fs.y_stride, mb.u, mb.v, fs.c_stride,
                fs.work.scratch);
  } else {
    for (int by = 0; by < 2; by++) {
      const MotionInfo* row = m + by * ms;
      if (same_motion(row[0], row[1])) {
        predict_inter_block(fs, mb, row[0], 0, by * 8, 16, 8);
      } else {
        for (int bx = 0; bx < 2; bx++) predict_inter_block(fs, mb, row[bx], bx * 8, by * 8, 8, 8);
      }
    }
  }
  ELV_T(STAGE_OTHER);
}

// Read the intra mode and predict the luma block. (bx, by): 4x4 position in the MB, n4: size in 4x4 units
ELV_STAGE void decode_intra_luma(FrameState& fs, Macroblock& mb, int bx, int by, int n4, int log2n) {
  Work& work = fs.work;
  uint8_t* mode_left = work.mode_left + by;
  uint8_t* mode_top = work.mode_top + mb.mx * 4 + bx;
  const int mode = read_intra_mode(fs.rc, fs.c, mode_left[0], mode_top[0]);
  for (int i = 0; i < n4; i++) mode_left[i] = mode_top[i] = mode;

  ELV_T(STAGE_INTRA);
  uint8_t* dst = mb.y + by * 4 * fs.y_stride + bx * 4;
  // The row above the MB is already filtered, so the unfiltered row saved there is used.
  const uint8_t* above = by ? dst - fs.y_stride : work.top_rows[0] + Work::TOP_START + mb.mx * 16 + bx * 4;
  const bool has_top = mb.has_top || by;
  load_edge(work.edge, above, dst, fs.y_stride, n4 * 4, has_top, mb.has_left || bx,
            has_top && has_top_right(bx, by, n4, mb.has_top_right));
  intra_predict(work.edge, mode, n4 * 4, log2n, dst, fs.y_stride);
  ELV_T(STAGE_OTHER);
}

// Luma prediction (if intra) and residual. Returns: one "has residual" bit per 8x8.
ELV_STAGE int decode_luma(FrameState& fs, Macroblock& mb) {
  Work& work = fs.work;
  RangeDecoder& rc = fs.rc;
  Contexts& c = fs.c;
  const int S = fs.y_stride;

  if (mb.tx == 0) {
    if (mb.intra) decode_intra_luma(fs, mb, 0, 0, 4, 4);
    if (!rc.bit(c.cbf_luma[0])) return 0;
    decode_residual<4>(work, c, CLASS_LUMA16, fs.qstep, mb.y, S);
    return 15;
  }

  int coded = 0;
  for (int b = 0; b < 4; b++) {
    const int bx = (b & 1) * 2, by = b & 2;
    if (mb.tx == 1) {
      if (mb.intra) decode_intra_luma(fs, mb, bx, by, 2, 3);
      if (rc.bit(c.cbf_luma[1])) {
        decode_residual<3>(work, c, CLASS_LUMA8, fs.qstep, mb.y + by * 4 * S + bx * 4, S);
        coded |= 1 << b;
      }
    } else {
      const bool any = rc.bit(c.cbf_luma[2]);  // at least one of the four 4x4s is coded
      if (any) coded |= 1 << b;
      for (int k = 0; k < 4; k++) {
        const int x4 = bx + (k & 1), y4 = by + (k >> 1);
        if (mb.intra) decode_intra_luma(fs, mb, x4, y4, 1, 2);
        if (any && rc.bit(c.cbf_luma[3]))
          decode_residual<2>(work, c, CLASS_LUMA4, fs.qstep, mb.y + y4 * 4 * S + x4 * 4, S);
      }
    }
  }
  return coded;
}

ELV_STAGE void decode_chroma(FrameState& fs, Macroblock& mb, bool luma_coded) {
  Work& work = fs.work;
  RangeDecoder& rc = fs.rc;
  Contexts& c = fs.c;
  const int C = fs.c_stride;

  int mode = 0;
  if (mb.intra)  // unless sent explicitly, the luma mode of the MB's top right corner
    mode = rc.bit(c.chroma_mode_explicit) ? read_tree(rc, c.chroma_mode_tree, 2) : work.mode_left[0];

  int coded_before = luma_coded ? 1 : 0;
  for (int plane = 0; plane < 2; plane++) {
    uint8_t* dst = plane ? mb.v : mb.u;
    if (mb.intra) {
      ELV_T(STAGE_INTRA);
      const uint8_t* above = work.top_rows[1 + plane] + Work::TOP_START + mb.mx * 8;
      load_edge(work.edge, above, dst, C, 8, mb.has_top, mb.has_left, mb.has_top_right);
      intra_predict(work.edge, mode, 8, 3, dst, C);
      ELV_T(STAGE_OTHER);
    }
    const int coded = rc.bit(c.cbf_chroma[plane][coded_before]);
    if (coded) decode_residual<3>(work, c, CLASS_CHROMA, fs.qstep, dst, C);
    coded_before = plane ? 0 : coded_before + coded;
  }
}

// Transform size, intra modes and residual, added to the prediction
ELV_AI void decode_transforms(FrameState& fs, Macroblock& mb) {
  RangeDecoder& rc = fs.rc;
  Contexts& c = fs.c;
  mb.tx = rc.bit(c.tx_size[mb.intra][0]) ? 1 + rc.bit(c.tx_size[mb.intra][1]) : 0;
  const int coded = decode_luma(fs, mb);  // one bit per 8x8
  decode_chroma(fs, mb, coded != 0);
  if (coded) fs.uniform[mb.mx] = 0;
  for (int i = 0; i < 4; i++) {
    mb.mi[(i >> 1) * fs.mi_stride + (i & 1)].residual =
        (coded >> i & 1) ? (mb.tx == 0 ? RESIDUAL_TX16 : RESIDUAL_CODED) : RESIDUAL_NONE;
  }
}

// MB with a residual (which may still turn out empty)
ELV_STAGE void decode_coded_macroblock(FrameState& fs, Macroblock& mb) {
  const int ms = fs.mi_stride;
  if (!mb.intra) {
    decode_inter_prediction(fs, mb);
  } else {
    for (int i = 0; i < 4; i++) mb.mi[(i >> 1) * ms + (i & 1)].ref = REF_INTRA;
  }
  decode_transforms(fs, mb);
}

// Residual of the two MBs of a 32x32 block in this MB row; mb: the left one. Their prediction is pending in the run.
ELV_STAGE void decode_block32_residual(FrameState& fs, Macroblock mb) {
  Work& work = fs.work;
  bool left_coded = false;
  mb.intra = false;
  for (int i = 0; i < 2; i++) {
    const bool coded = fs.rc.bit(fs.c.block32_residual[work.skip_left + work.skip_top[mb.mx]]);
    work.skip_left = work.skip_top[mb.mx] = !coded;
    if (left_coded) fs.uniform[mb.mx] = 1;
    if (coded) {
      finish_run(fs, mb);
      decode_transforms(fs, mb);
    }
    left_coded = coded;
    mb.mx++;
    mb.mi += 2;
    mb.y += 16;
    mb.u += 8;
    mb.v += 8;
  }
}

// Kind of the 32x32 block whose upper left MB is mb, and in m[0] its motion. Read in the upper of its two MB rows.
ELV_AI int read_block32(FrameState& fs, const Macroblock& mb) {
  RangeDecoder& rc = fs.rc;
  Contexts& c = fs.c;
  uint8_t* const kind = fs.work.block32 + (mb.mx >> 1);  // still holds the block above
  if (mb.mx + 1 >= fs.mbw || mb.my + 1 >= fs.work.mbh) return *kind = BLOCK32_NONE;
  const int neighbors = (mb.mx && kind[-1]) + (*kind != 0);
  if (!rc.bit(c.block32[neighbors])) return *kind = BLOCK32_NONE;

  *kind = rc.bit(c.block32_coded) ? BLOCK32_CODED : BLOCK32_SKIP;
  if (*kind == BLOCK32_SKIP || rc.bit(c.block32_merge)) {
    int index = 0;
    while (index < 3 && rc.bit(c.block32_merge_index[index])) index++;
    MotionInfo candidates[4];
    merge_list(mb.mi, fs.mi_stride, fs.type != FRAME_P, candidates, index, 4);
    mb.mi[0] = candidates[index];
  } else {
    mb.mi[0] = read_part_motion(rc, c, mb.mi, fs.mi_stride, 0, 0, 4, fs.type);
  }
  return *kind;
}

// The half of a 32x32 block that lies in this MB row; mb: its left MB. Returns false if the MBs are coded one by one.
ELV_STAGE bool decode_block32(FrameState& fs, Macroblock& mb) {
  Work& work = fs.work;
  const int mx = mb.mx, ms = fs.mi_stride;
  MotionInfo* m = mb.mi;
  int kind;
  if (mb.my & 1) {
    kind = work.block32[mx >> 1];
    if (kind) m[0] = m[-ms];
  } else {
    kind = read_block32(fs, mb);
  }
  if (!kind) return false;

  m[0].residual = RESIDUAL_NONE;
  const MotionInfo motion = m[0];
  m[1] = m[2] = m[3] = m[ms] = m[ms + 1] = m[ms + 2] = m[ms + 3] = motion;
  add_to_run(fs, mb, motion, 2);
  fs.uniform[mx + 1] = 2;
  PixelWord* const mode_top = (PixelWord*)&work.mode_top[mx * 4];
  *(PixelWord*)work.mode_left = mode_top[0] = mode_top[1] = splat4(MODE_DC);
  work.intra_left = work.intra_top[mx] = work.intra_top[mx + 1] = 0;
  if (kind == BLOCK32_SKIP) work.skip_left = work.skip_top[mx] = work.skip_top[mx + 1] = 1;
  else decode_block32_residual(fs, mb);
  return true;
}

ELV_AI void decode_macroblock(FrameState& fs, Macroblock& mb) {
  Work& work = fs.work;
  RangeDecoder& rc = fs.rc;
  Contexts& c = fs.c;
  const int mx = mb.mx;

  mb.skip = false;
  mb.intra = true;
  mb.tx = 0;
  fs.uniform[mx] = 0;
  if (fs.type != FRAME_I) {
    mb.skip = rc.bit(c.skip[work.skip_left + work.skip_top[mx]]);
    mb.intra = mb.skip ? false : rc.bit(c.intra[work.intra_left + work.intra_top[mx]]);
  }
  work.skip_left = work.skip_top[mx] = mb.skip;
  work.intra_left = work.intra_top[mx] = mb.intra;

  if (!mb.intra) {
    PixelWord* const mode_left = (PixelWord*)work.mode_left;
    PixelWord* const mode_top = (PixelWord*)&work.mode_top[mx * 4];
    *mode_left = *mode_top = splat4(MODE_DC);
  }
  if (mb.skip) {
    decode_skip(fs, mb);
    return;
  }
  finish_run(fs, mb);  // intra prediction reads the pixels on the left
  decode_coded_macroblock(fs, mb);
}

// Decode one MB row; mb: its first MB
ELV_STAGE void decode_row(FrameState& fs, Macroblock mb, bool joined) {
  while (mb.mx < fs.mbw) {
    mb.has_top_right = mb.has_top && mb.mx + 1 < fs.mbw;
    int count = 1;
    if (joined && !(mb.mx & 1) && decode_block32(fs, mb)) count = 2;
    else decode_macroblock(fs, mb);
    mb.mx += count;
    mb.mi += 2 * count;
    mb.y += 16 * count;
    mb.u += 8 * count;
    mb.v += 8 * count;
    mb.has_left = true;
  }
  finish_run(fs, mb);
}

// ---- Decoder ------------------------------------------------------------------------------------

// Aligned word copy. bytes is a multiple of 4.
ELV_FAST static void copy_words(PixelWord* dst, const PixelWord* src, int bytes) {
#ifdef ELV_PIE
  if (ELV_LIKELY(!(((intptr_t)dst | (intptr_t)src) & 15))) {  // chroma rows may be only 8-byte aligned
    elv_pie_blk64(dst, src, bytes >> 6);
    dst += bytes >> 6 << 4;
    src += bytes >> 6 << 4;
    bytes &= 63;
  }
#endif
  for (; bytes >= 16; bytes -= 16, src += 4, dst += 4) {
    dst[0] = src[0];
    dst[1] = src[1];
    dst[2] = src[2];
    dst[3] = src[3];
  }
  for (; bytes > 0; bytes -= 4) *dst++ = *src++;
}

struct Decoder {
  Work* w;
  uint8_t* slot[NREF];
  RowWorker worker;  // if worker.post = 0, decode() finishes the rows itself

  void init(Work* work, int W, int H, uint8_t* const* slots) {
    w = work;
    worker = RowWorker();
    w->W = W;
    w->H = H;
    w->mbw = W >> 4;
    w->mbh = H >> 4;
    for (int i = 0; i < NREF; i++) slot[i] = slots[i];
    for (int i = 0; i < 256; i++) w->coef[i] = 0;
    for (uint8_t& level : w->levels) level = 0;
  }

  // Read only the frame header (HDR bytes):
  //   0-2 size | 3 type (2 bit), filter strength (3 bit), 32x32 blocks (1 bit) | 4 qp | 5 two reference slots (4+4 bit)
  //   6 destination slot | 7-9 display index
  static FrameInfo peek(const uint8_t* data) {
    FrameInfo f;
    f.size = data[0] | data[1] << 8 | data[2] << 16;
    f.type = data[3] & 3;
    f.db = data[3] >> 2 & 7;
    f.has_block32 = data[3] >> 5 & 1;
    f.qp = data[4] & 63;
    f.store = data[6] & 15;
    f.disp = data[7] | data[8] << 8 | data[9] << 16;
    f.ok = f.store < NREF && (data[5] & 15) < NREF && (data[5] >> 4) < NREF;
    return f;
  }

  // Decode one frame; called once per tick at 24 fps. Pixels are written to slot[store].
  // available: readable bytes from data (a frame running past the end of file is rejected)
  FrameInfo decode(const uint8_t* data, uint32_t available = 0xffffffffu);

  // Filter a decoded MB row, write finished pixels to the frame slot, carry the rest to the next window.
  void finish_row(int my);

 private:
  // What finish_row() needs for the frame being decoded
  uint8_t* out;
  int qp, deblock;

  void write_row(int my);
};

ELV_AI_M void Decoder::write_row(int my) {
  Work& work = *w;
  const int W = work.W, H = work.H;
  const bool first_row = my == 0, last_row = my == work.mbh - 1;
  Work::Window& from = work.windows[my % ELV_NWIN];
  Work::Window& to = work.windows[(my + 1) % ELV_NWIN];

  for (int plane = 0; plane < 3; plane++) {
    const int pending = plane ? 4 : 8;  // the bottom rows may still change in the next MB row
    const int stride = plane ? W / 2 : W;
    const int skipped = first_row ? pending : 0;  // on the first row the start of the window is empty
    uint32_t* window = plane == 0 ? from.Y : plane == 1 ? from.U : from.V;
    uint32_t* next_window = plane == 0 ? to.Y : plane == 1 ? to.U : to.V;

    const int plane_offset = plane == 0 ? 0 : plane == 1 ? W * H : W * H * 5 / 4;
    uint8_t* dst = out + plane_offset + (my * 2 * pending - pending + skipped) * stride;
    const uint8_t* src = (const uint8_t*)window + skipped * stride;
    const int bytes = (2 * pending + (last_row ? pending : 0) - skipped) * stride;
    if (worker.write) worker.write(worker.ctx, dst, src, bytes);
    else copy_words((PixelWord*)dst, (const PixelWord*)src, bytes);

    if (!last_row) {
      const uint8_t* tail = (const uint8_t*)window + 2 * pending * stride;
      copy_words((PixelWord*)next_window, (const PixelWord*)tail, pending * stride);
    }
  }
}

ELV_FAST inline void Decoder::finish_row(int my) {
  Work& work = *w;
  Work::Window& window = work.windows[my % ELV_NWIN];
  const int stride = work.W;
  if (!worker.post) ELV_T(STAGE_DEBLOCK);
  deblock_row((uint8_t*)window.Y + 8 * stride, (uint8_t*)window.U + 2 * stride, (uint8_t*)window.V + 2 * stride,
              stride, work.mbw, my > 0, &window.mi[1][1], MAXW / 8 + 2, qp, deblock, window.uniform);
  if (!worker.post) ELV_T(STAGE_OUTPUT);
  write_row(my);
  if (!worker.post) ELV_T(STAGE_OTHER);
}

ELV_FAST inline FrameInfo Decoder::decode(const uint8_t* data, uint32_t available) {
  FrameInfo f;
  if (available < HDR) {
    f = FrameInfo();
    return f;
  }
  f = peek(data);
  if (!f.ok || f.size > available - HDR) {
    f.ok = false;
    return f;
  }

  Work& work = *w;
  work.rc.init(data + HDR, f.size);
  if (f.type == FRAME_I)
    for (int i = 0; i < 3; i++) reset(work.contexts[i]);

  const int W = work.W, H = work.H, mbw = work.mbw;
  const int mi_stride = MAXW / 8 + 2;
  out = slot[f.store];
  qp = f.qp;
  deblock = f.db;
  RefPic refs[2];
  for (int i = 0; i < 2; i++) {
    uint8_t* base = slot[data[5] >> (4 * i) & 15];
    refs[i].plane[0] = base;
    refs[i].plane[1] = base + W * H;
    refs[i].plane[2] = base + W * H * 5 / 4;
  }
  FrameState fs = {work,   work.rc, work.contexts[f.type > FRAME_B ? FRAME_B : f.type],
                   refs,   f.type,  QSTEP[f.qp],
                   W,      H,       mbw,
                   mi_stride, W,    W / 2,
                   0,      {}};

  // No neighbors above or left of the frame
  for (int i = 0; i < mi_stride; i++)
    for (auto& window : work.windows)
      window.mi[0][i].ref = window.mi[1][i].ref = window.mi[2][i].ref = REF_OUTSIDE;
  for (int i = 0; i <= mbw; i++) work.skip_top[i] = work.intra_top[i] = 0;
  for (uint8_t& kind : work.block32) kind = BLOCK32_NONE;
  for (int i = 0; i < W / 4; i++) work.mode_top[i] = MODE_DC;

  const bool joined = f.has_block32 && f.type != FRAME_I;
  for (int my = 0; my < work.mbh; my++) {
    Work::Window& window = work.windows[my % ELV_NWIN];
    fs.uniform = window.uniform;
    uint8_t* Y = (uint8_t*)window.Y + 8 * fs.y_stride;
    uint8_t* U = (uint8_t*)window.U + 4 * fs.c_stride;
    uint8_t* V = (uint8_t*)window.V + 4 * fs.c_stride;
    const bool has_top = my > 0;

    work.skip_left = work.intra_left = 0;
    for (int i = 0; i < 4; i++) work.mode_left[i] = MODE_DC;
    Macroblock mb;
    mb.mx = 0;
    mb.my = my;
    mb.mi = &window.mi[1][1];
    mb.y = Y;
    mb.u = U;
    mb.v = V;
    mb.has_left = false;
    mb.has_top = has_top;
    decode_row(fs, mb, joined);

    // Save the unfiltered last row for the next row's intra prediction, then filter.
    for (int plane = 0; plane < 3; plane++) {
      const uint8_t* last = plane == 0 ? Y + 15 * fs.y_stride : (plane == 1 ? U : V) + 7 * fs.c_stride;
      copy_words((PixelWord*)(work.top_rows[plane] + Work::TOP_START), (const PixelWord*)last, plane ? fs.c_stride : fs.y_stride);
    }
    if (worker.post) {
      worker.post(worker.ctx, my);
      ELV_T(STAGE_OUTPUT);  // waiting for the other core
      worker.wait(worker.ctx, my + 1 == work.mbh ? my : my + 1 - ELV_NWIN);
      ELV_T(STAGE_OTHER);
    } else {
      finish_row(my);
    }
    Work::Window& next = work.windows[(my + 1) % ELV_NWIN];
    const PixelWord* mi_from = (const PixelWord*)window.mi[2];
    PixelWord* mi_to = (PixelWord*)next.mi[0];
    static_assert(sizeof window.mi[0] % 4 == 0 && offsetof(Work::Window, mi) % 4 == 0, "copied as words");
    for (int i = sizeof window.mi[0] / 4; i > 0; i--) *mi_to++ = *mi_from++;
    for (int i = 0; i < mbw; i++) next.uniform[MAXW / 16 + i] = window.uniform[i];
  }
  return f;
}

}  // namespace elv
