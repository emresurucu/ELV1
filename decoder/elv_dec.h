// ELV decoder. Uses no dynamic memory, floating point, division or libc.
//
//   Work   : working memory; must be in INTERNAL SRAM (this is where the speed comes from)
//   slot[] : NREF frame buffers, each slot_bytes(W, H) bytes, SLOT_ALIGN aligned, PSRAM. Tiled: see elv_tiles.h
//
// The CPU does not touch the slots: a TileMover (DMA) brings the tiles each block needs to Work and takes finished rows
// back. For that, the headers of an MB row come in the bitstream before the residual of the row above it.
//
// Usage:
//   decoder.init(&work, W, H, slots);
//   data = skip_group_header(data, bytes_left);
//   FrameInfo f = decoder.decode(data, bytes_left);   // pixels: slots[f.store]
//   data += HDR + f.size;
//
// Build options:
//   ELV_PIE       : use the ESP32-S3 SIMD kernels (elv_pie.S)
#pragma once
#include <stddef.h>

#include "elv.h"
#include "elv_tiles.h"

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
  STAGE_HEADERS = 7,
  STAGE_PLAN = 8,
};

// Moves tiles between the slots and internal RAM. Without one, the decoder copies them itself.
struct TilePiece {
  const uint8_t* source;  // in a slot
  int bytes;              // consecutive tiles
};
struct TileMover {
  void* ctx;
  void (*read)(void* ctx, const TilePiece* pieces, int count, uint8_t* dst, int bytes);  // start, return immediately
  bool (*read_done)(void* ctx);
  void (*write)(void* ctx, uint8_t* dst, const uint8_t* src, int bytes);  // add to the batch; bytes = 0: start it
  void (*finish)(void* ctx);                                              // wait until the batch is written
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
    uint32_t bound = zero_bound(range, model);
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

// Tiles arrive in banks: one DMA batch each, used in turn.
enum {
  BANKS = 4,
  BANK_TILES = 160,
  BANK_BYTES = BANK_TILES * 64,
  BANK_ENTRIES = 320,   // patch tables
  BANK_PATCHES = 96,
  MAX_RUN = 6,  // MBs predicted in one piece
  // Most tiles that one prediction may need, per reference: MAX_RUN MBs in one piece; a split MB (both references)
  NEED_PER_MB = 9, NEED_EXTRA = 18, NEED_SPLIT = 96, NEED_PATCHES = 16,
};
static_assert(BANK_TILES >= 2 * (MAX_RUN * NEED_PER_MB + NEED_EXTRA) && BANKS * BANK_BYTES <= 65536, "bank size");

struct TileBank {
  TilePiece pieces[BANK_TILES];
  uint16_t entries[BANK_ENTRIES + 2];  // the kernels may read past the end of a table
  Patch patches[BANK_PATCHES];
  int piece_count, tiles, used, patch_count;
  int end_mb;  // MBs before this one have their patches in this or an earlier bank
};

// The patch planned last on a plane; the next one usually overlaps it.
struct RecentPatch {
  const uint16_t* entries;
  int16_t col, col_end, strip, strip_end;
  uint32_t bank;  // number of the bank, from 1; 0 = none
};

enum HeaderFlag { MB_SKIP = 1, MB_INTRA = 2, MB_SPLIT = 4 };

// What the headers of an MB row say
struct RowInfo {
  // Motion info of 8x8 blocks: [0] bottom half of the MB row above, [1..2] this row.
  // There is one padding column on the left and right.
  MotionInfo mi[3][MAXW / 8 + 2];
  uint8_t uniform[2 * (MAXW / 16)];  // see deblock_row(); second half is the row above
  uint8_t flags[MAXW / 16];          // HeaderFlag
  uint8_t run[MAXW / 16];            // MBs with the same motion from here on, predicted in one piece; 0 = not a start
};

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

  // Pixels of one MB row. Above them, 8 luma (4 chroma) rows of the previous row whose filtering is not finished yet
  // are carried.
  struct Window {
    uint32_t Y[(8 + 16) * MAXW / 4] ELV_ALIGN16;
    uint32_t U[(4 + 8) * MAXW / 8] ELV_ALIGN16;
    uint32_t V[(4 + 8) * MAXW / 8] ELV_ALIGN16;
  } window;
  RowInfo info[2];  // the row being decoded and the next one

  uint8_t bank_data[BANKS][BANK_BYTES] __attribute__((aligned(64)));
  uint8_t staging[16 * MAXW * 3 / 2] __attribute__((aligned(64)));  // finished rows as tiles, on their way to the slot
  TileBank banks[BANKS];

  TileScratch scratch;
  int32_t coef[256];              // stays all zero between blocks (idct_add clears it)
  uint8_t levels[18 * 18 + 4] ELV_ALIGN16;  // clipped levels for context selection, with a zero border;
                                            // all zero between blocks
  Edge edge;
};

// File: header (FILE_HDR bytes), groups, index.
//   0-3 "ELV5" | 4 width | 6 height | 8 frame rate numerator | 10 denominator (all 16 bit)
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
  return b[0] == 'E' && b[1] == 'L' && b[2] == 'V' && b[3] == '5' && h.W > 0 && h.W <= MAXW && h.W % 16 == 0 &&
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
  int type, qstep;
  int W, H, mbw;
  int mi_stride;
  int y_stride, c_stride;  // bytes
  uint8_t* uniform;        // RowInfo::uniform
};

struct Macroblock {
  int mx, my;
  MotionInfo* mi;        // top left 8x8
  uint8_t *y, *u, *v;    // pixels in the window
  bool has_left, has_top, has_top_right;
  bool intra;
  int tx;                // 0 = 16x16, 1 = 8x8, 2 = 4x4
};

// ---- Headers of an MB row -----------------------------------------------------------------------

// Motion of a skip or merge MB: an index into the candidate list
ELV_AI MotionInfo read_merge(FrameState& fs, const MotionInfo* m) {
  int index = 0;
  while (index < 3 && fs.rc.bit(fs.c.merge_index[index])) index++;
  MotionInfo candidates[4];
  merge_list(m, fs.mi_stride, fs.type != FRAME_P, candidates, index);
  return candidates[index];
}

// Kind of the 32x32 block whose upper left MB is (mx, my), and in m[0] its motion. Read in the upper of its two MB rows.
ELV_AI int read_block32(FrameState& fs, MotionInfo* m, int mx, int my) {
  RangeDecoder& rc = fs.rc;
  Contexts& c = fs.c;
  uint8_t* const kind = fs.work.block32 + (mx >> 1);  // still holds the block above
  if (mx + 1 >= fs.mbw || my + 1 >= fs.work.mbh) return *kind = BLOCK32_NONE;
  const int neighbors = (mx && kind[-1]) + (*kind != 0);
  if (!rc.bit(c.block32[neighbors])) return *kind = BLOCK32_NONE;

  *kind = rc.bit(c.block32_coded) ? BLOCK32_CODED : BLOCK32_SKIP;
  if (*kind == BLOCK32_SKIP || rc.bit(c.block32_merge)) {
    int index = 0;
    while (index < 3 && rc.bit(c.block32_merge_index[index])) index++;
    MotionInfo candidates[4];
    merge_list(m, fs.mi_stride, fs.type != FRAME_P, candidates, index, 4);
    m[0] = candidates[index];
  } else {
    m[0] = read_part_motion(rc, c, m, fs.mi_stride, 0, 0, 4, fs.type);
  }
  return *kind;
}

// The half of a 32x32 block that lies in this MB row; mx: its left MB. Returns false if the MBs are coded one by one.
ELV_AI bool read_block32_row(FrameState& fs, MotionInfo* m, uint8_t* flags, int mx, int my) {
  Work& work = fs.work;
  const int ms = fs.mi_stride;
  int kind;
  if (my & 1) {
    kind = work.block32[mx >> 1];
    if (kind) m[0] = m[-ms];
  } else {
    kind = read_block32(fs, m, mx, my);
  }
  if (!kind) return false;

  m[0].residual = RESIDUAL_NONE;
  const MotionInfo motion = m[0];
  m[1] = m[2] = m[3] = m[ms] = m[ms + 1] = m[ms + 2] = m[ms + 3] = motion;
  work.intra_left = work.intra_top[mx] = work.intra_top[mx + 1] = 0;
  for (int i = mx; i < mx + 2; i++) {
    const bool skip = kind == BLOCK32_SKIP || !fs.rc.bit(fs.c.block32_residual[work.skip_left + work.skip_top[i]]);
    work.skip_left = work.skip_top[i] = skip;
    flags[i] = skip ? MB_SKIP : 0;
  }
  return true;
}

ELV_AI void read_mb_header(FrameState& fs, MotionInfo* m, uint8_t& flags, int mx) {
  Work& work = fs.work;
  RangeDecoder& rc = fs.rc;
  Contexts& c = fs.c;
  const int ms = fs.mi_stride;
  const bool skip = rc.bit(c.skip[work.skip_left + work.skip_top[mx]]);
  const bool intra = skip ? false : rc.bit(c.intra[work.intra_left + work.intra_top[mx]]);
  work.skip_left = work.skip_top[mx] = skip;
  work.intra_left = work.intra_top[mx] = intra;
  flags = skip ? MB_SKIP : intra ? MB_INTRA : 0;
  if (intra) {
    m[0].ref = m[1].ref = m[ms].ref = m[ms + 1].ref = REF_INTRA;
  } else if (skip || rc.bit(c.merge)) {
    const MotionInfo motion = read_merge(fs, m);
    m[0] = m[1] = m[ms] = m[ms + 1] = motion;
  } else {
    read_motion(fs.work, c, m, ms, fs.type);
    if (!(same_motion(m[0], m[1]) && same_motion(m[0], m[ms]) && same_motion(m[0], m[ms + 1]))) flags = MB_SPLIT;
  }
}

// Read the headers of MB row my, and find the runs of MBs that can be predicted in one piece.
ELV_STAGE void read_row_headers(FrameState& fs, RowInfo& info, int my, bool joined) {
  Work& work = fs.work;
  const int mbw = fs.mbw;
  if (fs.type == FRAME_I) {
    for (int mx = 0; mx < mbw; mx++) info.flags[mx] = MB_INTRA, info.uniform[mx] = info.run[mx] = 0;
    for (int i = 1; i <= mbw * 2; i++) info.mi[1][i].ref = info.mi[2][i].ref = REF_INTRA;
    return;
  }
  ELV_T(STAGE_HEADERS);
  work.skip_left = work.intra_left = 0;
  MotionInfo* m = &info.mi[1][1];
  int start = 0, length = 0;  // the current run; length 0: none
  for (int mx = 0; mx < mbw;) {
    int count = 1;
    if (joined && !(mx & 1) && read_block32_row(fs, m, info.flags, mx, my)) count = 2;
    else read_mb_header(fs, m, info.flags[mx], mx);

    for (; count; count--, mx++, m += 2) {
      info.run[mx] = 0;
      if (info.flags[mx] & (MB_INTRA | MB_SPLIT)) {
        info.uniform[mx] = 0;
        length = 0;
        continue;
      }
      const bool same = length && same_motion(m[-1], m[0]);
      info.uniform[mx] = same ? 2 : 1;
      if (!same || length == MAX_RUN) {
        start = mx;
        length = 0;
      }
      info.run[start] = ++length;
    }
  }
  ELV_T(STAGE_OTHER);
}

// ---- Tile feed ----------------------------------------------------------------------------------

// Visit the parts of a split MB: f(x, y, w, motion); they are 8 rows high. Equal neighbors are joined.
template <class F>
ELV_AI void for_each_part(const MotionInfo* m, int mi_stride, F f) {
  for (int by = 0; by < 2; by++, m += mi_stride) {
    if (same_motion(m[0], m[1])) {
      f(0, by * 8, 16, m[0]);
    } else {
      f(0, by * 8, 8, m[0]);
      f(8, by * 8, 8, m[1]);
    }
  }
}

// Keeps the tile banks filled. The counters only grow:
//   consumed <= done <= launched <= planned <= consumed + BANKS - 1
// The bank before the one in use must stay too: patches may point to its tiles.
struct TileFeed {
  Work& work;
  const TileMover& mover;
  const uint8_t* refs[2];
  int W, H, mbw, mi_stride;
  int next_mb = 0, limit_mb = 0;  // next MB to plan; number of MBs whose headers have been read
  uint32_t planned = 0, launched = 0, done = 0, consumed = 0;
  const Patch* cursor;            // patches of the next prediction
  RecentPatch recent[4];          // [list * 2 + chroma]

  ELV_AI_M TileFeed(Work& w, const TileMover& m, const uint8_t* const* slots, int stride)
      : work(w), mover(m), refs{slots[0], slots[1]}, W(w.W), H(w.H), mbw(w.mbw), mi_stride(stride), cursor(w.banks[0].patches) {
    for (RecentPatch& patch : recent) patch.bank = 0;
  }

  // Add the tiles of a window to the bank, except those that the last patch already has.
  // plane: list * 2 + chroma; x, w in bytes; H: of the plane
  ELV_FAST __attribute__((noinline)) void add_patch(TileBank& bank, int plane, const uint8_t* source, int H, int x, int y, int w, int h) {
    const int col = clamp_to(x, W) >> 4, col_end = (clamp_to(x + w - 1, W) >> 4) + 1, cols = col_end - col;
    const int strip = clamp_to(y, H) >> 2, strip_end = strip + tile_strips(y, h, H);
    const uint32_t now = planned + 1;
    const uint32_t slot = planned % BANKS, bank_bytes = BANK_BYTES;
    uint16_t* out = bank.entries + bank.used;
    bank.used += (strip_end - strip) * cols;
    Patch& patch = bank.patches[bank.patch_count++];
    patch.tiles = out;
    patch.x = x;
    patch.y = y;
    patch.position = (x & 15) | (y & 3) << 4 | cols << 9;
    patch.cols = cols;
    patch.inside = x >= 0 && y >= 0 && x + w <= W && y + h <= H;

    // Overlap with the last patch
    RecentPatch& last = recent[plane];
    int from = last.col > col ? last.col : col, to = last.col_end < col_end ? last.col_end : col_end;
    int top = last.strip > strip ? last.strip : strip, bottom = last.strip_end < strip_end ? last.strip_end : strip_end;
    const int last_cols = last.col_end - last.col;
    const uint16_t* const last_entries = last.entries;
    const int last_col = last.col, last_strip = last.strip;
    const bool old_bank = last.bank != now;
    if (now - last.bank > 1 || !last.bank || from >= to) top = bottom = strip_end;
    last = {out, (int16_t)col, (int16_t)col_end, (int16_t)strip, (int16_t)strip_end, now};

    TilePiece* piece = bank.pieces + bank.piece_count;
    uint32_t offset = slot * bank_bytes + bank.tiles * TILE_BYTES;
    const uint32_t offset_before = offset;
    source += strip * 4 * W + col * TILE_BYTES;
    // Read columns c0 .. c1 - 1 of strips s0 .. s1 - 1
    auto add_new = [&](int c0, int c1, int s0, int s1) __attribute__((always_inline)) {
      const uint8_t* row = source + (s0 - strip) * 4 * W + (c0 - col) * TILE_BYTES;
      uint16_t* entry = out + (s0 - strip) * cols + c0 - col;
      const int count = c1 - c0;
      for (int k = s1 - s0; k > 0; k--, row += 4 * W, entry += cols) {
        piece->source = row;
        piece->bytes = count * TILE_BYTES;
        piece++;
        for (int i = 0; i < count; i++, offset += TILE_BYTES) entry[i] = offset;
      }
    };
    if (top >= bottom) {
      add_new(col, col_end, strip, strip_end);
    } else {
      if (strip < top) add_new(col, col_end, strip, top);
      if (bottom < strip_end) add_new(col, col_end, bottom, strip_end);
      if (col < from) add_new(col, from, top, bottom);
      if (to < col_end) add_new(to, col_end, top, bottom);
      uint16_t* entry = out + (top - strip) * cols + from - col;
      const uint16_t* old = last_entries + (top - last_strip) * last_cols + from - last_col;
      const int count = to - from;
      if (!old_bank) {
        for (int k = bottom - top; k > 0; k--, entry += cols, old += last_cols)
          for (int i = 0; i < count; i++) entry[i] = old[i];
      } else {  // a patch of the previous bank may itself point one bank further back: read those tiles again
        const uint32_t previous = (slot + BANKS - 1) % BANKS * bank_bytes;
        for (int s = top; s < bottom; s++, entry += cols, old += last_cols)
          for (int i = 0; i < count; i++) {
            if (old[i] - previous < bank_bytes) entry[i] = old[i];
            else add_new(from + i, from + i + 1, s, s + 1);
          }
      }
    }
    bank.piece_count = piece - bank.pieces;
    bank.tiles += (offset - offset_before) / TILE_BYTES;
  }

  // Patches of a w x h block, in the order predict_patches() takes them
  ELV_AI_M void add_block(TileBank& bank, const MotionInfo& motion, int x, int y, int w, int h) {
    for (int l = first_list(motion); l <= last_list(motion); l++) {
      const int mvx = motion.mv[l][0], mvy = motion.mv[l][1];
      const int plane = refs[l] == refs[0] ? 0 : 2;
      const int ax = mvx & 3 ? 2 : 0, ay = mvy & 3 ? 2 : 0;  // the filter needs 2 pixels before and 3 after
      add_patch(bank, plane, refs[l], H, x + (mvx >> 2) - ax, y + (mvy >> 2) - ay, w + (ax ? 5 : 0), h + (ay ? 5 : 0));
      add_patch(bank, plane + 1, refs[l] + W * H, H >> 1, (x / 2 + (mvx >> 3)) * 2, y / 2 + (mvy >> 3), w + (mvx & 7 ? 2 : 0),
                h / 2 + (mvy & 7 ? 1 : 0));
    }
  }

  // Fill the next bank.
  ELV_FAST __attribute__((noinline)) void plan() {
    TileBank& bank = work.banks[planned % BANKS];
    bank.piece_count = bank.tiles = bank.used = bank.patch_count = 0;
    while (next_mb < limit_mb) {
      const int my = next_mb / mbw, mx = next_mb - my * mbw;
      const RowInfo& info = work.info[my & 1];
      const MotionInfo* m = &info.mi[1][1 + mx * 2];
      if (info.flags[mx] & MB_INTRA) {
        next_mb++;
        continue;
      }
      const int run = info.run[mx];
      const int need = run ? (run * NEED_PER_MB + NEED_EXTRA) << (m->ref == REF_BI) : NEED_SPLIT;
      if (bank.tiles > BANK_TILES - need || bank.used > BANK_ENTRIES - need || bank.patch_count > BANK_PATCHES - NEED_PATCHES) break;
      if (run) {
        add_block(bank, *m, mx * 16, my * 16, run * 16, 16);
        next_mb += run;
      } else {
        for_each_part(m, mi_stride, [&](int x, int y, int w, const MotionInfo& motion) { add_block(bank, motion, mx * 16 + x, my * 16 + y, w, 8); });
        next_mb++;
      }
    }
    bank.end_mb = next_mb;
    planned++;
  }

  // Keep the DMA busy and the plan ahead of it. Called every now and then.
  ELV_AI_M void pump() {
    if (launched != done && mover.read_done(mover.ctx)) done = launched;
    if (launched == done && launched != planned) {
      const int i = launched++ % BANKS;
      TileBank& bank = work.banks[i];
      if (bank.tiles) mover.read(mover.ctx, bank.pieces, bank.piece_count, work.bank_data[i], bank.tiles * TILE_BYTES);
      else done = launched;
    }
    if (planned - consumed < BANKS - 1 && next_mb < limit_mb) {
      ELV_T(STAGE_PLAN);
      plan();
      ELV_T(STAGE_OTHER);
    }
  }

  // Wait until the patches of `mb` are there.
  ELV_AI_M void need(int mb) {
    pump();
    for (;;) {  // intra MBs may have used up the planned range without using any bank
      while (planned == consumed) pump();
      if (ELV_LIKELY(mb < work.banks[consumed % BANKS].end_mb)) break;
      while (done <= consumed) pump();  // its slot must not be planned anew while the DMA fills it
      consumed++;
      cursor = work.banks[consumed % BANKS].patches;
    }
    if (done <= consumed) {
      ELV_T(STAGE_OUTPUT);
      while (done <= consumed) pump();
      ELV_T(STAGE_OTHER);
    }
  }
};

// ---- Macroblock decoding ------------------------------------------------------------------------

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

// Predict a block of MBs that starts at mb, or a part of one.
ELV_AI void predict_block(FrameState& fs, const Macroblock& mb, TileFeed& feed, const MotionInfo& motion, int x, int y, int w, int h) {
  Work& work = fs.work;
  predict_patches(motion, feed.cursor, work.bank_data[0], fs.W, fs.H, w, h, mb.y + y * fs.y_stride + x, fs.y_stride,
                  mb.u + y / 2 * fs.c_stride + x / 2, mb.v + y / 2 * fs.c_stride + x / 2, fs.c_stride, work.scratch);
  feed.cursor += motion.ref == REF_BI ? 4 : 2;
}

// Decode the pixels of one MB row; mb: its first MB. Runs are predicted in one piece when their first MB comes; the
// residual of the later ones is added to what is already there.
ELV_STAGE void decode_row(FrameState& fs, Macroblock mb, const RowInfo& info, TileFeed& feed) {
  Work& work = fs.work;
  for (; mb.mx < fs.mbw; mb.mx++, mb.mi += 2, mb.y += 16, mb.u += 8, mb.v += 8, mb.has_left = true) {
    const int mx = mb.mx, flags = info.flags[mx], run = info.run[mx];
    if (!(flags & MB_INTRA)) {
      if (run || flags & MB_SPLIT) {
        feed.need(mb.my * fs.mbw + mx);
        ELV_T(STAGE_MOTION);
        if (run) {
          predict_block(fs, mb, feed, mb.mi[0], 0, 0, run * 16, 16);
        } else {
          for_each_part(mb.mi, fs.mi_stride, [&](int x, int y, int w, const MotionInfo& motion) { predict_block(fs, mb, feed, motion, x, y, w, 8); });
        }
        ELV_T(STAGE_OTHER);
      }
      *(PixelWord*)work.mode_left = *(PixelWord*)&work.mode_top[mx * 4] = splat4(MODE_DC);
      if (flags & MB_SKIP) {
        if (fs.uniform[mx] == 2 && !fs.uniform[mx - 1]) fs.uniform[mx] = 1;  // the left MB turned out to have a residual
        continue;
      }
    }
    if (fs.type != FRAME_I) feed.pump();
    mb.intra = flags & MB_INTRA;
    mb.has_top_right = mb.has_top && mx + 1 < fs.mbw;
    decode_transforms(fs, mb);
    if (fs.uniform[mx] == 2 && !fs.uniform[mx - 1]) fs.uniform[mx] = 1;
  }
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
  TileMover mover;

  void init(Work* work, int W, int H, uint8_t* const* slots) {
    w = work;
    mover = {0,
             [](void*, const TilePiece* pieces, int count, uint8_t* dst, int) {
               for (; count; count--, dst += pieces->bytes, pieces++) memcpy(dst, pieces->source, pieces->bytes);
             },
             [](void*) { return true; },
             [](void*, uint8_t* dst, const uint8_t* src, int bytes) { memcpy(dst, src, bytes); },
             [](void*) {}};
    for (TileBank& bank : w->banks)
      for (uint16_t& entry : bank.entries) entry = 0;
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

 private:
  void write_row(uint8_t* slot, int my);
  void write_lines(uint8_t* slot, int first, int skipped, int rows);
};

// Send rows of the window to the slot: skipped rows from its top, to frame row first. At most 16, the size of staging.
ELV_FAST inline void Decoder::write_lines(uint8_t* slot, int first, int skipped, int rows) {
  Work& work = *w;
  const int W = work.W, H = work.H;
  const uint8_t *Y = (uint8_t*)work.window.Y, *U = (uint8_t*)work.window.U, *V = (uint8_t*)work.window.V;
  uint8_t *luma = work.staging, *chroma = luma + rows * W;
  mover.finish(mover.ctx);  // staging is free
  tile_luma(luma, Y + skipped * W, W, rows);
  tile_chroma(chroma, U + skipped * W / 4, V + skipped * W / 4, W / 2, rows / 2);
  mover.write(mover.ctx, slot + first * W, luma, rows * W);
  mover.write(mover.ctx, slot + W * H + first * W / 2, chroma, rows * W / 2);
  mover.write(mover.ctx, 0, 0, 0);
}

// Send the finished rows of the window to the slot, carry the rest to the next MB row.
ELV_FAST inline void Decoder::write_row(uint8_t* slot, int my) {
  Work& work = *w;
  const int W = work.W;

  // The bottom 8 rows (4 in chroma) may still change in the next MB row; above the first MB row there is nothing.
  const int skipped = my == 0 ? 8 : 0;
  write_lines(slot, my * 16 - 8 + skipped, skipped, 16 - skipped);
  if (my == work.mbh - 1) {
    write_lines(slot, my * 16 + 8, 16, 8);
    return;
  }
  uint8_t *Y = (uint8_t*)work.window.Y, *U = (uint8_t*)work.window.U, *V = (uint8_t*)work.window.V;
  copy_words((PixelWord*)Y, (const PixelWord*)(Y + 16 * W), 8 * W);
  copy_words((PixelWord*)U, (const PixelWord*)(U + 4 * W), 2 * W);
  copy_words((PixelWord*)V, (const PixelWord*)(V + 4 * W), 2 * W);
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
    for (int i = 0; i < 3; i++) reset(work.contexts[i], i);

  const int W = work.W, H = work.H, mbw = work.mbw;
  const int mi_stride = MAXW / 8 + 2;
  const uint8_t* refs[2] = {slot[data[5] & 15], slot[data[5] >> 4]};
  FrameState fs = {work,      work.rc, work.contexts[f.type > FRAME_B ? FRAME_B : f.type],
                   f.type,    QSTEP[f.qp],
                   W,         H,       mbw,
                   mi_stride, W,       W / 2,
                   0};

  // No neighbors above or left of the frame
  for (int i = 0; i < mi_stride; i++)
    for (RowInfo& info : work.info) info.mi[0][i].ref = info.mi[1][i].ref = info.mi[2][i].ref = REF_OUTSIDE;
  for (int i = 0; i <= mbw; i++) work.skip_top[i] = work.intra_top[i] = 0;
  for (uint8_t& kind : work.block32) kind = BLOCK32_NONE;
  for (int i = 0; i < W / 4; i++) work.mode_top[i] = MODE_DC;

  const bool joined = f.has_block32 && f.type != FRAME_I;
  const bool inter = f.type != FRAME_I;
  TileFeed feed(work, mover, refs, mi_stride);
  read_row_headers(fs, work.info[0], 0, joined);
  if (inter) feed.limit_mb = mbw;

  uint8_t* const Y = (uint8_t*)work.window.Y + 8 * fs.y_stride;
  uint8_t* const U = (uint8_t*)work.window.U + 4 * fs.c_stride;
  uint8_t* const V = (uint8_t*)work.window.V + 4 * fs.c_stride;
  const int mi_words = sizeof work.info[0].mi[0] / 4;
  for (int my = 0; my < work.mbh; my++) {
    RowInfo &info = work.info[my & 1], &next = work.info[~my & 1];
    if (my + 1 < work.mbh) {
      copy_words((PixelWord*)next.mi[0], (const PixelWord*)info.mi[2], mi_words * 4);
      // Any MBs of the row above that are not planned yet are intra; their info is about to be overwritten.
      if (inter && feed.next_mb < my * mbw) feed.next_mb = my * mbw;
      read_row_headers(fs, next, my + 1, joined);
      if (inter) feed.limit_mb += mbw;
    }
    fs.uniform = info.uniform;
    const bool has_top = my > 0;

    for (int i = 0; i < 4; i++) work.mode_left[i] = MODE_DC;
    Macroblock mb;
    mb.mx = 0;
    mb.my = my;
    mb.mi = &info.mi[1][1];
    mb.y = Y;
    mb.u = U;
    mb.v = V;
    mb.has_left = false;
    mb.has_top = has_top;
    decode_row(fs, mb, info, feed);

    // Save the unfiltered last row for the next row's intra prediction, then filter.
    for (int plane = 0; plane < 3; plane++) {
      const uint8_t* last = plane == 0 ? Y + 15 * fs.y_stride : (plane == 1 ? U : V) + 7 * fs.c_stride;
      copy_words((PixelWord*)(work.top_rows[plane] + Work::TOP_START), (const PixelWord*)last, plane ? fs.c_stride : fs.y_stride);
    }
    ELV_T(STAGE_DEBLOCK);
    deblock_row(Y, U, V, W, mbw, has_top, &info.mi[1][1], mi_stride, f.qp, f.db, info.uniform);
    ELV_T(STAGE_OUTPUT);
    write_row(slot[f.store], my);
    ELV_T(STAGE_OTHER);

    // Only now is it known which blocks of this row have a residual.
    for (int i = 0; i < mi_stride; i++) next.mi[0][i].residual = info.mi[2][i].residual;
    for (int i = 0; i < mbw; i++) next.uniform[MAXW / 16 + i] = info.uniform[i];
  }
  mover.finish(mover.ctx);  // the next frame may refer to this slot
  return f;
}

}  // namespace elv
