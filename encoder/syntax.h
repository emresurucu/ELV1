// Bitstream syntax: writing counterparts of the read_* functions in elv_dec.h. Change both together.
// Writer: RangeEncoder or BitEstimator.
#pragma once
#include "bit_writers.h"

static inline const u8* scan_table(int log2n) { return log2n == 2 ? SCAN4 : log2n == 3 ? SCAN8 : SCAN16; }

// e such that position is in [2^(e-1), 2^e)
static inline int last_exponent(int position) {
  int e = 0;
  while ((1 << e) <= position) e++;
  return e;
}

template <class Writer>
static inline void write_last_position(Writer& w, Contexts& c, int cls, int log2n, int position) {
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
static inline void write_level(Writer& w, Contexts& c, int cls, int scan_index, int sum, int level) {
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
static inline void write_coefs(Writer& w, Contexts& c, int cls, int log2n, const int16_t* levels, int last) {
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
static inline void write_tree(Writer& w, BitModel* tree, int bits, int value) {
  int node = 1;
  for (int i = bits - 1; i >= 0; i--) {
    int b = value >> i & 1;
    w.bit(tree[node], b);
    node = node * 2 + b;
  }
}

template <class Writer>
static inline void write_intra_mode(Writer& w, Contexts& c, int left, int top, int mode) {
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
static inline void write_mvd(Writer& w, Contexts& c, int axis, int diff) {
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

// Index into a merge candidate list, 0..3
template <class Writer>
static inline void write_merge_index(Writer& w, BitModel (&models)[3], int index) {
  for (int i = 0; i < 3; i++) {
    w.bit(models[i], index > i);
    if (index <= i) break;
  }
}

template <class Writer>
static inline void write_partition(Writer& w, Contexts& c, int partition) {
  w.bit(c.partition[0], partition > 0);
  if (!partition) return;
  w.bit(c.partition[1], partition == 3);
  if (partition < 3) w.bit(c.partition[2], partition == 2);
}

// Reference and vector differences of one partition. m: top-left 8x8 of the MB
template <class Writer>
static inline void write_part_motion(Writer& w, Contexts& c, const MotionInfo* m, int mi_stride, int bx,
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
