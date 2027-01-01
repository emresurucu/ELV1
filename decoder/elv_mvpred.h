// ELV shared core: Motion vector prediction and merge candidates. Part of elv.h; bit-exact between encoder and decoder.
#pragma once
#include "elv.h"

namespace elv {

// ---- Motion vector prediction -------------------------------------------------------------------

// Build 4 candidates for merge/skip: neighbors first, then zero vectors; duplicates are skipped.
//   m         : top left 8x8 block of the MB, stride: 8x8 row step
//   is_b      : B frame
//   want      : build only up to this candidate (speeds up the decoder); the encoder wants all
//   width     : of the block, in 8x8s
ELV_FAST static void merge_list(const MotionInfo* m, int stride, bool is_b, MotionInfo* out,
                                int want = 3, int width = 2) {
  const MotionInfo* neighbors[6] = {
    m + stride - 1,          // bottom left (of the first MB row)
    m - stride + width - 1,  // top, right end
    m - stride + width,      // top right
    m - stride - 1,          // top left
    m - 1,                   // left
    m - stride,              // top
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
