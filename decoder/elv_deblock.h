// ELV shared core: Deblocking filter. Part of elv.h; bit-exact between encoder and decoder.
#pragma once
#include "elv.h"

namespace elv {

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

}  // namespace elv
