// Encodes one frame: motion search, intra/inter decision, bitstream and reconstruction.
//   frame_encoder.cpp   macroblock loop, bitstream, deblocking strength
//   motion_search.cpp   vector search and inter candidates
//   mode_decision.cpp   residual coding, intra and inter decision
#pragma once
#include "coarse_motion.h"
#include "cost_model.h"
#include "options.h"
#include "picture.h"
#include "syntax.h"
#include "transform.h"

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

  // ref0, ref1: reference slots; store: slot the result is written to
  EncodedFrame encode(int frame_type, int qp, int ref0, int ref1, int store, int disp);

 private:
  // frame_encoder.cpp
  template <class Writer>
  void write_header(Writer& w, const MbChoice& mb, int mx, int my, MotionInfo* m);
  void write_residual(const MbChoice& mb, int mx, int my);
  void encode_macroblock(int mx, int my);
  PicturePtr choose_deblocking(int qp, int& best_strength, double best_sse[3]);

  // Intra mode grid; coordinates are in 4x4 units within the frame
  int mode_left_of(int x4, int y4) { return x4 ? mode_grid[y4 * (W / 4) + x4 - 1] : MODE_DC; }
  int mode_above(int x4, int y4) { return y4 ? mode_grid[(y4 - 1) * (W / 4) + x4] : MODE_DC; }
  void set_modes(int x4, int y4, int n4, int mode) {
    for (int y = 0; y < n4; y++)
      for (int x = 0; x < n4; x++) mode_grid[(y4 + y) * (W / 4) + x4 + x] = mode;
  }

  // mode_decision.cpp
  struct BlockResult {
    float cost;    // including the cbf bit
    int last;      // -1 = leaving it empty is cheaper
    float energy;  // distortion of leaving it empty
  };
  struct InterCandidate {
    MbChoice mb;
    float cost;  // preliminary SATD-scale cost
  };
  BlockResult code_block(const u8* src, int src_stride, const u8* pred, int pred_stride, int log2n, int cls,
                         BitModel& cbf, int16_t* levels);
  float code_chroma(MbChoice& mb, int mx, int my, bool luma_coded);
  float code_inter_luma(const MbChoice& mb, MbChoice& out, int mx, int my, float limit);
  float code_inter_residual(MbChoice& mb, int mx, int my, float limit);
  float code_intra_block(MbChoice& mb, int k, int mx, int my);
  float estimate_intra(int mx, int my);
  void try_intra(MbChoice& best, int mx, int my, MotionInfo* m);
  void try_inter(MbChoice& best, int mx, int my, MotionInfo* m);
  float header_bits(const MbChoice& mb, int mx, int my, MotionInfo* m);

  // motion_search.cpp
  void predict_inter(MbChoice& mb, int mx, int my);
  Mv clamp_mv(int x, int y, int w, int h, Mv mv) const;
  void build_cycle_cost();
  float motion_cycle_cost(Mv mv, int w, int h) const {
    return cycle_cost[(w == 8) + 2 * (h == 8)][(mv.y & 7) * 8 + (mv.x & 7)];
  }
  int cached_cost(MotionCostCache& cache, bool precise, int list, int px, int py, int bx, int by, int w, int h, Mv mv,
                  const u8* other);
  float search_motion(int list, int px, int py, int bx, int by, int w, int h, Mv pred, const vector<Mv>& candidates,
                      Mv& best, const u8* other = nullptr);
  vector<InterCandidate> collect_inter_candidates(int mx, int my, MotionInfo* m);
  MotionInfo refine_bidirectional(MotionInfo motion, int px, int py, const MotionInfo* m);
};

// For non-merge inter MBs also fills the `m` grid: the next partition's prediction looks at the previous.
template <class Writer>
void FrameEncoder::write_header(Writer& w, const MbChoice& mb, int mx, int my, MotionInfo* m) {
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
