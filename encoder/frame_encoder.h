// Encodes one frame: motion search, intra/inter decision, bitstream and reconstruction.
//   frame_encoder.cpp   macroblock loop, bitstream, deblocking strength
//   motion_search.cpp   vector search and inter candidates
//   mode_decision.cpp   residual coding, intra and inter decision
//   block32.cpp         32x32 blocks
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
static inline BlockPosition block_position(int tx, int k) {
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

// Four MBs with one motion
struct Block32Choice {
  int kind = BLOCK32_NONE;
  bool merge = false;
  int merge_index = 0;
  MotionInfo motion;
  MbChoice mb[4];  // residual and pixels; skip = no residual
  float cost = INFINITE_COST;
};

// Encoder state carried between frames
struct CodecState {
  int W, H, mbw, mbh;
  Contexts contexts[3];
  std::array<PicturePtr, NREF> slots;
  int deblock_strength[4] = {2, 2, 2, 2};  // last choice, by frame type
  DecoderWork last_work[4];                // of the last frame, by type
};

// sads and satds of the vectors tried for one MB, per 8x8. The 16x16, 16x8, 8x16 and 8x8 searches
// mostly look at the same vectors; each 8x8 is computed once.
struct MotionCostCache {
  enum { SIZE = 256 };  // five of these should fit in the L2 cache next to the pixels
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

// How thoroughly the frames of one type are searched. Effort follows the bits: P frames are 1 in 8 but take
// 40% of the bits, and their quality carries over to the frames predicted from them.
struct Effort {
  int fully_coded;           // inter candidates coded to compare their real cost
  float candidate_range;     // ...if their preliminary cost is within this factor of the best
  int precise_starts;        // starting vectors compared with SATD
  int subpel_rounds;         // repetitions of the half and quarter pel steps
  int bi_rounds;             // refinements of one vector of a bidirectional pair
  float split_threshold;     // partitions are searched above this cost (in bits)
  float split_gain;          // ...and coded if four separate 8x8s cost less than this fraction
  int intra_modes;           // luma modes coded per block
  float intra_threshold;     // intra is considered above this cost (in bits)
  int block32_coded;         // 32x32 candidates coded to compare their real cost
};
extern const Effort EFFORT[4];  // [FrameType]

struct FrameEncoder {
  CodecState& codec;
  const Picture& source;
  const int W, H;
  double cycle_weight = 0;  // bits / thousand cycles

  // Per-frame settings (set up in encode)
  int type, qstep;
  Effort effort;
  float step;               // qstep, in pixel units
  float lambda;             // price of a bit in SSE terms
  float sqrt_lambda;        // price of a bit in SAD/SATD terms
  double cycle_lambda = 0;  // price of a cycle in SSE terms
  double tile_cycles = 0;   // what reading one more tile adds to the frame's time on this board, in such cycles
  Contexts* c;
  // The headers of an MB row go into the bitstream before the residual of the row above it, so that the decoder
  // knows early which pixels of the reference frames it will need.
  struct RowBits {
    BitRecorder header, residual;
  };
  vector<RowBits> row_bits;
  const Picture* refs[2];
  struct {
    const u8* plane[3];  // Y, U, V
  } ref_planes[2];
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
  vector<u8> block32_grid;           // Block32 per 2x2 MBs
  vector<MbChoice> chosen;           // per MB column: choice made ahead of writing it...
  vector<char> is_chosen;            // ...if there is one
  vector<MbChoice> block32_lower;    // the same for the lower MBs of 32x32 blocks
  vector<int> tile_stamp;            // per tile of the reference frames: the last MB that used it, from 1
  DecoderWork work;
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
  template <class Writer, class Choice>  // Choice: MbChoice or InterCandidate
  void write_header(Writer& w, const Choice& mb, int mx, int my, MotionInfo* m);
  void write_residual(const MbChoice& mb, int mx, int my);
  void choose_macroblock(MbChoice& best, int mx, int my);
  void store_macroblock(const MbChoice& mb, int mx, int my);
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
    bool merge;
    static const bool skip = false, intra = false;  // for write_header
    int merge_index, partition;
    MotionInfo motion[4];
    float bits;    // header
    float satd;
    float cost;    // preliminary SATD-scale cost
    double cycles;  // of the prediction
    alignas(16) u8 luma[256];
  };
  InterCandidate candidates[4 + 3 + 3];  // merge, 16x16, partitioned
  int candidate_count;
  float mode_tree_bits[NMODE], predicted_mode_bits[2];  // try_intra: bits of the luma modes

  // Coefficient bit costs; they stay valid until the next MB is written.
  CoefCosts coef_cost_tables[4];
  bool coef_costs_valid[4];
  const CoefCosts& coef_costs(int cls) {
    if (!coef_costs_valid[cls]) coef_cost_tables[cls].build(*c, cls);
    coef_costs_valid[cls] = true;
    return coef_cost_tables[cls];
  }

  BlockResult code_block(const u8* src, int src_stride, const u8* pred, int pred_stride, int log2n, int cls,
                         BitModel& cbf, int16_t* levels);
  float code_chroma(MbChoice& mb, int mx, int my, bool luma_coded);
  float code_inter_luma(const MbChoice& mb, MbChoice& out, int mx, int my, float limit);
  float code_inter_residual(MbChoice& mb, int mx, int my, float limit, int first_tx);
  bool residual_vanishes(const MbChoice& mb, int mx, int my);
  float code_intra_block(MbChoice& mb, int k, int mx, int my);
  bool intra_may_win(int mx, int my);
  void try_intra(MbChoice& best, int mx, int my, MotionInfo* m);
  void try_inter(MbChoice& best, int mx, int my, MotionInfo* m);
  template <class Choice>
  float header_bits(const Choice& mb, int mx, int my, MotionInfo* m);

  // block32.cpp
  struct Block32Candidate {
    bool merge;
    int merge_index;
    MotionInfo motion;
    int satd[4];  // per MB
    float cost;   // preliminary, SATD scale
  };
  template <class Writer>
  void write_block32(Writer& w, int kind, bool merge, int merge_index, const MotionInfo& motion, int mx, int my);
  BitModel& block32_residual_model(int mx, int my);
  Block32Candidate rate_block32(bool merge, int merge_index, const MotionInfo& motion, int mx, int my);
  void refine_block32(Block32Candidate& candidate, int mx, int my);
  bool code_block32_skip(Block32Choice& block, const Block32Candidate& candidate, int mx, int my);
  void code_block32(Block32Choice& best, const Block32Candidate& candidate, int mx, int my);
  void choose_block32(int mx, int my);
  bool encode_block32_row(int mx, int my);

  // motion_search.cpp
  template <class F>
  void each_tile(const MotionInfo& motion, int x, int y, int w, int h, F visit);
  DecoderWork fetch(const MotionInfo& motion, int x, int y, int w, int h);
  DecoderWork fetch(const MotionInfo* motion, int mx, int my);
  double cycles_fetch(const DecoderWork& work) const { return work.cycles + work.tiles * tile_cycles; }
  void mark_tiles(const MotionInfo* motion, int mx, int my);
  void predict_luma(const MotionInfo* m, int mx, int my, u8* out);
  void predict_chroma(const MotionInfo* m, int mx, int my, u8* U, u8* V);
  Mv clamp_mv(int x, int y, int w, int h, Mv mv) const;
  void build_cycle_cost();
  float motion_cycle_cost(Mv mv, int w, int h) const {
    return cycle_cost[(w == 8) + 2 * (h == 8)][(mv.y & 7) * 8 + (mv.x & 7)];
  }
  int cached_cost(MotionCostCache& cache, bool precise, int list, int px, int py, int bx, int by, int w, int h, Mv mv,
                  const u8* other);
  float search_motion(int list, int px, int py, int bx, int by, int w, int h, Mv pred, const vector<Mv>& candidates,
                      Mv& best, const u8* other = nullptr);
  void add_candidate(InterCandidate& candidate, int mx, int my, MotionInfo* m);
  void collect_merge_candidates(int mx, int my, MotionInfo* m);
  void collect_searched_candidates(int mx, int my, MotionInfo* m);
  MotionInfo refine_bidirectional(MotionInfo motion, int px, int py, const MotionInfo* m);
};

// For non-merge inter MBs also fills the `m` grid: the next partition's prediction looks at the previous.
template <class Writer, class Choice>
void FrameEncoder::write_header(Writer& w, const Choice& mb, int mx, int my, MotionInfo* m) {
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
    write_merge_index(w, c->merge_index, mb.merge_index);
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

// Bit cost of the header. write_header may modify the grid, so the previous state is restored.
template <class Choice>
float FrameEncoder::header_bits(const Choice& mb, int mx, int my, MotionInfo* m) {
  MotionInfo saved[4] = {m[0], m[1], m[mi_stride], m[mi_stride + 1]};
  BitEstimator e;
  write_header(e, mb, mx, my, m);
  m[0] = saved[0];
  m[1] = saved[1];
  m[mi_stride] = saved[2];
  m[mi_stride + 1] = saved[3];
  return e.bits;
}
