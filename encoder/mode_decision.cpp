#include "frame_encoder.h"
#include "metrics.h"

// ---- Residual coding ---------------------------------------------------------------------------

// Quantize one transform block and compare with leaving it empty.
FrameEncoder::BlockResult FrameEncoder::code_block(const u8* src, int src_stride, const u8* pred, int pred_stride, int log2n,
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
float FrameEncoder::code_chroma(MbChoice& mb, int mx, int my, bool luma_coded) {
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
float FrameEncoder::code_inter_luma(const MbChoice& mb, MbChoice& out, int mx, int my, float limit) {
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
float FrameEncoder::code_inter_residual(MbChoice& mb, int mx, int my, float limit) {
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

// ---- Intra ---------------------------------------------------------------------------------------

// Choose a luma block's mode, write reconstruction to `recon` and mode to the grid. Returns the cost.
float FrameEncoder::code_intra_block(MbChoice& mb, int k, int mx, int my) {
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
float FrameEncoder::estimate_intra(int mx, int my) {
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
void FrameEncoder::try_intra(MbChoice& best, int mx, int my, MotionInfo* m) {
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

// ---- Inter ---------------------------------------------------------------------------------------

// Bit cost of the header. write_header may modify the grid, so the previous state is restored.
float FrameEncoder::header_bits(const MbChoice& mb, int mx, int my, MotionInfo* m) {
  MotionInfo saved[4] = {m[0], m[1], m[mi_stride], m[mi_stride + 1]};
  BitEstimator e;
  write_header(e, mb, mx, my, m);
  m[0] = saved[0];
  m[1] = saved[1];
  m[mi_stride] = saved[2];
  m[mi_stride + 1] = saved[3];
  return e.bits;
}

void FrameEncoder::try_inter(MbChoice& best, int mx, int my, MotionInfo* m) {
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
