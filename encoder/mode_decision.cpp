#include "frame_encoder.h"
#include "metrics.h"

// ---- Residual coding ---------------------------------------------------------------------------

// Quantize one transform block and compare with leaving it empty.
FrameEncoder::BlockResult FrameEncoder::code_block(const u8* src, int src_stride, const u8* pred, int pred_stride, int log2n,
                       int cls, BitModel& cbf, int16_t* levels) {
  alignas(16) int16_t diff[256], coefs[256];
  const float energy = residual_energy(src, src_stride, pred, pred_stride, log2n, diff);
  const float threshold = zero_threshold(step, lambda) * step;
  if (energy <= threshold * threshold) return {energy + lambda * bit_cost(cbf, 0), -1, energy};
  forward_dct(diff, log2n, coefs);
  int last;
  float coded = quantize_rdo(coefs, log2n, step, lambda, energy, coef_costs(cls), levels, last);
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
float FrameEncoder::code_inter_residual(MbChoice& mb, int mx, int my, float limit, int first_tx) {
  float best_cost = limit;
  MbChoice trials[2];
  int kept = 0, best_tx = -1;  // trials[kept] holds the best size so far
  auto try_size = [&](int tx) {
    MbChoice& trial = trials[1 - kept];
    trial.tx = tx;
    trial.clear_residual();
    const float cost = code_inter_luma(mb, trial, mx, my, best_cost);
    if (cost < best_cost) {
      best_cost = cost;
      best_tx = tx;
      kept = 1 - kept;
    }
    return cost;
  };
  if (first_tx && try_size(first_tx) >= limit) return INFINITE_COST;
  float cost = try_size(0);
  if (first_tx == 0 && cost >= limit && limit < INFINITE_COST) return INFINITE_COST;
  // 16x16 already almost perfect: smaller sizes are not tried
  if (first_tx != 0 || !(best_tx == 0 && trials[kept].last[0] < 0 && cost < lambda * 3)) {
    if (first_tx != 1) cost = try_size(1);
    // no 4x4 if the cost grows as the transform shrinks
    if (first_tx != 2 && !(best_tx == 0 && cost > best_cost)) try_size(2);
  }
  if (best_tx < 0) return INFINITE_COST;

  mb.tx = best_tx;
  memcpy(mb.levels, trials[kept].levels, 256 * sizeof(int16_t));
  memcpy(mb.last, trials[kept].last, 16 * sizeof(int));
  MbChoice& best = mb;
  bool any = false;
  const int log2n = 4 - best.tx, n = 1 << log2n;
  for (int k = 0; k < (1 << (2 * best.tx)); k++) {
    const BlockPosition pos = block_position(best.tx, k);
    if (best.last[k] >= 0) any = true;
    reconstruct_block(best.levels + k * n * n, best.last[k], log2n, qstep,
                      best.Y + pos.y * 16 + pos.x, 16);
  }
  return best_cost + code_chroma(best, mx, my, any);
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
  float mode_bits[NMODE];
  for (int mode = 0; mode < NMODE; mode++) mode_bits[mode] = mode_tree_bits[mode];
  const int second = above != left ? above : left == MODE_DC ? MODE_PLANAR : MODE_DC;  // as in write_intra_mode
  mode_bits[left] = predicted_mode_bits[0];
  mode_bits[second] = predicted_mode_bits[1];
  struct Candidate {
    float cost;
    int mode;
  } candidates[NMODE];
  alignas(16) u8 predictions[NMODE][256];
  for (int mode = 0; mode < NMODE; mode++) {
    const u8* pred = predictions[mode];
    intra_predict(edge, mode, n, log2n, predictions[mode], 16);
    int distortion = n == 4 ? satd4x4(src, W, pred, 16) : satd(src, W, pred, 16, n, n);
    candidates[mode] = {distortion + sqrt_lambda * mode_bits[mode], mode};
  }
  std::sort(candidates, candidates + NMODE,
            [](const Candidate& a, const Candidate& b) { return a.cost < b.cost; });

  // ...and actually code the best few.
  float best_cost = INFINITE_COST;
  int best_last = -1, best_mode = 0;
  int16_t best_levels[256];
  for (int t = 0; t < std::min(effort.intra_modes, tx == 2 ? 3 : 4); t++) {
    const int mode = candidates[t].mode;
    int16_t levels[256];
    BlockResult r = code_block(src, W, predictions[mode], 16, log2n, cls,
                               c->cbf_luma[tx == 2 ? 3 : tx], levels);
    float cost = r.cost + lambda * mode_bits[mode];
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

// Could intra beat the best inter candidate? Compares preliminary SATD-scale costs; the intra one uses 8x8
// blocks predicted from the source's own neighbors, plus a margin for the mode bits.
bool FrameEncoder::intra_may_win(int mx, int my) {
  const float limit = 1.1f * inter_estimate - 20 * sqrt_lambda;
  const u8* src = source_at(0, mx, my);
  float total = 0;
  for (int k = 0; k < 4 && total < limit; k++) {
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
  return total < limit;
}

// Try coding the MB as intra; if cheaper than `best`, replace it.
void FrameEncoder::try_intra(MbChoice& best, int mx, int my, MotionInfo* m) {
  const bool has_left = mx > 0, has_top = my > 0, has_tr = has_top && mx + 1 < codec.mbw;
  const u8* recon_y = recon->plane(0) + my * 16 * W + mx * 16;
  u8 saved_modes[16];
  for (int i = 0; i < 16; i++) saved_modes[i] = mode_grid[(my * 4 + i / 4) * (W / 4) + mx * 4 + i % 4];

  for (int mode = 0; mode < NMODE; mode++) {
    BitEstimator e;
    e.bit(c->mode_predicted[0], 0);
    write_tree(e, c->mode_tree, 4, mode);
    mode_tree_bits[mode] = e.bits;
  }
  for (int i = 0; i < 2; i++) predicted_mode_bits[i] = bit_cost(c->mode_predicted[0], 1) + bit_cost(c->mode_predicted[1], i);

  // Luma: the cheapest of the three transform sizes
  MbChoice luma;
  float luma_cost = best.cost;  // more than that for luma alone is of no use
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
    const float previous = luma_cost;
    if (cost < luma_cost) {
      luma_cost = cost;
      luma = trial;
      for (int y = 0; y < 16; y++) memcpy(luma.Y + y * 16, recon_y + y * W, 16);
    }
    for (int i = 0; i < 16; i++) mode_grid[(my * 4 + i / 4) * (W / 4) + mx * 4 + i % 4] = saved_modes[i];
    if (tx == 1 && cost > previous) break;
  }

  if (!luma.intra) return;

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

// Would every coefficient of the 16x16 luma and 8x8 chroma transforms be quantized to zero?
bool FrameEncoder::residual_vanishes(const MbChoice& mb, int mx, int my) {
  const float threshold = zero_threshold(step, lambda) * step;
  auto vanishes = [&](const u8* src, int src_stride, const u8* pred, int log2n) {
    alignas(16) int16_t diff[256], coefs[256];
    if (residual_energy(src, src_stride, pred, 1 << log2n, log2n, diff) <= threshold * threshold) return true;
    forward_dct(diff, log2n, coefs);
    int largest = 0;
    for (int i = 0; i < 1 << (2 * log2n); i++) largest = std::max<int>(largest, abs(coefs[i]));
    return largest <= threshold * (1 << COEF_BITS);
  };
  return vanishes(source_at(0, mx, my), W, mb.Y, 4) && vanishes(source_at(1, mx, my), W / 2, mb.U, 3) &&
         vanishes(source_at(2, mx, my), W / 2, mb.V, 3);
}

void FrameEncoder::try_inter(MbChoice& best, int mx, int my, MotionInfo* m) {
  int order[sizeof candidates / sizeof *candidates];
  auto sort_candidates = [&] {
    for (int i = 0; i < candidate_count; i++) order[i] = i;
    std::sort(order, order + candidate_count, [&](int a, int b) { return candidates[a].cost < candidates[b].cost; });
  };
  auto make_choice = [&](const InterCandidate& candidate) {
    MbChoice mb;
    mb.merge = candidate.merge;
    mb.merge_index = candidate.merge_index;
    mb.partition = candidate.partition;
    memcpy(mb.motion, candidate.motion, sizeof mb.motion);
    memcpy(mb.Y, candidate.luma, 256);
    predict_chroma(mb.motion, mx, my, mb.U, mb.V);
    mb.clear_residual();
    return mb;
  };
  auto cost_of_skip = [&](MbChoice& mb, double prediction_cycles) {
    mb.skip = true;
    const float bits = header_bits(mb, mx, my, m);
    return sse(source_at(0, mx, my), W, mb.Y, 16, 16, 16) + sse(source_at(1, mx, my), W / 2, mb.U, 8, 8, 8) +
           sse(source_at(2, mx, my), W / 2, mb.V, 8, 8, 8) + lambda * bits + cycle_lambda * prediction_cycles;
  };

  // If the best merge candidate leaves nothing worth coding, take it without searching for motion.
  candidate_count = 0;
  collect_merge_candidates(mx, my, m);
  sort_candidates();
  const InterCandidate& merge = candidates[order[0]];
  inter_estimate = merge.cost;
  if (merge.satd < sqrt_lambda * 100) {
    MbChoice mb = make_choice(merge);
    if (residual_vanishes(mb, mx, my)) {
      mb.cost = cost_of_skip(mb, merge.cycles);
      best = mb;
      return;
    }
  }

  collect_searched_candidates(mx, my, m);
  sort_candidates();

  // Fully code the candidates with the best preliminary cost; merge candidates are also tried as skip.
  inter_estimate = candidates[order[0]].cost;
  const float limit = inter_estimate * effort.candidate_range + sqrt_lambda * 2;
  int fully_coded = 0;
  for (int i = 0; i < candidate_count; i++) {
    const InterCandidate& candidate = candidates[order[i]];
    const bool code_fully = fully_coded < effort.fully_coded && candidate.cost < limit;
    if (!code_fully && !candidate.merge) continue;
    MbChoice mb = make_choice(candidate);
    if (candidate.merge) {
      mb.cost = cost_of_skip(mb, candidate.cycles);
      if (mb.cost < best.cost) best = mb;
      if (best.skip && best.cost < lambda * 16) break;  // coding a residual cannot beat this
      mb.skip = false;
    }
    if (code_fully) {
      fully_coded++;
      const float fixed_cost = lambda * candidate.bits + cycle_lambda * candidate.cycles;
      mb.cost = fixed_cost + code_inter_residual(mb, mx, my, best.cost - fixed_cost, best.skip || fully_coded == 1 ? 0 : best.tx);
      if (mb.cost < best.cost) best = mb;
    }
  }
}
