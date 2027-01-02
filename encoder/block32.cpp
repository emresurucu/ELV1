// 32x32 blocks: four MBs that share one motion. The bitstream goes MB row by MB row, so the motion is written with the
// upper two MBs and the lower two only add their residuals.
//
// The four MBs are first chosen separately, the lower two before their final neighbors are known. If a joint
// motion is cheaper than the sum, it is taken; if not, the upper two are used as they are and the lower two are chosen
// again in their own row.
#include "frame_encoder.h"
#include "metrics.h"

// A joint motion is not tried if its preliminary cost exceeds that of the separate MBs by this factor.
static const float RANGE = 1.25f;

template <class Writer>
void FrameEncoder::write_block32(Writer& w, int kind, bool merge, int merge_index, const MotionInfo& motion, int mx,
                                 int my) {
  const u8* above = &block32_grid[(my / 2 + 1) * (codec.mbw / 2 + 1) + mx / 2 + 1] - (codec.mbw / 2 + 1);
  const u8* here = above + codec.mbw / 2 + 1;
  w.bit(c->block32[(here[-1] != 0) + (above[0] != 0)], kind != BLOCK32_NONE);
  if (kind == BLOCK32_NONE) return;
  w.bit(c->block32_coded, kind == BLOCK32_CODED);
  if (kind == BLOCK32_CODED) w.bit(c->block32_merge, merge);
  if (merge) write_merge_index(w, c->block32_merge_index, merge_index);
  else       write_part_motion(w, *c, motion_at(mx, my), mi_stride, 0, 0, 4, motion, type);
}

BitModel& FrameEncoder::block32_residual_model(int mx, int my) {
  const int index = my * codec.mbw + mx;
  return c->block32_residual[(mx ? skip_grid[index - 1] : 0) + (my ? skip_grid[index - codec.mbw] : 0)];
}

FrameEncoder::Block32Candidate FrameEncoder::rate_block32(bool merge, int merge_index, const MotionInfo& motion, int mx,
                                                          int my) {
  Block32Candidate candidate = {merge, merge_index, motion};
  int total = 0;
  const MotionInfo all[4] = {motion, motion, motion, motion};
  for (int i = 0; i < 4; i++) {
    alignas(16) u8 luma[256];
    predict_luma(all, mx + (i & 1), my + (i >> 1), luma);
    total += candidate.satd[i] = satd(source_at(0, mx + (i & 1), my + (i >> 1)), W, luma, 16, 16, 16);
  }
  BitEstimator e;
  write_block32(e, BLOCK32_CODED, merge, merge_index, motion, mx, my);
  candidate.cost = total + sqrt_lambda * e.bits +
                   float(cycle_lambda / lambda * sqrt_lambda * (4 * cycles_prediction(all) + 2 * cycles_fetch(fetch(motion, mx * 16, my * 16, 32, 16))));
  return candidate;
}

// Quarter pel steps around the vectors, on the whole 32x32
void FrameEncoder::refine_block32(Block32Candidate& best, int mx, int my) {
  for (int size = 2; size >= 1; size--)
    for (int l = first_list(best.motion); l <= last_list(best.motion); l++) {
      const MotionInfo center = best.motion;
      for (int i = 0; i < 4; i++) {
        MotionInfo motion = center;
        motion.mv[l][i >> 1] += i & 1 ? size : -size;
        const Mv mv = {motion.mv[l][0], motion.mv[l][1]}, inside = clamp_mv(mx * 16, my * 16, 32, 32, mv);
        if (mv.x != inside.x || mv.y != inside.y) continue;
        const Block32Candidate moved = rate_block32(false, 0, motion, mx, my);
        if (moved.cost < best.cost) best = moved;
      }
    }
}

// Try coding the block with the motion of `candidate`; if cheaper than `best`, replace it.
void FrameEncoder::code_block32(Block32Choice& best, const Block32Candidate& candidate, int mx, int my) {
  Block32Choice block;
  block.merge = candidate.merge;
  block.merge_index = candidate.merge_index;
  block.motion = candidate.motion;
  for (auto& mb : block.mb)
    for (auto& motion : mb.motion) motion = block.motion;

  BitEstimator coded_header, skip_header;
  write_block32(coded_header, BLOCK32_CODED, block.merge, block.merge_index, block.motion, mx, my);
  const float cycle_cost = cycle_lambda * (4 * cycles_prediction(block.mb[0].motion) +
                                           2 * cycles_fetch(fetch(block.motion, mx * 16, my * 16, 32, 16)));
  float coded_cost = cycle_cost + lambda * coded_header.bits, skip_cost = INFINITE_COST;
  if (block.merge) {
    write_block32(skip_header, BLOCK32_SKIP, true, block.merge_index, block.motion, mx, my);
    skip_cost = cycle_cost + lambda * skip_header.bits;
  }

  MbChoice predicted[4];
  for (int i = 0; i < 4 && std::min(coded_cost, skip_cost) < best.cost; i++) {
    const int x = mx + (i & 1), y = my + (i >> 1);
    MbChoice& mb = block.mb[i];
    predict_luma(mb.motion, x, y, mb.Y);
    predict_chroma(mb.motion, x, y, mb.U, mb.V);
    mb.clear_residual();
    mb.skip = true;
    predicted[i] = mb;

    const float empty = sse(source_at(0, x, y), W, mb.Y, 16, 16, 16) + sse(source_at(1, x, y), W / 2, mb.U, 8, 8, 8) +
                        sse(source_at(2, x, y), W / 2, mb.V, 8, 8, 8);
    skip_cost += empty;
    BitModel& model = block32_residual_model(x, y);
    const float empty_cost = empty + lambda * bit_cost(model, 0), flag_cost = lambda * bit_cost(model, 1);
    mb.skip = false;
    const float residual_cost = flag_cost + code_inter_residual(mb, x, y, INFINITE_COST, 0);
    if (empty_cost <= residual_cost) mb = predicted[i];
    coded_cost += std::min(empty_cost, residual_cost);
    skip_grid[y * codec.mbw + x] = mb.skip;
  }
  block.kind = skip_cost <= coded_cost ? BLOCK32_SKIP : BLOCK32_CODED;
  block.cost = std::min(skip_cost, coded_cost);
  if (block.cost >= best.cost) return;
  if (block.kind == BLOCK32_SKIP)
    for (int i = 0; i < 4; i++) block.mb[i] = predicted[i];
  best = block;
}

// Skip the whole block if `candidate` leaves nothing worth coding in any of its MBs.
bool FrameEncoder::code_block32_skip(Block32Choice& block, const Block32Candidate& candidate, int mx, int my) {
  for (int satd : candidate.satd)
    if (satd >= sqrt_lambda * 100) return false;
  for (int i = 0; i < 4; i++) {
    const int x = mx + (i & 1), y = my + (i >> 1);
    MbChoice& mb = block.mb[i];
    for (auto& motion : mb.motion) motion = candidate.motion;
    predict_luma(mb.motion, x, y, mb.Y);
    predict_chroma(mb.motion, x, y, mb.U, mb.V);
    if (!residual_vanishes(mb, x, y)) return false;
    mb.clear_residual();
    mb.skip = true;
  }
  block.kind = BLOCK32_SKIP;
  block.merge = true;
  block.merge_index = candidate.merge_index;
  block.motion = candidate.motion;
  return true;
}

// (mx, my): upper left MB. Writes the header; the MBs chosen for the upper row go to `chosen`.
void FrameEncoder::choose_block32(int mx, int my) {
  for (bool& valid : coef_costs_valid) valid = false;
  vector<Block32Candidate> candidates;
  MotionInfo merge[4];
  merge_list(motion_at(mx, my), mi_stride, type != FRAME_P, merge, 3, 4);
  auto is_new = [&](const MotionInfo& motion) {
    for (auto& candidate : candidates)
      if (same_motion(candidate.motion, motion)) return false;
    return true;
  };
  auto by_cost = [](const Block32Candidate& a, const Block32Candidate& b) { return a.cost < b.cost; };
  for (int i = 0; i < 4; i++)
    if (is_new(merge[i])) candidates.push_back(rate_block32(true, i, merge[i], mx, my));
  std::stable_sort(candidates.begin(), candidates.end(), by_cost);

  // Motions of the MBs chosen separately are candidates too.
  Block32Candidate searched = {};
  searched.cost = INFINITE_COST;
  auto add_motion_of = [&](const MbChoice& mb) {
    if (mb.intra || mb.partition || !is_new(mb.motion[0])) return;
    candidates.push_back(rate_block32(false, 0, mb.motion[0], mx, my));
    if (candidates.back().cost < searched.cost) searched = candidates.back();
  };

  Block32Choice block;
  MbChoice separate[4];
  if (!code_block32_skip(block, candidates[0], mx, my)) {
    // The lower right MB looks at pixels that are not coded yet: use the source.
    if (mx + 2 < codec.mbw)
      for (int p = 0; p < 3; p++) {
        const int n = p ? 8 : 16, stride = recon->stride(p), offset = (my * n + n - 1) * stride + (mx + 2) * n;
        memcpy(recon->plane(p) + offset, source.plane(p) + offset, n);
      }
    BitEstimator e;
    write_block32(e, BLOCK32_NONE, false, 0, {}, mx, my);
    float separate_cost = lambda * e.bits, estimate = 0;
    bool may_win = true;
    for (int i = 0; i < 4 && may_win; i++) {
      const int x = mx + (i & 1), y = my + (i >> 1);
      choose_macroblock(separate[i], x, y);
      store_macroblock(separate[i], x, y);
      separate_cost += separate[i].cost;
      estimate += inter_estimate;
      add_motion_of(separate[i]);
      if (i == 1) {  // does any motion suit both upper MBs?
        may_win = false;
        for (auto& candidate : candidates) may_win |= candidate.satd[0] + candidate.satd[1] < estimate * RANGE;
      }
    }

    if (!may_win) {  // the lower MBs are chosen in their own row; until then this stands in for them
      separate[2] = separate[0];
      separate[3] = separate[1];
    }

    block.cost = separate_cost;
    const float limit = may_win ? estimate * RANGE : 0;
    if (searched.cost < limit) {
      refine_block32(searched, mx, my);
      if (is_new(searched.motion)) candidates.push_back(searched);
    }
    std::stable_sort(candidates.begin(), candidates.end(), by_cost);
    for (int i = 0; i < std::min<int>(candidates.size(), effort.block32_coded) && candidates[i].cost < limit; i++)
      code_block32(block, candidates[i], mx, my);
  }

  write_block32(row_bits[my].header, block.kind, block.merge, block.merge_index, block.motion, mx, my);
  block32_grid[(my / 2 + 1) * (codec.mbw / 2 + 1) + mx / 2 + 1] = block.kind;
  const MbChoice* final_choice = block.kind ? block.mb : separate;
  for (int i = 0; i < 4; i++) store_macroblock(final_choice[i], mx + (i & 1), my + (i >> 1));
  for (int i = 0; i < 2; i++) {
    chosen[mx + i] = final_choice[i];
    is_chosen[mx + i] = true;
    if (block.kind) block32_lower[mx + i] = final_choice[2 + i];
  }
}

// The part of a 32x32 block in MB row my; mx: its left MB, even. Returns false if the MBs are coded one by one.
bool FrameEncoder::encode_block32_row(int mx, int my) {
  if (mx + 1 >= codec.mbw || (my | 1) >= codec.mbh) return false;
  if (!(my & 1)) choose_block32(mx, my);
  const int kind = block32_grid[(my / 2 + 1) * (codec.mbw / 2 + 1) + mx / 2 + 1];
  if (kind == BLOCK32_NONE) return false;
  for (int x = mx; x < mx + 2; x++) {
    const MbChoice& mb = my & 1 ? block32_lower[x] : chosen[x];
    is_chosen[x] = false;
    if (kind == BLOCK32_CODED) row_bits[my].header.bit(block32_residual_model(x, my), !mb.skip);
    if (!mb.skip) write_residual(mb, x, my);
    work += fetch(mb.motion, x, my);
    mark_tiles(mb.motion, x, my);
    store_macroblock(mb, x, my);
    work.cycles += cycles_macroblock(mb);
  }
  return true;
}
