#include "frame_encoder.h"
#include "metrics.h"

// Luma prediction from the search planes: the same samples elv.h computes, without filtering again.
void FrameEncoder::predict_luma(const MotionInfo* m, int mx, int my, u8* out) {
  const bool whole = same_motion(m[0], m[1]) && same_motion(m[0], m[2]) && same_motion(m[0], m[3]);
  const int size = whole ? 16 : 8;
  for (int i = 0; i < (whole ? 1 : 4); i++) {
    const int x = mx * 16 + (i & 1) * 8, y = my * 16 + (i >> 1) * 8;
    u8* dst = out + (i >> 1) * 128 + (i & 1) * 8;
    alignas(16) u8 second[256];
    for (int l = first_list(m[i]); l <= last_list(m[i]); l++) {
      u8* target = l > first_list(m[i]) ? second : dst;
      const Mv mv = {m[i].mv[l][0], m[i].mv[l][1]}, inside = clamp_mv(x, y, size, size, mv);
      if (mv.x == inside.x && mv.y == inside.y) {
        const Picture::Samples s = refs[l]->predicted(x, y, mv.x, mv.y);
        const int S = refs[l]->search_stride;
        average16(target, s.a, S, s.b ? s.b : s.a, S, size, size);
      } else {  // merge candidates may point far outside
        mc_luma(ref_planes[l].plane[0], W, H, x, y, mv.x, mv.y, size, size, (PixelWord*)target, 4, scratch);
      }
    }
    if (m[i].ref == REF_BI) average16(dst, dst, 16, second, 16, size, size);
  }
}

void FrameEncoder::predict_chroma(const MotionInfo* m, int mx, int my, u8* U, u8* V) {
  const bool whole = same_motion(m[0], m[1]) && same_motion(m[0], m[2]) && same_motion(m[0], m[3]);
  const int size = whole ? 8 : 4;
  for (int i = 0; i < (whole ? 1 : 4); i++) {
    const int x = mx * 8 + (i & 1) * 4, y = my * 8 + (i >> 1) * 4, offset = (i >> 1) * 32 + (i & 1) * 4;
    for (int l = first_list(m[i]); l <= last_list(m[i]); l++)
      for (int p = 1; p < 3; p++) {
        PixelWord* dst = (PixelWord*)((p == 1 ? U : V) + offset);
        const bool second = l > first_list(m[i]);
        mc_chroma(ref_planes[l].plane[p], W / 2, H / 2, x, y, m[i].mv[l][0], m[i].mv[l][1], size, size,
                  second ? scratch.second : dst, second ? 4 : 2, scratch);
        if (second) average_into(scratch.second, 4, dst, 2, size, size);
      }
  }
}

// Approximate bit cost of a vector difference
static float mvd_bits(int diff) {
  static const float bits[16] = {0.6f, 2.2f, 3.9f, 5.6f, 7.3f, 9.0f, 10.7f, 12.4f, 14.1f, 15.8f, 17.5f, 19.2f, 20.9f, 22.6f};
  return bits[diff ? 32 - __builtin_clz(abs(diff)) : 0];
}

// Clip the vector so it stays inside the padded planes.
Mv FrameEncoder::clamp_mv(int x, int y, int w, int h, Mv mv) const {
  const int margin = Picture::PAD - 20;
  const int limit = 4092;  // the difference of two vectors must also be writable (write_mvd: at most 8191)
  auto clamp = [](int v, int low, int high) { return std::min(std::max(v, low), high); };
  return {clamp(mv.x, std::max(-limit, -(x + margin) * 4), std::min(limit, (W + margin - x - w) * 4)),
          clamp(mv.y, std::max(-limit, -(y + margin) * 4), std::min(limit, (H + margin - y - h) * 4))};
}

// SATD-scale price of motion compensation cycles; depends only on vector fraction and block size.
void FrameEncoder::build_cycle_cost() {
  for (int size = 0; size < 4; size++)
    for (int i = 0; i < 64; i++)
      cycle_cost[size][i] = !(cycle_lambda > 0) ? 0 : float(cycle_lambda / lambda * sqrt_lambda *
          cycles_motion(i & 7, i >> 3, size & 1 ? 8 : 16, size & 2 ? 8 : 16));
}

// sad or satd of a block, as a sum over 8x8s. (px, py) = MB, (bx, by) = block position within the MB.
int FrameEncoder::cached_cost(MotionCostCache& cache, bool precise, int list, int px, int py, int bx, int by, int w, int h,
                Mv mv, const u8* other) {
  MotionCostCache::Entry& e = cache.find(mv.x, mv.y);
  const int first = by / 8 * 2 + bx / 8;
  const int wanted = ((w == 16 ? 3 : 1) | (h == 16 ? (w == 16 ? 12 : 4) : 0)) << first;
  int missing = wanted & ~e.known;
  if (missing) {
    const u8* src = source.plane(0) + py * W + px;
    const Picture::Samples samples = refs[list]->predicted(px, py, mv.x, mv.y);
    const u8* p = samples.a;
    int stride = refs[list]->search_stride;
    alignas(16) u8 average[256];
    if (samples.b) {
      average16(average, p, stride, samples.b, stride, 16, 16);
      p = average;
      stride = 16;
    }
    if (other) {
      average16(average, p, stride, other, 16, 16, 16);
      p = average;
      stride = 16;
    }
    if (!precise && missing == 15) {
      sad_quads(src, W, p, stride, e.cost);
    } else {
      for (int i = 0; i < 4; i++) {
        if (!(missing >> i & 1)) continue;
        const int x = (i & 1) * 8, y = (i >> 1) * 8;
        const u8 *a = src + y * W + x, *b = p + y * stride + x;
        e.cost[i] = precise ? satd8x8(a, W, b, stride) : sad(a, W, b, stride, 8, 8);
      }
    }
    e.known |= missing;
  }
  int sum = 0;
  for (int i = 0; i < 4; i++)
    if (wanted >> i & 1) sum += e.cost[i];
  return sum;
}

// Find the best vector for block (bx, by, w, h) of the MB; returns its cost.
//   pred  : vector prediction (for the difference cost)
//   other : bidirectional search. The other list's prediction (stride 16); in this case only a fine
//           search around `best` is done.
float FrameEncoder::search_motion(int list, int px, int py, int bx, int by, int w, int h, Mv pred,
                    const vector<Mv>& candidates, Mv& best, const u8* other) {
  const int x = px + bx, y = py + by;
  float best_cost = INFINITE_COST;
  const Mv low = clamp_mv(x, y, w, h, {-32768, -32768}), high = clamp_mv(x, y, w, h, {32767, 32767});
  auto try_mv = [&](Mv mv, bool precise) {
    mv.x = std::min(std::max(mv.x, low.x), high.x);
    mv.y = std::min(std::max(mv.y, low.y), high.y);
    const float rate = sqrt_lambda * (mvd_bits(mv.x - pred.x) + mvd_bits(mv.y - pred.y)) +
                       (precise ? motion_cycle_cost(mv, w, h) : 0);
    if (rate >= best_cost) return INFINITE_COST;
    MotionCostCache& cache = other ? bi_cache : precise ? satd_cache[list] : sad_cache[list];
    const float cost = rate + cached_cost(cache, precise, list, px, py, bx, by, w, h, mv, other);
    if (cost < best_cost) {
      best_cost = cost;
      best = mv;
    }
    return cost;
  };

  // Full-pel: start from the candidates, scan 8 neighbors (SAD). The step goes from 2 pixels to 1 at 16x16;
  // smaller blocks start from the 16x16 result, so 1 pixel is enough for them.
  if (!other) {
    for (Mv mv : candidates) try_mv({(mv.x + 2) & ~3, (mv.y + 2) & ~3}, false);
    static const Mv directions[8] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
    for (int size = w + h == 32 ? 8 : 4; size >= 4; size >>= 1)
      for (int iteration = 0; iteration < 4; iteration++) {
        const Mv center = best;
        for (Mv d : directions) try_mv({center.x + d.x * size, center.y + d.y * size}, false);
        if (center.x == best.x && center.y == best.y) break;
      }
  }

  // Half and quarter pel (SATD): the 4 direct neighbors, then the diagonal between the better two
  best_cost = INFINITE_COST;
  try_mv(best, true);
  if (!other)
    for (int i = candidates.size(), left = effort.precise_starts; i-- > 0 && left-- > 0;) try_mv(candidates[i], true);
  for (int step = 0; step < 2 * effort.subpel_rounds; step++) {
    const int size = step < effort.subpel_rounds ? 2 : 1;
    const Mv center = best;
    float cost[4];
    static const Mv sides[4] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
    for (int i = 0; i < 4; i++) cost[i] = try_mv({center.x + sides[i].x * size, center.y + sides[i].y * size}, true);
    try_mv({center.x + (cost[0] < cost[1] ? -size : size), center.y + (cost[2] < cost[3] ? -size : size)}, true);
  }
  return best_cost;
}

// The 9 blocks searched for motion: 0 = 16x16, 1-2 = 16x8, 3-4 = 8x16, 5-8 = 8x8
struct SearchBlock {
  int x, y, w, h;
};
static const SearchBlock& search_block(int k) {
  static const SearchBlock blocks[9] = {
    {0, 0, 16, 16},
    {0, 0, 16, 8}, {0, 8, 16, 8},
    {0, 0, 8, 16}, {8, 0, 8, 16},
    {0, 0, 8, 8}, {8, 0, 8, 8}, {0, 8, 8, 8}, {8, 8, 8, 8},
  };
  return blocks[k];
}

// Visit the tiles of a block's prediction windows (elv_tiles.h): visit(stamp)
template <class F>
void FrameEncoder::each_tile(const MotionInfo& motion, int x, int y, int w, int h, F visit) {
  const int cols = W / 16, luma_tiles = cols * (H / 4), all = luma_tiles + cols * ((H / 2 + 3) / 4);
  for (int l = first_list(motion); l <= last_list(motion); l++) {
    const int mvx = motion.mv[l][0], mvy = motion.mv[l][1];
    int* stamps = &tile_stamp[refs[1] == refs[0] ? 0 : l * all];
    auto window = [&](int x0, int x1, int y0, int y1, int rows) {  // x in bytes; x1, y1 inclusive
      for (int ty = clamp_to(y0, rows) >> 2; ty <= clamp_to(y1, rows) >> 2; ty++)
        for (int tx = clamp_to(x0, W) >> 4; tx <= clamp_to(x1, W) >> 4; tx++) visit(stamps[ty * cols + tx]);
    };
    const int lx = x + (mvx >> 2), ly = y + (mvy >> 2), cx = (x / 2 + (mvx >> 3)) * 2, cy = y / 2 + (mvy >> 3);
    window(lx - (mvx & 3 ? 2 : 0), lx + w - 1 + (mvx & 3 ? 3 : 0), ly - (mvy & 3 ? 2 : 0), ly + h - 1 + (mvy & 3 ? 3 : 0), H);
    stamps += luma_tiles;
    window(cx, cx + w - 1 + (mvx & 7 ? 2 : 0), cy, cy + h / 2 - 1 + (mvy & 7 ? 1 : 0), H / 2);
  }
}

// Cost of bringing a block's reference pixels to internal RAM. The decoder still has those of the block before it.
double FrameEncoder::cycles_fetch(const MotionInfo& motion, int x, int y, int w, int h) {
  if (!cost_model.tile) return 0;
  const int row_start = y / 16 * codec.mbw + 1, oldest = std::max(row_start, row_start + x / 16 - 2);
  const MotionInfo* m = motion_at(x / 16, y / 16);
  int tiles = 0;
  each_tile(motion, x, y, w, h, [&](int& stamp) { tiles += stamp < oldest || stamp >= row_start + codec.mbw; });
  // A block with the motion of the MB on the left is predicted together with it.
  const bool joined = h == 16 && x && same_motion(m[-1], motion) && same_motion(m[-2], motion) &&
                      same_motion(m[mi_stride - 1], motion) && same_motion(m[mi_stride - 2], motion);
  return tiles * cost_model.tile + (joined ? 0 : 2 * (last_list(motion) - first_list(motion) + 1) * cost_model.patch);
}

double FrameEncoder::cycles_fetch(const MotionInfo* motion, int mx, int my) {
  const int x = mx * 16, y = my * 16;
  if (same_motion(motion[0], motion[1]) && same_motion(motion[0], motion[2]) && same_motion(motion[0], motion[3]))
    return cycles_fetch(motion[0], x, y, 16, 16);
  double sum = 0;
  for (int by = 0; by < 2; by++) {
    const MotionInfo* row = motion + by * 2;
    if (same_motion(row[0], row[1])) sum += cycles_fetch(row[0], x, y + by * 8, 16, 8);
    else for (int bx = 0; bx < 2; bx++) sum += cycles_fetch(row[bx], x + bx * 8, y + by * 8, 8, 8);
  }
  return sum;
}

void FrameEncoder::mark_tiles(const MotionInfo* motion, int mx, int my) {
  if (!cost_model.tile) return;
  const int now = my * codec.mbw + mx + 1;
  for (int i = 0; i < 4; i++)
    each_tile(motion[i], mx * 16 + (i & 1) * 8, my * 16 + (i >> 1) * 8, 8, 8, [&](int& stamp) { stamp = now; });
}

void FrameEncoder::add_candidate(InterCandidate& candidate, int mx, int my, MotionInfo* m) {
  predict_luma(candidate.motion, mx, my, candidate.luma);
  candidate.bits = header_bits(candidate, mx, my, m);
  candidate.cycles = cycles_prediction(candidate.motion) + cycles_fetch(candidate.motion, mx, my);
  candidate.satd = satd(source_at(0, mx, my), W, candidate.luma, 16, 16, 16);
  candidate.cost = candidate.satd + sqrt_lambda * candidate.bits + float(cycle_lambda / lambda * sqrt_lambda * candidate.cycles);
  candidate_count++;
}

void FrameEncoder::collect_merge_candidates(int mx, int my, MotionInfo* m) {
  MotionInfo merge[4];
  merge_list(m, mi_stride, type != FRAME_P, merge);
  for (int i = 0; i < 4; i++) {
    bool duplicate = false;
    for (int k = 0; k < i; k++) duplicate |= same_motion(merge[k], merge[i]);
    if (duplicate) continue;
    InterCandidate& candidate = candidates[candidate_count];
    candidate.merge = true;
    candidate.merge_index = i;
    candidate.partition = 0;
    for (auto& k : candidate.motion) k = merge[i];
    add_candidate(candidate, mx, my, m);
  }
}

// 16x16 (uni and bi) and partitioned options with preliminary costs. The merge candidates are already collected.
void FrameEncoder::collect_searched_candidates(int mx, int my, MotionInfo* m) {
  const u8* src = source_at(0, mx, my);
  const int px = mx * 16, py = my * 16, merge_count = candidate_count;
  auto add = [&](int partition, const MotionInfo (&motion)[4]) {
    InterCandidate& candidate = candidates[candidate_count];
    candidate.merge = false;
    candidate.merge_index = 0;
    candidate.partition = partition;
    for (int i = 0; i < 4; i++) candidate.motion[i] = motion[i];
    add_candidate(candidate, mx, my, m);
  };
  auto add_whole = [&](const MotionInfo& motion) {
    const MotionInfo all[4] = {motion, motion, motion, motion};
    add(0, all);
  };

  const int list_count = refs[1] == refs[0] ? 1 : 2;
  Mv best_mv[2][9], pred[2];
  float best_cost[2][9];
  vector<Mv> starts[2];
  auto search = [&](int l, int k) {
    const SearchBlock& b = search_block(k);
    best_cost[l][k] = search_motion(l, px, py, b.x, b.y, b.w, b.h, pred[l], starts[l], best_mv[l][k]);
  };
  auto single_cost = [&](int k) { return list_count == 2 ? std::min(best_cost[0][k], best_cost[1][k]) : best_cost[0][k]; };

  auto make_motion = [&](int ref, int k) {
    MotionInfo motion;
    motion.ref = ref;
    motion.residual = RESIDUAL_NONE;
    for (int l = 0; l < 2; l++) {
      const bool used = ref == REF_BI || ref == l;
      motion.mv[l][0] = used ? best_mv[l][k].x : 0;
      motion.mv[l][1] = used ? best_mv[l][k].y : 0;
    }
    return motion;
  };

  // 16x16
  for (int l = 0; l < list_count; l++) {
    sad_cache[l].clear();
    satd_cache[l].clear();
    starts[l].push_back({0, 0});
    for (int i = 0; i < merge_count; i++) {
      const MotionInfo& merge = candidates[i].motion[0];
      if (merge.ref == l || merge.ref == REF_BI) starts[l].push_back({merge.mv[l][0], merge.mv[l][1]});
    }
    starts[l].push_back(coarse[l]->mv[my * codec.mbw + mx]);
    mv_pred(m, mi_stride, 0, 0, 2, l, pred[l].x, pred[l].y);
    starts[l].push_back(pred[l]);
    search(l, 0);
  }
  for (int l = 0; l < list_count; l++) add_whole(make_motion(l, 0));
  if (list_count == 2) add_whole(refine_bidirectional(make_motion(REF_BI, 0), px, py, m));

  // If the whole MB already fits well, the header bits of splitting are not won back.
  float whole_cost = INFINITE_COST;
  for (int i = 0; i < candidate_count; i++) whole_cost = std::min(whole_cost, candidates[i].cost);
  if (whole_cost < sqrt_lambda * effort.split_threshold) return;

  // Four 8x8s first; if even their sum cannot beat 16x16, 16x8 and 8x16 are not searched.
  float quarters_cost = 0;
  for (int k = 5; k < 9; k++) {
    for (int l = 0; l < list_count; l++) {
      if (k == 5) {
        pred[l] = best_mv[l][0];
        starts[l].resize(2);  // the 16x16 result is a better start than the rest
        starts[l].push_back(best_mv[l][0]);
      }
      search(l, k);
    }
    quarters_cost += single_cost(k);
  }
  if (quarters_cost > whole_cost * effort.split_gain) return;
  const bool try_halves = quarters_cost < single_cost(0);
  for (int l = 0; l < list_count && try_halves; l++) {
    starts[l].assign(&best_mv[l][5], &best_mv[l][9]);
    starts[l].push_back(best_mv[l][0]);
    for (int k = 1; k < 5; k++) search(l, k);
  }

  // Partitions: best reference for each part (0, 1 or bidirectional)
  auto pick = [&](int k) {
    const SearchBlock& b = search_block(k);
    int ref = REF_LIST0;
    if (list_count == 2) {
      ref = best_cost[1][k] < best_cost[0][k];
      const Mv mv0 = best_mv[0][k], mv1 = best_mv[1][k];
      alignas(16) u8 average[256], second[256];
      const Picture::Samples s0 = refs[0]->predicted(px + b.x, py + b.y, mv0.x, mv0.y);
      const Picture::Samples s1 = refs[1]->predicted(px + b.x, py + b.y, mv1.x, mv1.y);
      const int S = refs[0]->search_stride;
      average16(average, s0.a, S, s0.b ? s0.b : s0.a, S, b.w, b.h);
      average16(second, s1.a, S, s1.b ? s1.b : s1.a, S, b.w, b.h);
      average16(average, average, 16, second, 16, b.w, b.h);
      float bi_cost = satd(src + b.y * W + b.x, W, average, 16, b.w, b.h) + sqrt_lambda * 8 +
                      motion_cycle_cost(mv0, b.w, b.h) + motion_cycle_cost(mv1, b.w, b.h);
      if (bi_cost < best_cost[ref][k]) ref = REF_BI;
    }
    return make_motion(ref, k);
  };
  if (try_halves) {
    const MotionInfo top = pick(1), bottom = pick(2), left = pick(3), right = pick(4);
    if (!same_motion(top, bottom)) add(1, {top, top, bottom, bottom});
    if (!same_motion(left, right)) add(2, {left, right, left, right});
  }
  add(3, {pick(5), pick(6), pick(7), pick(8)});
}

// Bidirectional 16x16: keep one vector fixed and refine the other, in turn.
MotionInfo FrameEncoder::refine_bidirectional(MotionInfo motion, int px, int py, const MotionInfo* m) {
  Mv pred[2];
  for (int l = 0; l < 2; l++) mv_pred(m, mi_stride, 0, 0, 2, l, pred[l].x, pred[l].y);
  for (int iteration = 0; iteration < effort.bi_rounds; iteration++) {
    const int l = iteration & 1, o = 1 - l;
    alignas(16) u8 other[256];
    const Picture::Samples s = refs[o]->predicted(px, py, motion.mv[o][0], motion.mv[o][1]);
    const int S = refs[o]->search_stride;
    average16(other, s.a, S, s.b ? s.b : s.a, S, 16, 16);

    Mv best = {motion.mv[l][0], motion.mv[l][1]};
    bi_cache.clear();
    search_motion(l, px, py, 0, 0, 16, 16, pred[l], {}, best, other);
    const bool changed = best.x != motion.mv[l][0] || best.y != motion.mv[l][1];
    motion.mv[l][0] = best.x;
    motion.mv[l][1] = best.y;
    if (iteration && !changed) break;
  }
  return motion;
}
