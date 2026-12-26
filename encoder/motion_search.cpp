#include "frame_encoder.h"
#include "metrics.h"

void FrameEncoder::predict_inter(MbChoice& mb, int mx, int my) {
  const MotionInfo* m = mb.motion;
  if (same_motion(m[0], m[1]) && same_motion(m[0], m[2]) && same_motion(m[0], m[3])) {
    predict_part(ref_planes, W, H, m[0], mx * 16, my * 16, 16, 16, (PixelWord*)mb.Y, 4,
                 (PixelWord*)mb.U, (PixelWord*)mb.V, 2, scratch);
    return;
  }
  for (int i = 0; i < 4; i++) {
    const int bx = i & 1, by = i >> 1;
    const int chroma_offset = by * 32 + bx * 4;
    predict_part(ref_planes, W, H, m[i], mx * 16 + bx * 8, my * 16 + by * 8, 8, 8,
                 (PixelWord*)(mb.Y + by * 128 + bx * 8), 4, (PixelWord*)(mb.U + chroma_offset),
                 (PixelWord*)(mb.V + chroma_offset), 2, scratch);
  }
}

// Approximate bit cost of a vector difference
static float mvd_bits(int diff) {
  diff = abs(diff);
  return diff ? 2.2f + 1.7f * (31 - __builtin_clz(diff)) : 0.6f;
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
    const u8* p = refs[list]->predicted(px, py, mv.x, mv.y);
    int stride = refs[list]->quarter_stride;
    alignas(16) u8 average[256];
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
  auto try_mv = [&](Mv mv, bool precise) {
    mv = clamp_mv(x, y, w, h, mv);
    const float rate = sqrt_lambda * (mvd_bits(mv.x - pred.x) + mvd_bits(mv.y - pred.y)) +
                       (precise ? motion_cycle_cost(mv, w, h) : 0);
    if (rate >= best_cost) return;
    MotionCostCache& cache = other ? bi_cache : precise ? satd_cache[list] : sad_cache[list];
    const float cost = rate + cached_cost(cache, precise, list, px, py, bx, by, w, h, mv, other);
    if (cost < best_cost) {
      best_cost = cost;
      best = mv;
    }
  };

  // Full-pel: start from the candidates, scan 8 neighbors (SAD). Step goes from 8 pixels to 1 at 16x16;
  // smaller blocks start from the 16x16 result, so 1 pixel is enough for them.
  if (!other) {
    for (Mv mv : candidates) try_mv({(mv.x + 2) & ~3, (mv.y + 2) & ~3}, false);
    static const Mv directions[8] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
    for (int size = w + h == 32 ? 32 : 4; size >= 4; size >>= 1)
      for (int iteration = 0; iteration < 8; iteration++) {
        const Mv center = best;
        for (Mv d : directions) try_mv({center.x + d.x * size, center.y + d.y * size}, false);
        if (center.x == best.x && center.y == best.y) break;
      }
  }

  // Half and quarter pel (SATD)
  best_cost = INFINITE_COST;
  try_mv(best, true);
  if (!other)
    for (Mv mv : candidates) try_mv(mv, true);
  for (int size = 2; size; size >>= 1)
    for (int iteration = 0; iteration < 3; iteration++) {
      const Mv center = best;
      for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++)
          if (dx || dy) try_mv({center.x + dx * size, center.y + dy * size}, true);
      if (center.x == best.x && center.y == best.y) break;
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

// Collect merge candidates, 16x16 (uni and bi) and partitioned options with preliminary costs.
vector<FrameEncoder::InterCandidate> FrameEncoder::collect_inter_candidates(int mx, int my, MotionInfo* m) {
  const u8* src = source_at(0, mx, my);
  const int px = mx * 16, py = my * 16;
  vector<InterCandidate> result;
  result.reserve(24);
  auto add = [&](MbChoice& mb) {
    predict_inter(mb, mx, my);
    float bits = header_bits(mb, mx, my, m);
    float cost = satd(src, W, mb.Y, 16, 16, 16) + sqrt_lambda * bits +
                 (cycle_lambda > 0 ? cycle_lambda / lambda * sqrt_lambda * cycles_prediction(mb.motion) : 0);
    result.push_back({mb, cost});
  };
  auto add_whole = [&](const MotionInfo& motion) {
    MbChoice mb;
    for (auto& k : mb.motion) k = motion;
    add(mb);
  };

  // Merge
  MotionInfo merge[4];
  merge_list(m, mi_stride, type != FRAME_P, merge);
  for (int i = 0; i < 4; i++) {
    bool duplicate = false;
    for (int k = 0; k < i; k++) duplicate |= same_motion(merge[k], merge[i]);
    if (duplicate) continue;
    MbChoice mb;
    mb.merge = true;
    mb.merge_index = i;
    for (auto& k : mb.motion) k = merge[i];
    add(mb);
  }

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
    for (int i = 0; i < 4; i++)
      if (merge[i].ref == l || merge[i].ref == REF_BI) starts[l].push_back({merge[i].mv[l][0], merge[i].mv[l][1]});
    starts[l].push_back((*coarse[l])[my * codec.mbw + mx]);
    mv_pred(m, mi_stride, 0, 0, 2, l, pred[l].x, pred[l].y);
    starts[l].push_back(pred[l]);
    search(l, 0);
  }
  for (int l = 0; l < list_count; l++) add_whole(make_motion(l, 0));
  if (list_count == 2) add_whole(refine_bidirectional(make_motion(REF_BI, 0), px, py, m));

  // If the whole MB already fits well, the header bits of splitting are not won back.
  float whole_cost = INFINITE_COST;
  for (const auto& candidate : result) whole_cost = std::min(whole_cost, candidate.cost);
  if (whole_cost < sqrt_lambda * 50) return result;

  // Four 8x8s first; if even their sum cannot beat 16x16, 16x8 and 8x16 are not searched.
  float quarters_cost = 0;
  for (int k = 5; k < 9; k++) {
    for (int l = 0; l < list_count; l++) {
      if (k == 5) {
        pred[l] = best_mv[l][0];
        starts[l].push_back(best_mv[l][0]);
      }
      search(l, k);
    }
    quarters_cost += single_cost(k);
  }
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
      const u8* p0 = refs[0]->predicted(px + b.x, py + b.y, mv0.x, mv0.y);
      const u8* p1 = refs[1]->predicted(px + b.x, py + b.y, mv1.x, mv1.y);
      const int stride0 = refs[0]->quarter_stride, stride1 = refs[1]->quarter_stride;
      alignas(16) u8 average[256];
      average16(average, p0, stride0, p1, stride1, b.w, b.h);
      float bi_cost = satd(src + b.y * W + b.x, W, average, 16, b.w, b.h) + sqrt_lambda * 8 +
                      motion_cycle_cost(mv0, b.w, b.h) + motion_cycle_cost(mv1, b.w, b.h);
      if (bi_cost < best_cost[ref][k]) ref = REF_BI;
    }
    return make_motion(ref, k);
  };
  if (try_halves) {
    MbChoice mb;
    mb.partition = 1;
    mb.motion[0] = mb.motion[1] = pick(1);
    mb.motion[2] = mb.motion[3] = pick(2);
    if (!same_motion(mb.motion[0], mb.motion[2])) add(mb);
  }
  if (try_halves) {
    MbChoice mb;
    mb.partition = 2;
    mb.motion[0] = mb.motion[2] = pick(3);
    mb.motion[1] = mb.motion[3] = pick(4);
    if (!same_motion(mb.motion[0], mb.motion[1])) add(mb);
  }
  {
    MbChoice mb;
    mb.partition = 3;
    for (int i = 0; i < 4; i++) mb.motion[i] = pick(5 + i);
    add(mb);
  }
  return result;
}

// Bidirectional 16x16: keep one vector fixed and refine the other, in turn.
MotionInfo FrameEncoder::refine_bidirectional(MotionInfo motion, int px, int py, const MotionInfo* m) {
  Mv pred[2];
  for (int l = 0; l < 2; l++) mv_pred(m, mi_stride, 0, 0, 2, l, pred[l].x, pred[l].y);
  for (int iteration = 0; iteration < 4; iteration++) {
    const int l = iteration & 1, o = 1 - l;
    alignas(16) u8 other[256];
    const u8* p = refs[o]->predicted(px, py, motion.mv[o][0], motion.mv[o][1]);
    for (int y = 0; y < 16; y++) memcpy(other + y * 16, p + y * refs[o]->quarter_stride, 16);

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
