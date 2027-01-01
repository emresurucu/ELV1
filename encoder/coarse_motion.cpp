#include "coarse_motion.h"

#include "metrics.h"

// Full search at 1/4 resolution for the 2x2 MBs starting at (mx, my).
static Mv search_coarse(const Picture& source, const Picture& reference, int mx, int my, int range_x, int range_y, double& error) {
  const int w = source.W / 4, h = source.H / 4;
  const int x = std::max(0, std::min(mx * 4, w - 8)), y = std::max(0, std::min(my * 4, h - 8));
  const int bw = std::min(8, w), bh = std::min(8, h);
  const u8 *src = &source.low[y * w + x], *ref = &reference.low[y * w + x];
  const int dx0 = std::max(-range_x, -x), dx1 = std::min(range_x, w - bw - x);
  int best_cost = 1 << 30;
  Mv best = {0, 0};
  auto consider = [&](int dx, int dy, int cost) {
    cost += abs(dx) + abs(dy);
    if (cost < best_cost) {
      best_cost = cost;
      best = {dx, dy};
    }
  };
  const int dy0 = std::max(-range_y, -y), dy1 = std::min(range_y, h - bh - y);
  if (bw < 8 || bh < 8 || dx1 - dx0 < 15) {  // tiny pictures
    for (int dy = dy0; dy <= dy1; dy++)
      for (int dx = dx0; dx <= dx1; dx++) {
        int cost = 0;
        for (int j = 0; j < bh; j++)
          for (int i = 0; i < bw; i++) cost += abs(src[j * w + i] - ref[(dy + j) * w + i + dx]);
        consider(dx, dy, cost);
      }
    return {best.x * 16, best.y * 16};
  }
  auto scan = [&](int dy, int from, int to) {
    for (int dx = from; dx <= to; dx += 16) {
      const int first = std::max(dx0, std::min(dx, dx1 - 15));
      uint16_t costs[16];
      sad8x4_x16(src, w * 2, ref + dy * w + first, w * 2, costs);  // 4 of the 8 rows are enough
      int least = 65535;
      for (int i = 0; i < 16; i++) least = std::min<int>(least, costs[i]);
      if (least * 2 >= best_cost) continue;
      for (int i = 0; i < 16; i++) consider(first + i, dy, costs[i] * 2);
    }
  };
  // Every `skip`-th row, then the rows next to the best one
  const int skip = 2;
  scan(0 < dy0 ? dy0 : 0, dx0, dx1);
  for (int dy = dy0; dy <= dy1; dy += skip) scan(dy, dx0, dx1);
  for (int row = best.y, d = 1 - skip; d < skip; d++)
    if (d && row + d >= dy0 && row + d <= dy1) scan(row + d, std::max(dx0, best.x - 8), std::max(dx0, best.x - 8));
  error += best_cost;
  return {best.x * 16, best.y * 16};  // 1/4 resolution -> quarter pel
}

CoarseMotion::Field CoarseMotion::get(const vector<PicturePtr>& source, int t, int ref) {
  {
    std::lock_guard<std::mutex> lock(mutex);
    auto it = fields.find({t, ref});
    if (it != fields.end()) return it->second;
  }
  const Picture &picture = *source[t], &reference = *source[ref];
  // Motion grows with the distance in time.
  const int distance = abs(t - ref);
  const int range_x = std::min<int>(28, 8 + 4 * distance), range_y = range_x * 5 / 7;
  auto field = std::make_shared<Vectors>();
  // The block compared is 2x2 MBs large, so one vector per 2x2 MBs is enough.
  const int mbw = picture.W / 16, mbh = picture.H / 16;
  field->mv.resize(mbw * mbh);
  for (int my = 0; my < mbh; my += 2)
    for (int mx = 0; mx < mbw; mx += 2) {
      const Mv mv = search_coarse(picture, reference, mx, my, range_x, range_y, field->error);
      for (int y = my; y < std::min(my + 2, mbh); y++)
        for (int x = mx; x < std::min(mx + 2, mbw); x++) field->mv[y * mbw + x] = mv;
    }
  std::lock_guard<std::mutex> lock(mutex);
  return fields[{t, ref}] = field;
}
