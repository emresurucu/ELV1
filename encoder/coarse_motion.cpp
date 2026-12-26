#include "coarse_motion.h"

#include "metrics.h"

// Full search at 1/4 resolution; 2 pixels around the MB are included too.
static Mv search_coarse(const Picture& source, const Picture& reference, int mx, int my) {
  const int w = source.W / 4, h = source.H / 4;
  const int x = std::max(0, std::min(mx * 4 - 2, w - 8)), y = std::max(0, std::min(my * 4 - 2, h - 8));
  const int bw = std::min(8, w), bh = std::min(8, h);
  const u8 *src = &source.low[y * w + x], *ref = &reference.low[y * w + x];
  const int dx0 = std::max(-28, -x), dx1 = std::min(28, w - bw - x);
  int best_cost = 1 << 30;
  Mv best = {0, 0};
  auto consider = [&](int dx, int dy, int cost) {
    cost += abs(dx) + abs(dy);
    if (cost < best_cost) {
      best_cost = cost;
      best = {dx, dy};
    }
  };
  for (int dy = std::max(-20, -y); dy <= std::min(20, h - bh - y); dy++) {
    const u8* row = ref + dy * w;
    if (bw < 8 || bh < 8 || dx1 - dx0 < 15) {
      for (int dx = dx0; dx <= dx1; dx++) {
        int cost = 0;
        for (int j = 0; j < bh; j++)
          for (int i = 0; i < bw; i++) cost += abs(src[j * w + i] - row[j * w + i + dx]);
        consider(dx, dy, cost);
      }
      continue;
    }
    for (int dx = dx0; dx <= dx1; dx += 16) {
      const int first = std::min(dx, dx1 - 15);
      uint16_t costs[16];
      sad8x4_x16(src, w * 2, row + first, w * 2, costs);  // 4 of the 8 rows are enough
      for (int i = 0; i < 16; i++) consider(first + i, dy, costs[i] * 2);
    }
  }
  return {best.x * 16, best.y * 16};  // 1/4 resolution -> quarter pel
}

CoarseMotion::Field CoarseMotion::get(const vector<PicturePtr>& source, int t, int ref) {
  {
    std::lock_guard<std::mutex> lock(mutex);
    auto it = fields.find({t, ref});
    if (it != fields.end()) return it->second;
  }
  const Picture &picture = *source[t], &reference = *source[ref];
  auto field = std::make_shared<vector<Mv>>();
  for (int my = 0; my < picture.H / 16; my++)
    for (int mx = 0; mx < picture.W / 16; mx++) field->push_back(search_coarse(picture, reference, mx, my));
  std::lock_guard<std::mutex> lock(mutex);
  return fields[{t, ref}] = field;
}
