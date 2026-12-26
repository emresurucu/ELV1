#include "input.h"

#include "metrics.h"

FrameRate frame_rate;

bool is_scene_cut(const Picture& previous_picture, const Picture& picture) {
  const int w = picture.W / 4, h = picture.H / 4;
  const auto &current = picture.low, &previous = previous_picture.low;
  double temporal = 0, spatial = 0;
  for (int y = 0; y + 8 <= h; y += 8)
    for (int x = 0; x + 8 <= w; x += 8) {
      const u8* block = &current[y * w + x];
      int best = 1 << 30;
      for (int dy = -6; dy <= 6; dy++)
        for (int dx = -6; dx <= 6; dx++) {
          if (x + dx < 0 || y + dy < 0 || x + dx + 8 > w || y + dy + 8 > h) continue;
          best = std::min(best, sad(block, w, &previous[(y + dy) * w + x + dx], w, 8, 8));
        }
      int mean = 0;
      for (int j = 0; j < 8; j++)
        for (int i = 0; i < 8; i++) mean += block[j * w + i];
      mean /= 64;
      int activity = 0;
      for (int j = 0; j < 8; j++)
        for (int i = 0; i < 8; i++) activity += abs(block[j * w + i] - mean);
      temporal += best;
      spatial += std::min(activity, 64 * 30);
    }
  return temporal > spatial * 0.8 && temporal > w * h * 4;
}
