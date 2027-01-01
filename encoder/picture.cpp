#include "picture.h"

#include "metrics.h"

void Picture::build_low_res() {
  const int w = W / 4, h = H / 4;
  low.resize(w * h + 16);  // SIMD searches read past the end
  for (int y = 0; y < h; y++) {
    const u8* rows = pixels.data() + y * 4 * W;
    uint16_t sums[MAX_SIDE];
    for (int x = 0; x < W; x++) sums[x] = rows[x] + rows[x + W] + rows[x + 2 * W] + rows[x + 3 * W];
    for (int x = 0; x < w; x++)
      low[y * w + x] = (sums[x * 4] + sums[x * 4 + 1] + sums[x * 4 + 2] + sums[x * 4 + 3] + 8) >> 4;
  }
}

void Picture::build_search_planes() {
  const int S = search_stride = W + 2 * PAD, rows = H + 2 * PAD;
  for (auto& pair : search)
    for (auto& plane : pair) plane.resize(S * rows + 16);

  // Horizontal positions of one row, edges replicated
  auto build_row = [&](int y) {
    const u8* src = pixels.data() + std::min(std::max(y - PAD, 0), H - 1) * W;
    u8* row[4];
    for (int fx = 0; fx < 4; fx++) row[fx] = search[fx][0].data() + y * S;
    memset(row[0], src[0], PAD);
    memcpy(row[0] + PAD, src, W);
    memset(row[0] + PAD + W, src[W - 1], PAD);
    const u8* a = row[0];
    // The two outermost columns are never read: clamp_mv keeps vectors further inside.
    half_pel_row(row[2] + 2, a, a + 1, a + 2, a + 3, a + 4, a + 5, S - 5);
    average_row(row[1] + 2, row[2] + 2, a + 2, S - 5);
    average_row(row[3] + 2, row[2] + 2, a + 3, S - 5);
  };
  for (int y = 0; y < 5; y++) build_row(y);
  for (int y = 2; y < rows - 3; y++) {  // columns right behind the rows, while those are in the cache
    build_row(y + 3);
    for (int fx = 0; fx < 4; fx++) {
      const u8* a = search[fx][0].data() + y * S;
      half_pel_row(search[fx][1].data() + y * S, a - 2 * S, a - S, a, a + S, a + 2 * S, a + 3 * S, S);
    }
  }
}
