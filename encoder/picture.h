// A frame with the extra planes motion search needs.
#pragma once
#include "common.h"

// A byte array that is not cleared when allocated: everything in a picture is written before it is read, and
// clearing whole planes costs as much memory traffic as filling them.
class Plane {
 public:
  void resize(size_t size) {
    if (size > size_) bytes_.reset(new u8[size]);
    size_ = std::max(size, size_);
  }
  u8* data() { return bytes_.get(); }
  const u8* data() const { return bytes_.get(); }
  u8& operator[](size_t i) { return bytes_[i]; }
  const u8& operator[](size_t i) const { return bytes_[i]; }

 private:
  std::unique_ptr<u8[]> bytes_;
  size_t size_ = 0;
};

struct Picture {
  enum { PAD = 48 };  // padding on each side of the search planes

  int W, H;
  Plane pixels;  // consecutive Y, U, V
  Plane low;    // 1/4 resolution luma

  // Padded luma at each horizontal quarter position [fx], without [0] and with [1] the vertical half-pel
  // filter on top. The vertical quarter positions are the rounded average of the two, as in elv.h.
  Plane search[4][2];
  int search_stride = 0;

  void alloc(int w, int h) {
    W = w;
    H = h;
    pixels.resize(w * h * 3 / 2 + 64);
  }
  u8* plane(int p) { return pixels.data() + (p == 0 ? 0 : p == 1 ? W * H : W * H * 5 / 4); }
  const u8* plane(int p) const { return const_cast<Picture*>(this)->plane(p); }
  int stride(int p) const { return p ? W / 2 : W; }

  void build_low_res();
  void build_search_planes();

  // Luma prediction of the block at (x, y) displaced by the quarter-pel vector: a, or the rounded average
  // of a and b if b is not null. Their stride is search_stride.
  struct Samples {
    const u8 *a, *b;
  };
  Samples predicted(int x, int y, int mvx, int mvy) const {
    const int fx = mvx & 3, fy = mvy & 3;
    const ptrdiff_t at = ptrdiff_t(y + PAD + (mvy >> 2)) * search_stride + x + PAD + (mvx >> 2);
    const u8 *plain = search[fx][0].data() + at, *half = search[fx][1].data() + at;
    if (fy == 0) return {plain, nullptr};
    if (fy == 2) return {half, nullptr};
    return {half, fy == 1 ? plain : plain + search_stride};
  }
};
typedef std::shared_ptr<Picture> PicturePtr;
