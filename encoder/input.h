// Y4M input and scene cut detection.
#pragma once
#include "picture.h"

// Frame rate (num / den); read from the Y4M header, 24 if absent.
struct FrameRate {
  int num = 24, den = 1;
  double fps() const { return double(num) / den; }
};
extern FrameRate frame_rate;

// Y4M (YUV420) reader
class Y4mReader {
 public:
  int W = 0, H = 0;

  bool open(const std::string& path) {
    file_ = fopen(path.c_str(), "rb");
    char line[512];
    if (!file_ || !fgets(line, 512, file_) || strncmp(line, "YUV4MPEG2", 9)) {
      puts("input missing or not Y4M");
      return false;
    }
    for (char* p = strtok(line, " "); p; p = strtok(0, " ")) {
      if (*p == 'W') W = atoi(p + 1);
      if (*p == 'H') H = atoi(p + 1);
      if (*p == 'F') sscanf(p + 1, "%d:%d", &frame_rate.num, &frame_rate.den);
    }
    if (frame_rate.num <= 0 || frame_rate.den <= 0) frame_rate = FrameRate();
    if (frame_rate.num > 65535 || frame_rate.den > 65535) {
      puts("frame rate does not fit in the header");
      return false;
    }
    if (W <= 0 || H <= 0 || W > MAX_SIDE || H > MAX_SIDE || W % 16 || H % 16) {
      printf("%dx%d not supported: width and height must be multiples of 16 and at most %d\n", W, H, MAX_SIDE);
      return false;
    }
    return true;
  }

  PicturePtr next() {
    char line[512];
    if (!fgets(line, 512, file_)) return nullptr;
    auto picture = std::make_shared<Picture>();
    picture->alloc(W, H);
    const size_t bytes = size_t(W) * H * 3 / 2;
    if (fread(picture->pixels.data(), 1, bytes, file_) != bytes) return nullptr;
    picture->build_low_res();
    return picture;
  }

 private:
  FILE* file_ = nullptr;
};

// Scene cut: when the motion-compensated difference at 1/4 resolution approaches the frame's own detail.
bool is_scene_cut(const Picture& previous_picture, const Picture& picture);
