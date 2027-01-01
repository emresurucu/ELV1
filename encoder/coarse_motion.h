// Motion search between source frames at 1/4 resolution.
#pragma once
#include <map>
#include <mutex>

#include "picture.h"

// Motion found between source frames at 1/4 resolution. Shared by repeated attempts.
struct CoarseMotion {
  struct Vectors {
    vector<Mv> mv;     // one per MB
    double error = 0;  // sum of absolute differences left after compensation
  };
  typedef std::shared_ptr<const Vectors> Field;
  std::mutex mutex;
  std::map<std::pair<int, int>, Field> fields;       // (frame, reference)

  Field get(const vector<PicturePtr>& source, int t, int ref);
  void forget_before(int t) {
    std::lock_guard<std::mutex> lock(mutex);
    fields.erase(fields.begin(), fields.lower_bound({t, 0}));
  }
};
