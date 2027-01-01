// The actual range coder, and an estimator with the same interface.
#pragma once
#include "common.h"

extern float BIT_COST[4097];  // -log2(p / 4096)

inline float bit_cost(const BitModel& model, int value) {
  unsigned p = prob_zero12(model);
  return BIT_COST[value ? 4096 - p : p];
}

// Only counts bits without writing; does not adapt contexts. Same interface as RangeEncoder.
struct BitEstimator {
  float bits = 0;
  void bit(BitModel& model, int value) { bits += bit_cost(model, value); }
  void bypass(int) { bits += 1; }
};

// Keeps the bits, with their models as they were, to be written later in another order.
struct BitRecorder {
  struct Bit {
    BitModel model;
    u8 value, is_bypass;
  };
  vector<Bit> bits;

  void bit(BitModel& model, int value) {
    bits.push_back({model, u8(value != 0), 0});
    if (value) adapt_to_one(model);
    else       adapt_to_zero(model);
  }
  void bypass(int value) { bits.push_back({BitModel(), u8(value != 0), 1}); }
  template <class Writer>
  void replay(Writer& w) {
    for (Bit& b : bits) {
      if (b.is_bypass) w.bypass(b.value);
      else             w.bit(b.model, b.value);
    }
    bits.clear();
  }
};

struct RangeEncoder {
  vector<u8> out;
  uint64_t low = 0;
  uint32_t range = 0xffffffffu;
  u8 cache = 0;                // byte held back because a carry may reach it
  uint64_t pending = 1;        // number of cache + the 0xff bytes following it

  void shift_low() {
    if ((uint32_t)low < 0xff000000u || (low >> 32)) {
      u8 byte = cache;
      do {
        out.push_back(u8(byte + (low >> 32)));
        byte = 0xff;
      } while (--pending);
      cache = u8(low >> 24);
    }
    pending++;
    low = (low & 0x00ffffff) << 8;
  }
  void normalize() {
    while (range < (1u << 24)) {
      range <<= 8;
      shift_low();
    }
  }
  void bit(BitModel& model, int value) {
    uint32_t bound = zero_bound(range, model);
    if (!value) {
      range = bound;
      adapt_to_zero(model);
    } else {
      low += bound;
      range -= bound;
      adapt_to_one(model);
    }
    normalize();
  }
  void bypass(int value) {
    range >>= 1;
    if (value) low += range;
    normalize();
  }
  // The decoder reads 0 past the end of data, so trailing zeros can be dropped.
  void finish() {
    for (int i = 0; i < 5; i++) shift_low();
    while (out.size() > 5 && out.back() == 0) out.pop_back();
  }
};
