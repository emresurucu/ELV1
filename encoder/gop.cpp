#include "gop.h"

static void encode_frame(EncoderState& s, int t, int type, int qp_offset, int ref0, int ref1, int store) {
  FrameEncoder encoder(s.codec, *(*s.source)[t]);
  encoder.cycle_weight = s.cycle_weight;
  const int qp = std::min(63, std::max(0, s.qp + qp_offset));
  if (type != FRAME_I) {
    encoder.coarse[0] = s.coarse->get(*s.source, t, s.slot_display[ref0]);
    encoder.coarse[1] = ref1 == ref0 ? encoder.coarse[0] : s.coarse->get(*s.source, t, s.slot_display[ref1]);
  }
  s.out.push_back(encoder.encode(type, qp, ref0, ref1, store, t));
  const EncodedFrame& frame = s.out.back();

  const double samples = 65025. * s.codec.W * s.codec.H;
  s.min_psnr = std::min(s.min_psnr, 10 * log10(samples / std::max(1., frame.sse[0])));

  // Decoding cannot start before the old frame in the slot has been displayed.
  const double slot_free = (s.slot_display[store] + 1 + PREROLL_FRAMES) * opt.tick_cycles;
  s.clock = std::max(s.clock, slot_free) + frame.cycles;
  // Give the lead back toward the segment's end, so the next one can also start as far ahead.
  const double lead = PREROLL_FRAMES * (1 - double(t) / s.source->size());
  s.worst_lateness = std::max(s.worst_lateness, s.clock - (t + lead) * opt.tick_cycles);
  s.slot_display[store] = t;
}

// Of the slots not in `in_use`, the one whose display ends earliest
static int find_free_slot(const EncoderState& s, std::initializer_list<int> in_use) {
  int best = -1;
  for (int i = 0; i < NREF; i++) {
    const bool used = std::find(in_use.begin(), in_use.end(), i) != in_use.end();
    if (!used && (best < 0 || s.slot_display[i] < s.slot_display[best])) best = i;
  }
  return best;
}

// Code the frames between (low, high) as B by splitting at the middle.
// keep0..2: slots still needed by upper levels (-1 = none)
static void encode_b_hierarchy(EncoderState& s, int low, int high, int low_slot, int high_slot,
                               int depth, int keep0, int keep1, int keep2) {
  if (high - low < 2 || (s.stop_when_late && s.worst_lateness > 0)) return;
  const int middle = (low + high) / 2;
  const int type = high - low <= 2 ? FRAME_B_NONREF : FRAME_B;
  const int qp_offset = depth == 0 ? opt.qp_offset_b1 : depth == 1 ? opt.qp_offset_b2 : opt.qp_offset_b3;
  const int slot = find_free_slot(
      s, {s.previous_anchor, s.last_anchor, low_slot, high_slot, keep0, keep1, keep2});
  encode_frame(s, middle, type, qp_offset, low_slot, high_slot, slot);
  encode_b_hierarchy(s, low, middle, low_slot, slot, depth + 1, keep0 == -1 ? high_slot : keep0,
                     high_slot, keep2);
  encode_b_hierarchy(s, middle, high, slot, high_slot, depth + 1, keep0, keep1, keep2);
}

// Group of n frames after the anchor at t0: first the P at the end, then the Bs in between
static void encode_mini_gop(EncoderState& s, int t0, int n) {
  const int slot = find_free_slot(s, {s.previous_anchor, s.last_anchor});
  encode_frame(s, t0 + n, FRAME_P, 0, s.last_anchor, s.previous_anchor, slot);
  s.previous_anchor = s.last_anchor;
  s.last_anchor = slot;
  encode_b_hierarchy(s, t0, t0 + n, s.previous_anchor, slot, 0, -1, -1, -1);
}

// Code the `total` frames after t0 in mini-GOPs.
static void encode_group(EncoderState& s, int t0, int total) {
  while (total > 0) {
    const int n = std::min(opt.gop, total);
    encode_mini_gop(s, t0, n);
    t0 += n;
    total -= n;
  }
}

// If the decoder would be late, the group is simplified step by step: 0 = normal, 1 = cycle weight at its
// limit, each further step raises QP by one. If the weight grows past the limit the encoder writes no
// coefficients at all (gray frame); a late frame is better than a broken one.
static const double MAX_CYCLE_WEIGHT = 4;
static const int MAX_QP_RAISE = 8;
static const int MAX_THRIFT = 1 + MAX_QP_RAISE;
static const double THRIFT_GAIN = 0.04;  // fraction of cycles one step removes, approximate

static void encode_key_frame(EncoderState& s, int t) {
  s.cycle_weight = opt.cycle_weight;  // don't carry the previous group's weight into the I frame
  const EncoderState start = s;
  for (int raise = 0;; raise += 2) {
    s = start;
    s.worst_lateness = -1e30;
    const int slot = find_free_slot(s, {});
    encode_frame(s, t, FRAME_I, opt.qp_offset_i + raise, 0, 0, slot);
    s.previous_anchor = s.last_anchor = slot;
    if (s.worst_lateness <= 0 || raise >= MAX_QP_RAISE) return;
  }
}

// Code the group at the lowest step the decoder keeps up with. Heavy scenes span several groups, so start
// slightly below the previous group's step; the next try is estimated from the size of the lateness (or
// slack). If quality is below the -min threshold, QP is lowered too.
static void encode_group_within_limits(EncoderState& s, int t, int count, RateStats& stats) {
  const int max_attempts = 14;
  const EncoderState start = s;
  int thrift = std::max(0, s.thrift - 2), too_low_thrift = -1, qp_drop = 0;

  EncoderState best;
  double least_penalty = 1e30;
  for (int attempt = 0; attempt < max_attempts; attempt++) {
    if (attempt) stats.retries++;
    s = start;
    s.thrift = thrift;
    s.cycle_weight = thrift ? std::max(MAX_CYCLE_WEIGHT, opt.cycle_weight) : opt.cycle_weight;
    s.qp = std::max(0, opt.qp + std::max(0, thrift - 1) - qp_drop);
    s.worst_lateness = -1e30;
    s.min_psnr = 99;
    s.stop_when_late = thrift < MAX_THRIFT && opt.min_psnr <= 0;
    encode_group(s, t, count);

    const bool complete = s.out.size() == start.out.size() + count;
    const bool late = s.worst_lateness > 0, low_quality = s.min_psnr < opt.min_psnr;
    const double penalty = std::max(0., s.worst_lateness) / 1e5 +
                           std::max(0., opt.min_psnr - s.min_psnr) * 10 + thrift * 1e-6;
    if (complete && penalty < least_penalty) {
      least_penalty = penalty;
      best = s;
    }

    double cycles = 0;
    for (size_t i = start.out.size(); i < s.out.size(); i++) cycles += s.out[i].cycles;
    const int steps = int(std::min(fabs(s.worst_lateness) / cycles / THRIFT_GAIN, double(MAX_THRIFT)));
    if (late) {
      if (thrift == MAX_THRIFT || low_quality) break;
      too_low_thrift = thrift;
      thrift = std::min(MAX_THRIFT, thrift + std::max(1, steps));
    } else if (low_quality) {
      if (!s.qp) break;
      qp_drop += opt.min_psnr - s.min_psnr > 1.5 ? 2 : 1;
    } else {  // on time; if there is slack, try a lower step too
      const int lower = std::max(too_low_thrift + 1, thrift - steps);
      if (lower >= thrift) break;
      thrift = lower;
    }
  }
  s = best;
  s.qp = opt.qp;

  if (s.min_psnr < opt.min_psnr) stats.low_quality_groups++;
  if (s.worst_lateness > 0) stats.late_groups++;
  stats.worst_lateness = std::max(stats.worst_lateness, s.worst_lateness);
}

void encode_segment(EncoderState& s, const vector<char>& key, RateStats& stats) {
  const int frame_count = s.source->size();
  int t = 0;  // last coded anchor
  encode_key_frame(s, 0);
  while (t < frame_count - 1) {
    if (key[t + 1]) {
      encode_key_frame(s, ++t);
      continue;
    }
    int count = 1;
    while (count < 8 && t + count + 1 < frame_count && !key[t + count + 1]) count++;
    encode_group_within_limits(s, t, count, stats);
    t += count;
    s.coarse->forget_before(t);
  }
}
