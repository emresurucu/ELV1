#include "gop.h"

// If the weight grows past the limit the encoder writes no coefficients at all (gray frame); a late frame is
// better than a broken one.
static const double MAX_CYCLE_WEIGHT = 4;
static const int MAX_QP_RAISE = 8;
static const int WEIGHT_STEPS = 2;
static const int MAX_THRIFT = WEIGHT_STEPS + MAX_QP_RAISE;
static const int MAX_SPREAD = 3;    // thrift may grow this much within a group; beyond it the group starts over
static const int MAX_RESTARTS = 2;
static const double THRIFT_GAIN = 0.075;  // one step scales the variable cycles by exp(-THRIFT_GAIN), approximate

SegmentEncoder::SegmentEncoder(const vector<PicturePtr>& frames, int W, int H) : source(frames) {
  codec.W = W;
  codec.H = H;
  codec.mbw = W / 16;
  codec.mbh = H / 16;
  slot_display.fill(-1000);
  fixed_cycles = least_time(W, H);
  const double scale = double(W) * H / (800 * 448);
  for (auto& work : codec.last_work) work = {5.5e6 * scale, 11000 * scale};
  // Before anything is known: typical film. The first frame of each kind replaces these.
  static const double typical[KINDS] = {7.5e6, 2.5e6, 3e6, 4e6, 5e6};
  for (int i = 0; i < KINDS; i++) complexity[i] = typical[i] * W * H / (800 * 448);
}

EncodedFrame SegmentEncoder::encode_frame(const PlannedFrame& frame, int thrift, int qp_drop) {
  FrameEncoder encoder(codec, *source[frame.t]);
  const bool is_key = frame.type == FRAME_I;  // the weight says little about these: only QP is raised
  encoder.cycle_weight = is_key ? CYCLE_WEIGHT : std::max(CYCLE_WEIGHT, std::min(CYCLE_WEIGHT + thrift, MAX_CYCLE_WEIGHT));
  if (!is_key)
    for (int l = 0; l < 2; l++) encoder.coarse[l] = coarse.get(source, frame.t, frame.ref_frames[l]);
  const int qp = opt.qp + frame.qp_offset + (is_key ? std::min(thrift, MAX_QP_RAISE) : std::max(0, thrift - WEIGHT_STEPS)) - qp_drop;
  return encoder.encode(frame.type, std::min(63, std::max(0, qp)), frame.refs[0], frame.refs[1], frame.store, frame.t);
}

// ---- Structure ----------------------------------------------------------------------------------

// Of the slots not in `in_use`, the one whose display ends earliest
int SegmentEncoder::find_free_slot(const vector<int>& in_use) const {
  int best = -1;
  for (int i = 0; i < NREF; i++) {
    const bool used = std::find(in_use.begin(), in_use.end(), i) != in_use.end();
    if (!used && (best < 0 || slot_display[i] < slot_display[best])) best = i;
  }
  return best;
}

void SegmentEncoder::plan(int t, int type, int qp_offset, int distance, int ref0, int ref1, int store) {
  // The lead is given back toward the segment's end, so the next one can also start as far ahead.
  const double lead = PREROLL_FRAMES * (1 - double(t) / source.size());
  const int kind = type == FRAME_P || type == FRAME_I ? 0 : distance <= 2 ? 1 : distance <= 4 ? 2 : distance <= 8 ? 3 : 4;
  group.push_back({t, type, qp_offset, kind, {ref0, ref1},
                   {slot_display[ref0], slot_display[ref1]}, store,
                   (slot_display[store] + 1 + PREROLL_FRAMES) * opt.tick_cycles, (t + lead) * opt.tick_cycles});
  slot_display[store] = t;
}

// Plan the frames between (low, high) as B by splitting at the middle.
// needed: slots of the frames that later frames of the group refer to, low_slot and high_slot included
void SegmentEncoder::plan_b_hierarchy(int low, int high, int low_slot, int high_slot, int level, vector<int> needed) {
  if (high - low < 2) return;
  const int middle = (low + high) / 2;
  const int type = high - low <= 2 ? FRAME_B_NONREF : FRAME_B;
  const int qp_offset = type == FRAME_B_NONREF ? QP_OFFSET_B3 : level == 1 ? QP_OFFSET_B1 : QP_OFFSET_B2;
  const int slot = find_free_slot(needed);
  plan(middle, type, qp_offset, high - low, low_slot, high_slot, slot);
  needed.push_back(slot);
  plan_b_hierarchy(low, middle, low_slot, slot, level + 1, needed);
  needed.erase(std::find(needed.begin(), needed.end(), low_slot));  // the frames left are all after `middle`
  if (std::find(needed.begin(), needed.end(), previous_anchor) == needed.end()) needed.push_back(previous_anchor);
  plan_b_hierarchy(middle, high, slot, high_slot, level + 1, needed);
}

// A P at the end, then the Bs in between
void SegmentEncoder::plan_group(int first, int count) {
  const int slot = find_free_slot({previous_anchor, last_anchor}), end = first + count - 1;
  plan(end, FRAME_P, 0, 0, last_anchor, previous_anchor, slot);
  previous_anchor = last_anchor;
  last_anchor = slot;
  plan_b_hierarchy(first - 1, end, previous_anchor, slot, 1, {previous_anchor, slot});
}

// ---- Decoder queue --------------------------------------------------------------------------------

double SegmentEncoder::predicted_cycles(int kind, int thrift) const {
  return fixed_cycles + complexity[kind] * exp(-THRIFT_GAIN * thrift);
}

// The lowest thrift at which the planned frames from index `from` on are predicted to be on time
int SegmentEncoder::lowest_thrift(size_t from, double start) const {
  for (int thrift = 0; thrift < MAX_THRIFT; thrift++) {
    double time = start;
    bool late = false;
    for (size_t i = from; i < group.size() && !late; i++) {
      time = std::max(time, group[i].slot_free) + predicted_cycles(group[i].kind, thrift);
      late = time > group[i].deadline;
    }
    if (!late) return thrift;
  }
  return MAX_THRIFT;
}

// Encode the frames of `group`; returns the largest lateness (> 0: a frame missed its display time).
double SegmentEncoder::encode_group(RateStats& stats) {
  const bool is_key = group[0].type == FRAME_I;
  const CodecState group_codec = codec;  // slots too: the last frames may overwrite one the first refer to
  const double group_clock = clock;
  const size_t group_out = out.size();
  // Drop slowly: a complex scene spans many groups.
  int group_thrift = is_key ? 0 : std::max(last_thrift - 3, lowest_thrift(0, clock));
  int thrift = group_thrift, restarts = 0, qp_drop = 0;
  double worst_lateness = -1e30, worst_psnr = 99;

  for (size_t i = 0; i < group.size(); i++) {
    const PlannedFrame& frame = group[i];
    const Contexts contexts[3] = {codec.contexts[0], codec.contexts[1], codec.contexts[2]};
    const double start = std::max(clock, frame.slot_free), known = complexity[frame.kind];
    bool restart = false;
    for (int attempt = 0;; attempt++) {
      if (attempt) {
        stats.retries++;
        for (int k = 0; k < 3; k++) codec.contexts[k] = contexts[k];
      }
      EncodedFrame coded = encode_frame(frame, thrift, qp_drop);
      const double end = start + coded.cycles, lateness = end - frame.deadline;
      const double variable = std::max(1., coded.cycles - fixed_cycles);
      const double psnr = 10 * log10(65025. * codec.W * codec.H / std::max(1., coded.sse[0]));
      int needed = thrift;  // for this frame if it is late, and for the rest of the group
      if (!is_key) {
        complexity[frame.kind] = variable * exp(THRIFT_GAIN * thrift);
        if (!i && !attempt && !restarts) {  // a surprise in the P frame is one in the Bs too, in part
          const double surprise = sqrt(complexity[0] / known);
          for (int kind = 1; kind < KINDS; kind++) complexity[kind] *= surprise;
        }
        needed = std::max(thrift, lowest_thrift(i + 1, end));
      }
      if (lateness > 0) {
        const double allowed = variable - lateness;
        const int steps = allowed > 0 ? int(ceil(log(variable / allowed) / THRIFT_GAIN)) : MAX_THRIFT;
        needed = std::max(needed, std::min(MAX_THRIFT, thrift + std::max(1, steps)));
      }
      // The frames so far took too much of the time of those left. If only the latter paid for it, quality would
      // drop visibly within the group; start over, with the costs just learned, and spread it over all.
      if (!is_key && needed > group_thrift + MAX_SPREAD && group_thrift < MAX_THRIFT && restarts < MAX_RESTARTS) {
        restart = true;
        break;
      }
      if (lateness > 0 && thrift < MAX_THRIFT && attempt < 3) {
        thrift = needed;
        continue;
      }
      if (psnr < opt.min_psnr && lateness <= 0 && thrift <= 1 && attempt < 12 && opt.qp + frame.qp_offset > qp_drop) {
        qp_drop += opt.min_psnr - psnr > 1.5 ? 2 : 1;
        continue;
      }
      clock = end;
      thrift = needed;
      worst_lateness = std::max(worst_lateness, lateness);
      worst_psnr = std::min(worst_psnr, psnr);
      out.push_back(std::move(coded));
      break;
    }
    if (restart) {
      restarts++;
      stats.retries += i + 1;
      codec = group_codec;
      clock = group_clock;
      out.resize(group_out);
      thrift = group_thrift = std::max(group_thrift + 1, lowest_thrift(0, clock));
      worst_lateness = -1e30;
      worst_psnr = 99;
      i = size_t(-1);
    }
  }
  if (!is_key) {
    last_thrift = group_thrift;
    if (worst_lateness > 0) stats.late_groups++;
    if (worst_psnr < opt.min_psnr) stats.low_quality_groups++;
    stats.worst_lateness = std::max(stats.worst_lateness, worst_lateness);
  }
  return worst_lateness;
}

// Is the picture after 16 frames predicted almost as well from t as over two steps of 8?
bool SegmentEncoder::long_gop_pays(int t) {
  const double direct = coarse.get(source, t + 16, t)->error;
  const double steps = coarse.get(source, t + 8, t)->error + coarse.get(source, t + 16, t + 8)->error;
  return direct * 2 < steps * 1.25;
}

vector<EncodedFrame> SegmentEncoder::encode(const vector<char>& key, RateStats& stats) {
  const int frame_count = source.size();
  for (int t = 0; t < frame_count;) {
    group.clear();
    if (key[t]) {
      const int slot = find_free_slot({});
      plan(t, FRAME_I, QP_OFFSET_I, 0, 0, 0, slot);
      last_anchor = previous_anchor = slot;
      last_thrift = std::min(last_thrift, 2);  // most likely a new scene
      t++;
    } else {
      // The next frames up to an I frame: first a P at the end, then the Bs in between
      int count = 1;
      while (count < MAX_GOP && t + count < frame_count && !key[t + count]) count++;
      if (count > 8 && !(count == 16 && long_gop_pays(t - 1))) count = 8;
      if (count > 8) {
        // More frames wait in the slots during a long group, which leaves the decoder less room to get ahead.
        const auto display = slot_display;
        const int last = last_anchor, previous = previous_anchor;
        plan_group(t, count);
        const int long_thrift = lowest_thrift(0, clock);
        slot_display = display;
        last_anchor = last;
        previous_anchor = previous;
        group.clear();
        if (long_thrift || last_thrift) count = 8;
      }
      plan_group(t, count);
      t += count;
    }
    encode_group(stats);
    coarse.forget_before(t);
  }
  return std::move(out);
}
