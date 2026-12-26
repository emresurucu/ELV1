// Hierarchical B GOPs and control of the simulated decoder queue.
#pragma once
#include "frame_encoder.h"

static const int PREROLL_FRAMES = 6;  // decoder starts this many frames ahead of display

// Entire state of encoding at one point. Copyable: repeated attempts start from the same copy.
struct EncoderState {
  const vector<PicturePtr>* source;          // the segment's frames
  CoarseMotion* coarse;
  int qp = 0;
  CodecState codec;
  int last_anchor = 0, previous_anchor = 0;  // slots of the last two I/P frames
  vector<EncodedFrame> out;
  double cycle_weight = 0;
  int thrift = 0;                            // simplification level of the last group (encode_group_within_limits)
  bool stop_when_late = false;               // abandon a late group: it will be re-encoded anyway

  // Simulation of the decoder queue
  double clock = 0;                          // decoder's current time, cycles
  double worst_lateness = -1e30;             // > 0 means a frame missed its display time
  std::array<int, NREF> slot_display;        // display order of the frame in the slot

  double min_psnr = 99;

  EncoderState() { slot_display.fill(-1000); }
};

struct RateStats {
  int retries = 0;
  int late_groups = 0;          // groups the decoder cannot keep up with
  int low_quality_groups = 0;   // those below the -min threshold
  double worst_lateness = -1e30;

  void add(const RateStats& o) {
    retries += o.retries;
    late_groups += o.late_groups;
    low_quality_groups += o.low_quality_groups;
    worst_lateness = std::max(worst_lateness, o.worst_lateness);
  }
};

// key[t]: frame t will be an I frame; key[0] always is.
void encode_segment(EncoderState& s, const vector<char>& key, RateStats& stats);
