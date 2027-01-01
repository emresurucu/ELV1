// Hierarchical B GOPs and control of the simulated decoder queue.
#pragma once
#include "frame_encoder.h"

static const int PREROLL_FRAMES = 6;  // decoder starts this many frames ahead of display

struct RateStats {
  int retries = 0;              // frames encoded again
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

// Encodes the frames between two segment boundaries, the first one as an I frame.
//
// The decoder's frame queue is simulated: a frame is late if it is decoded after its display time. Before each
// frame the rest of its group is simulated with predicted costs, and the lowest `thrift` that keeps everything
// on time is chosen. Thrift 0 = normal; the first steps raise the price of a cycle, the others QP by one each.
// A small miss is corrected on the frame itself. After a large one the group starts over with the costs just
// learned, so that all its frames share the saving instead of the last ones.
class SegmentEncoder {
 public:
  SegmentEncoder(const vector<PicturePtr>& source, int W, int H);

  // key[t]: frame t will be an I frame; key[0] always is.
  vector<EncodedFrame> encode(const vector<char>& key, RateStats& stats);

 private:
  struct PlannedFrame {
    int t, type, qp_offset;
    int kind;                       // frames of a kind cost about the same: 0 = P, 1.. = B by distance of its references
    int refs[2], ref_frames[2];     // slots, and the source frames in them
    int store;
    double slot_free;               // decoding cannot start before the old frame in the slot has been displayed
    double deadline;                // cycles
  };

  double encode_group(RateStats& stats);
  void plan(int t, int type, int qp_offset, int distance, int ref0, int ref1, int store);
  void plan_group(int first, int count);
  void plan_b_hierarchy(int low, int high, int low_slot, int high_slot, int level, vector<int> needed);
  bool long_gop_pays(int t);
  int find_free_slot(const vector<int>& in_use) const;
  EncodedFrame encode_frame(const PlannedFrame& frame, int thrift, int qp_drop);
  double predicted_cycles(int kind, int thrift) const;
  int lowest_thrift(size_t from, double clock) const;

  const vector<PicturePtr>& source;
  CoarseMotion coarse;
  CodecState codec;
  std::array<int, NREF> slot_display;       // display order of the frame in the slot
  int last_anchor = 0, previous_anchor = 0;  // slots of the last two I/P frames
  vector<PlannedFrame> group;                // frames of the current group in decode order
  double clock = 0;                          // decoder's current time, cycles
  int last_thrift = 0;                       // of the previous group
  vector<EncodedFrame> out;
  double fixed_cycles;                       // part of a frame's cost that no decision can change
  enum { KINDS = 5 };
  double complexity[KINDS];                  // by kind: the variable part of the last such frame, at thrift 0
};
