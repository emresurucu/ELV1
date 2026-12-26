// Command line options.
#pragma once
#include "common.h"

struct Options {
  vector<std::string> inputs;
  std::string output = "o.elv";        // -o
  std::string audio;                   // -audio  the film's audio (.ela, see audio_enc)
  int max_frames = 1 << 30;            // -n
  int threads = 0;                     // -j    0 = number of CPU cores
  int qp = 28;                         // -q    lower = better quality
  double min_psnr = 0;                 // -min  lowest per-frame PSNR (Y)
  double cycle_weight = 2;             // -mu   bits / thousand cycles: rate-cost weight (vs 0.2: +3% bits, -8% cycles)
  double tick_cycles = 0;              // -tick budget per frame; 0 = 90% of one core (240 MHz)
  int key_interval = 240;              // -k    largest distance between two I frames
  int min_key_interval = 8;            //       avoids back-to-back expensive I frames on flashes and fast transitions
  int gop = 8;                         // -g    mini-GOP size; 8 beats 4 and 2 in almost every group of a film
  float lambda_scale = 0.13f;          // -l
  float lambda_b = 1.25f;              // -lb   lambda multiplier for B frames
  float lambda_b_nonref = 1.25f;       //       for non-reference B
  int qp_offset_i = -4;                // -ofs  I, then levels 1, 2, 3 of the B hierarchy
  int qp_offset_b1 = 3, qp_offset_b2 = 4, qp_offset_b3 = 5;
};
extern Options opt;

void parse_options(int argc, char** argv);
