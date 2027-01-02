// Command line options, and the settings of the encoder that are not options.
#pragma once
#include "common.h"

struct Options {
  vector<std::string> inputs;
  std::string output = "o.elv";  // -o
  std::string audio;             // -audio  the film's audio (.ela, see audio_enc)
  int max_frames = 1 << 30;      // -n      encode only the first n frames
  int threads = 0;               // -j      0 = number of CPU cores
  int qp = 28;                   // -q      lower = better quality
  double min_psnr = 0;           // -min    lowest per-frame PSNR (Y)
  double memory = 91;             // -mem    PSRAM speed of the board, MB/s (octal)
  double cpu = 90;               // -cpu    % of one core the decoder may use
  double tick_cycles = 0;        // decoder cycles per frame; set from cpu and the frame rate
};
extern Options opt;

static const double CYCLE_WEIGHT = 2;      // bits / thousand cycles: rate-cost weight (vs 0.2: +3% bits, -8% cycles)
static const int KEY_INTERVAL = 240;       // largest distance between two I frames
static const int MIN_KEY_INTERVAL = 8;     // avoids back-to-back expensive I frames on flashes and fast transitions
static const int MAX_GOP = 16;             // largest mini-GOP; 16 is used only where little changes, else 8
static const float LAMBDA_SCALE = 0.11f;
static const float LAMBDA_B = 1.25f;       // lambda multiplier for B frames
// QP relative to P frames: I, then levels 1, 2, 3 of the B hierarchy
static const int QP_OFFSET_I = -4, QP_OFFSET_B1 = 3, QP_OFFSET_B2 = 5, QP_OFFSET_B3 = 6;

// false: unknown option
bool parse_options(int argc, char** argv);
