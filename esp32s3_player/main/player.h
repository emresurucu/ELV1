// State shared by the screen and the interface. Modules: see main.cpp.
#pragma once
#include <stdint.h>

#include "elv1.h"

static const int LCD_W = 800, LCD_H = 480;

extern elv_handle_t film;
extern elv_info_t info;
extern bool from_sd;
extern volatile bool paused;
extern volatile bool controls_visible;  // if the UI overlaps the video, a touch shows it
extern volatile int refresh_hz;

struct ScreenStats {
  volatile uint32_t refreshes;
  volatile uint32_t shown;           // frames
  volatile uint32_t fill_delay_max;  // from request until the bounce buffer is filled, cycles
  volatile uint32_t slowest_start;   // of that slowest fill: cycles until the task started
  volatile uint32_t slowest_line;    // and its first panel line
  volatile uint32_t late_fills;      // buffers that missed the panel
  volatile uint64_t fill_cycles;
};
extern ScreenStats screen_stats;

void init_screen();
void run_interface();
