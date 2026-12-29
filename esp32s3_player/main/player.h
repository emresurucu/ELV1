// State shared by the player's tasks. Modules: see main.cpp.
#pragma once
#include <stdint.h>

#include "elv_dec.h"

static const int LCD_W = 800, LCD_H = 480;
static const int PREROLL_FRAMES = 6;

// Frames are identified by a number that increases in display order. It restarts at 0 on every seek and
// keeps increasing when the film loops: position in film = (start_frame + number) % film_frames.

extern int video_w, video_h, fps_num, fps_den;
extern int audio_packet_ms, audio_skip;  // elv::FileHeader
extern uint8_t* slots[elv::NREF];

// Frames ready for display, [number % READY_COUNT]
enum { READY_COUNT = 64 };
struct ReadyFrame {
  volatile int number;  // -1 = empty
  const uint8_t* volatile pixels;
};
extern ReadyFrame ready[READY_COUNT];
extern volatile int decoded_frames;
extern volatile int shown_frame;            // number of the frame on screen
extern const uint8_t* shown_pixels;

extern int film_frames;
extern volatile int start_frame;            // film position of frame number 0
extern volatile int seek_request;           // requested film frame, -1 = none
extern volatile int queued_frames;          // number of the last queued frame
extern volatile bool flushing;              // seeking: discard everything pending
extern volatile bool paused;
extern volatile int refresh_hz;
extern volatile bool controls_visible;      // if the UI overlaps the video, a touch shows it

static inline int film_position() {
  const int shown = shown_frame;
  return film_frames ? (start_frame + (shown < 0 ? 0 : shown)) % film_frames : 0;
}
static inline int frames_to_ms(int frames) { return (int64_t)frames * 1000 * fps_den / fps_num; }

struct Stats {
  volatile uint32_t stalls;          // frames not ready on time
  volatile uint32_t refreshes;
  volatile uint32_t fill_delay_max;   // from request until the bounce buffer is filled
  // Of that slowest fill: cycles until the task started, cycles waiting for DMA, first panel line
  volatile uint32_t slowest_start, slowest_wait, slowest_line;
  volatile uint32_t late_fills;       // buffers that missed the panel
  volatile uint64_t fill_cycles;
  uint64_t decode_cycles, audio_cycles;
  uint32_t decode_max, decode_count, audio_count, audio_errors, bad_frames;
  uint64_t video_bytes, sd_bytes, sd_micros;
};
extern Stats stats;

// Tasks and their buffers
bool init_screen_buffers();
void init_screen();
bool init_decoder();
void start_decoder();
void audio_task(void*);
void reader_task(void*);
void run_interface();
