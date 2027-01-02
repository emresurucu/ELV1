// The state shared by the tasks.
//
//   reader.cpp   reader    file -> ring buffers in PSRAM; seeking
//   decoder.cpp  decoder   video -> frame slots, alone on its core
//   sound.cpp    sound     packets -> PCM -> config.sound()
//   rgb565.cpp             frame slot -> RGB565
//   elv1.cpp               the public functions
// packets.h: queues; source.h: file and seek index; memory_dma.h: PSRAM copies for rgb565.cpp.
#pragma once
#include "elv1.h"

#include "elv_dma.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "memory_dma.h"
#include "packets.h"
#include "source.h"

enum { PREROLL_FRAMES = 6, READY_COUNT = 64 };

// Frames are identified by a number that increases in display order. It restarts at 0 on every seek and
// keeps increasing when the film loops: position in film = (start_frame + number) % header.frames.

struct ReadyFrame {
  volatile int number;  // -1 = empty
  const uint8_t* volatile pixels;
};

// Rows of the frame, fetched by DMA. While one strip is converted, the next one arrives.
struct Strip {
  uint8_t* data;    // two rows of luma tiles, one of chroma tiles
  uint32_t serial;  // shown_serial of the frame; 0 = empty
  int first;
};

// In internal RAM: it holds the descriptors of the DMA.
struct elv_player {
  elv_config_t config;
  elv::FileHeader header;
  Source source;
  KeyFrame* keys;

  elv::Work* work;
  elv::Decoder decoder;
  elv::TileDma tile_dma;
  uint8_t* slots[elv::NREF];
  uint8_t* still;  // copy of the frame on screen during a seek
  PacketQueue video_packets, sound_packets;

  ReadyFrame ready[READY_COUNT];  // [number % READY_COUNT]
  volatile int decoded_frames;
  volatile int shown_frame;  // number of the frame on screen
  const uint8_t* volatile shown_pixels;
  volatile uint32_t shown_serial;  // changes with shown_pixels
  volatile int64_t shown_at;       // µs
  int64_t next_due;           // µs

  volatile int start_frame;    // film position of frame number 0
  volatile int seek_request;   // requested film frame, -1 = none
  volatile int queued_frames;  // number of the last queued frame
  volatile int end_number;     // number where the film ends; -1 = not reached yet or looping
  volatile bool flushing;      // seeking or closing: discard everything pending
  volatile bool closing;

  MemoryDma screen_dma;
  Strip strips[2];
  int next_strip;
  int8_t* chroma;   // one line of 32 * 3 bytes per 32 pixels
  uint16_t* line;

  void* sound_state;
  uint8_t* sound_data;
  int16_t* pcm;

  elv_stats_t stats;
  portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;  // for what the reader and the screen both change
  SemaphoreHandle_t finished;
  int tasks;

  int position() const {
    const int shown = shown_frame;
    return (start_frame + (shown < 0 ? 0 : shown)) % (int)header.frames;
  }
  int frames_to_ms(int frames) const { return (int64_t)frames * 1000 * header.fps_den / header.fps_num; }
  bool interrupted() const { return seek_request >= 0 || closing; }
};

void reader_task(void* player);
void decoder_task(void* player);
void sound_task(void* player);
bool init_rgb565(elv_player& player);
void free_rgb565(elv_player& player);
