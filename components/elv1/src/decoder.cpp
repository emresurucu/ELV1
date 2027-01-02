// Decoder task, alone on its core. Frames move between PSRAM and internal RAM by DMA only.
#include "elv_decode.h"
#include "esp_cpu.h"
#include "player.h"

void decoder_task(void* player) {
  elv_player& p = *(elv_player*)player;
  elv::Decoder& decoder = p.decoder;
  decoder.init(p.work, p.header.W, p.header.H, p.slots);
  decoder.mover = p.tile_dma.mover();
  int held_until[elv::NREF];  // frame number in the slot; freed once a later frame is on screen
  for (int& number : held_until) number = -1000;

  for (int count = 0; !p.closing; count++) {
    Packet packet;
    if (!p.video_packets.pop(packet)) continue;
    if (p.flushing) {
      p.video_packets.release(packet);
      continue;
    }
    if (packet.restart) {
      for (int& number : held_until) number = -1000;
    } else if (packet.first) {
      // The start of the film does not reference its end but uses the same slots. Sorting the slots by
      // release order keeps the wait for the last frames from stalling the first ones.
      for (int i = 0; i < elv::NREF; i++)
        for (int k = i + 1; k < elv::NREF; k++)
          if (held_until[k] < held_until[i]) {
            const int number = held_until[i];
            held_until[i] = held_until[k];
            held_until[k] = number;
            uint8_t* slot = decoder.slot[i];
            decoder.slot[i] = decoder.slot[k];
            decoder.slot[k] = slot;
          }
    }
    const int store = elv::Decoder::peek(packet.data).store;
    while (p.shown_frame <= held_until[store] && !p.flushing && !p.closing) vTaskDelay(1);
    if (p.flushing || p.closing) {
      p.video_packets.release(packet);
      continue;
    }

    p.tile_dma.yield_to_others();
    uint32_t cycles = esp_cpu_get_cycle_count();
    const auto info = decode_frame(decoder, packet.data, packet.size);
    cycles = esp_cpu_get_cycle_count() - cycles;
    if (!info.ok) p.stats.corrupt++;
    p.stats.video_bytes += packet.size;
    p.stats.cycles += cycles;
    p.stats.decoded++;
    if (cycles > p.stats.max_cycles) p.stats.max_cycles = cycles;

    const int number = packet.number + info.disp;
    held_until[store] = number;
    ReadyFrame& frame = p.ready[number % READY_COUNT];
    frame.pixels = decoder.slot[store];
    frame.number = number;
    p.decoded_frames = p.decoded_frames + 1;
    p.video_packets.release(packet);  // last: if the queue is drained, the decoder has stopped too
    if (count % 32 == 0) vTaskDelay(1);  // give the idle task some time
  }
  xSemaphoreGive(p.finished);
  vTaskDelete(nullptr);
}
