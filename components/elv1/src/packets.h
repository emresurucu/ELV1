// Queues of compressed video and audio between the reader and the decoders.
#pragma once
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/queue.h"

struct Packet {
  uint8_t* data;
  uint32_t size;
  uint32_t end;     // position freed once consumed (PacketQueue::head_)
  int32_t number;   // video: number of film frame 0 (may be negative after seek); audio: first packet time, ms
  bool first;       // video: the film looped
  bool restart;     // first packet after a seek
};

// Single producer, single consumer. Packets are always contiguous in the ring buffer.
class PacketQueue {
 public:
  bool init(uint32_t capacity, int max_packets) {
    capacity_ = capacity;
    memory_ = (uint8_t*)heap_caps_malloc(capacity, MALLOC_CAP_SPIRAM);
    queue_ = xQueueCreateWithCaps(max_packets, sizeof(Packet), MALLOC_CAP_SPIRAM);  // used once per frame
    return memory_ && queue_;
  }
  void free() {
    heap_caps_free(memory_);
    if (queue_) vQueueDeleteWithCaps(queue_);
  }
  // nullptr if no space. The returned space is queued by commit().
  uint8_t* reserve(uint32_t size) {
    if (size > capacity_ || !uxQueueSpacesAvailable(queue_)) return nullptr;
    uint32_t start = head_;
    const uint32_t offset = start % capacity_;
    if (offset + size > capacity_) start += capacity_ - offset;
    if (start + size - tail_ > capacity_) return nullptr;
    reserved_ = start;
    return memory_ + start % capacity_;
  }
  void commit(uint32_t size, int number, bool first, bool restart) {
    head_ = reserved_ + size;
    Packet packet = {memory_ + reserved_ % capacity_, size, head_, number, first, restart};
    xQueueSend(queue_, &packet, portMAX_DELAY);
  }
  // false if there was none for a while
  bool pop(Packet& packet) { return xQueueReceive(queue_, &packet, pdMS_TO_TICKS(50)); }
  void release(const Packet& packet) { tail_ = packet.end; }
  bool drained() const { return head_ == tail_; }
  int count() const { return uxQueueMessagesWaiting(queue_); }

 private:
  uint8_t* memory_ = nullptr;
  // Increasing counters. Capacity is a power of 2, so 32-bit overflow is harmless.
  uint32_t capacity_ = 0, head_ = 0, reserved_ = 0;
  volatile uint32_t tail_ = 0;
  QueueHandle_t queue_ = nullptr;
};
