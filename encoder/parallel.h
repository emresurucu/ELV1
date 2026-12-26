// Encodes segments on a pool of threads and writes them in order.
#pragma once
#include <unistd.h>

#include <chrono>
#include <condition_variable>
#include <map>
#include <mutex>
#include <thread>

#include "muxer.h"

struct Totals {
  double sse[3] = {0}, cycles = 0, max_cycles = 0;
  int count[4] = {0};
  double type_bytes[4] = {0}, type_cycles[4] = {0};

  void add(const EncodedFrame& frame) {
    const double bytes = HDR + frame.payload.size();
    for (int p = 0; p < 3; p++) sse[p] += frame.sse[p];
    cycles += frame.cycles;
    max_cycles = std::max(max_cycles, frame.cycles);
    count[frame.type]++;
    type_bytes[frame.type] += bytes;
    type_cycles[frame.type] += frame.cycles;
  }
};

// Distributes segments to threads, writes finished ones to the file in order.
class ParallelEncoder {
 public:
  RateStats stats;
  Totals totals;

  ParallelEncoder(int W, int H, Muxer& muxer) : W_(W), H_(H), muxer_(muxer) {
    // References held by one job: ~14 frames x 16 quarter-pel planes
    const double memory = double(sysconf(_SC_PHYS_PAGES)) * sysconf(_SC_PAGESIZE);
    const double worker_bytes = 14. * 16 * (W + 2 * Picture::PAD) * (H + 2 * Picture::PAD);
    const int cores = std::max(1u, std::thread::hardware_concurrency());
    int threads = opt.threads > 0 ? opt.threads : cores;
    threads = std::max(1, std::min(threads, int(memory * 0.3 / worker_bytes)));
    max_frames_ = std::max(1., memory * 0.2 / (W * H * 1.6));
    for (int i = 0; i < threads; i++) workers_.emplace_back([this] { work(); });
  }

  // Blocks until there is room if pending jobs are filling memory.
  void submit(vector<PicturePtr> frames, vector<char> key) {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait(lock, [&] { return !frames_held_ || frames_held_ + int(frames.size()) <= max_frames_; });
    frames_held_ += frames.size();
    queue_[submitted_++] = {std::move(frames), std::move(key)};
    changed_.notify_all();
  }

  void finish() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
    }
    changed_.notify_all();
    for (auto& worker : workers_) worker.join();
  }

 private:
  struct Job {
    vector<PicturePtr> frames;
    vector<char> key;
  };
  struct Result {
    vector<EncodedFrame> frames;
    int count;
  };

  void work() {
    std::unique_lock<std::mutex> lock(mutex_);
    for (;;) {
      changed_.wait(lock, [&] { return closed_ || !queue_.empty(); });
      if (queue_.empty()) return;
      const int number = queue_.begin()->first;
      Job job = std::move(queue_.begin()->second);
      queue_.erase(queue_.begin());
      lock.unlock();

      EncoderState state;
      RateStats job_stats;
      CoarseMotion coarse;
      state.source = &job.frames;
      state.coarse = &coarse;
      state.qp = opt.qp;
      state.codec.W = W_;
      state.codec.H = H_;
      state.codec.mbw = W_ / 16;
      state.codec.mbh = H_ / 16;
      encode_segment(state, job.key, job_stats);

      lock.lock();
      stats.add(job_stats);
      const int count = job.frames.size();
      frames_held_ -= count;
      frames_done_ += count;
      results_[number] = {std::move(state.out), count};
      for (auto it = results_.begin(); it != results_.end() && it->first == written_; it = results_.erase(it)) {
        for (auto& frame : it->second.frames) totals.add(frame);
        muxer_.append(it->second.frames, it->second.count);
        written_++;
      }
      const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_).count();
      if (isatty(2)) fprintf(stderr, "\r%d frames, %.1f frames/s ", frames_done_, frames_done_ / seconds);
      changed_.notify_all();
    }
  }

  const int W_, H_;
  Muxer& muxer_;
  int max_frames_;
  std::mutex mutex_;
  std::condition_variable changed_;
  std::map<int, Job> queue_;
  std::map<int, Result> results_;
  int submitted_ = 0, written_ = 0, frames_held_ = 0, frames_done_ = 0;
  bool closed_ = false;
  vector<std::thread> workers_;
  const std::chrono::steady_clock::time_point start_ = std::chrono::steady_clock::now();
};
