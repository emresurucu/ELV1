// Output file: audio and video groups, seek index; joining of finished files.
#pragma once
#include "gop.h"
#include "input.h"

inline void put_u32(u8* out, uint32_t v) {
  for (int i = 0; i < 4; i++) out[i] = v >> 8 * i;
}

inline bool read_file(const std::string& path, vector<u8>& data) {
  FILE* f = fopen(path.c_str(), "rb");
  if (!f) return false;
  u8 buffer[65536];
  while (size_t n = fread(buffer, 1, sizeof buffer, f)) data.insert(data.end(), buffer, buffer + n);
  fclose(f);
  return true;
}

// The film's entire audio
struct AudioTrack {
  int packet_ms = 0, skip = 0;  // 0 = no audio
  vector<u8> data;              // packets back to back: 16-bit length, data
  vector<size_t> packets;       // position of each packet in data, total size at the end

  int count() const { return packets.empty() ? 0 : packets.size() - 1; }

  // Append packets; false if there is a partial packet
  bool add(const u8* b, size_t size) {
    if (packets.empty()) packets.push_back(0);
    data.insert(data.end(), b, b + size);
    while (packets.back() < data.size()) {
      const size_t at = packets.back();
      const size_t end = at + 2 <= data.size() ? at + 2 + (data[at] | data[at + 1] << 8) : data.size() + 1;
      if (end > data.size()) return false;
      packets.push_back(end);
    }
    return true;
  }
  // Header: audio_enc/elvaenc.c
  bool load(const std::string& path) {
    vector<u8> file;
    if (!read_file(path, file) || file.size() < 16 || memcmp(file.data(), "ELA1", 4) || !file[15]) return false;
    skip = file[12] | file[13] << 8;
    packet_ms = file[15];
    return add(file.data() + 16, file.size() - 16);
  }
};

// Writes segments, each starting with an I frame, into a single file, placing their audio in the groups.
// File layout: elv_dec.h, FileHeader and GroupHeader
class Muxer {
 public:
  AudioTrack audio;
  uint64_t bytes = 0, audio_bytes = 0;
  int frame_count = 0, key_count = 0;
  int late_frames = 0;  // frames missing display time when the whole file is played continuously (estimate)

  bool open(const std::string& path, int W, int H) {
    file_ = fopen(path.c_str(), "wb");
    W_ = W;
    H_ = H;
    slot_display_.fill(-1000);
    const u8 empty[FILE_HDR] = {0};
    if (file_) write(empty, FILE_HDR);
    return file_;
  }

  void append(const vector<EncodedFrame>& frames, int count) {
    const std::array<int, NREF> slot = map_slots(frames);
    for (size_t i = 0; i < frames.size(); i++) {
      const EncodedFrame& frame = frames[i];
      const int disp = frame_count + frame.disp, store = slot[frame.store];
      if (frame.type == FRAME_I) {
        size_t next = i + 1;
        while (next < frames.size() && frames[next].type != FRAME_I) next++;
        begin_group(disp, frame_count + (next < frames.size() ? frames[next].disp : count));
      }
      any_block32_ |= frame.has_block32;
      const size_t size = frame.payload.size();
      const u8 header[HDR] = {  // fields: Decoder::peek
        u8(size), u8(size >> 8), u8(size >> 16), u8(frame.type | frame.deblock << 2 | frame.has_block32 << 5), u8(frame.qp),
        u8(slot[frame.refs[0]] | slot[frame.refs[1]] << 4), u8(store), u8(disp), u8(disp >> 8), u8(disp >> 16),
      };
      write(header, HDR);
      write(frame.payload.data(), size);

      const double slot_free = (slot_display_[store] + 1 + PREROLL_FRAMES) * opt.tick_cycles;
      clock_ = std::max(clock_, slot_free) + frame.cycles;
      if (clock_ > (disp + PREROLL_FRAMES) * opt.tick_cycles) late_frames++;
      slot_display_[store] = disp;
    }
    frame_count += count;
  }

  bool close() {
    u8 header[FILE_HDR] = {
      'E', 'L', 'V', u8(any_block32_ ? '4' : '3'), u8(W_), u8(W_ >> 8), u8(H_), u8(H_ >> 8),
      u8(frame_rate.num), u8(frame_rate.num >> 8), u8(frame_rate.den), u8(frame_rate.den >> 8),
    };
    put_u32(header + 12, frame_count);
    put_u32(header + 16, bytes);
    put_u32(header + 20, key_count);
    header[24] = audio.packet_ms;
    header[26] = audio.skip;
    header[27] = audio.skip >> 8;
    write(index_.data(), index_.size());
    ok_ &= fseek(file_, 0, SEEK_SET) == 0 && fwrite(header, 1, FILE_HDR, file_) == FILE_HDR;
    ok_ &= fclose(file_) == 0;
    return ok_ && bytes < 1ull << 32 && frame_count < 1 << 24;
  }

 private:
  void write(const u8* data, size_t size) {
    ok_ &= fwrite(data, 1, size, file_) == size;
    bytes += size;
  }

  // Number of audio packets whose time falls before frame `frame`
  int packets_before(int frame) const {
    if (!audio.packet_ms) return 0;
    const int64_t ms = int64_t(frame) * 1000 * frame_rate.den, packet = int64_t(audio.packet_ms) * frame_rate.num;
    return std::min<int64_t>((ms + packet - 1) / packet, audio.count());
  }

  // Group header and audio of frames [first, end)
  void begin_group(int first, int end) {
    u8 entry[8];
    put_u32(entry, first);
    put_u32(entry + 4, bytes);
    index_.insert(index_.end(), entry, entry + 8);
    key_count++;

    const int packet = packets_before(first), packet_end = packets_before(end);
    const size_t size = packet_end > packet ? audio.packets[packet_end] - audio.packets[packet] : 0;
    u8 header[GROUP_HDR] = {'G', 'R', 'P', 0xFF};
    put_u32(header + 4, first);
    put_u32(header + 8, packet);
    put_u32(header + 12, packet_end - packet);
    put_u32(header + 16, size);
    write(header, GROUP_HDR);
    if (size) write(&audio.data[audio.packets[packet]], size);
    audio_bytes += size;
    if (size > MAX_GROUP_AUDIO) {
      puts("audio of one group is too large: lower -k or the audio bitrate");
      ok_ = false;
    }
  }

  // Segments number slots internally. Map the slot each uses first to the slot whose display in the
  // previous segment ends earliest, so the decoder does not wait at the boundary.
  std::array<int, NREF> map_slots(const vector<EncodedFrame>& frames) const {
    vector<int> used, free;
    for (auto& frame : frames)
      if (std::find(used.begin(), used.end(), frame.store) == used.end()) used.push_back(frame.store);
    for (int i = 0; i < NREF; i++) {
      free.push_back(i);
      if (std::find(used.begin(), used.end(), i) == used.end()) used.push_back(i);
    }
    std::stable_sort(free.begin(), free.end(), [&](int a, int b) { return slot_display_[a] < slot_display_[b]; });
    std::array<int, NREF> slot;
    for (int i = 0; i < NREF; i++) slot[used[i]] = free[i];
    return slot;
  }

  FILE* file_ = nullptr;
  int W_ = 0, H_ = 0;
  bool ok_ = true, any_block32_ = false;
  vector<u8> index_;
  double clock_ = 0;
  std::array<int, NREF> slot_display_;
};

bool load_audio(Muxer& muxer);
void check_audio_length(const Muxer& muxer);

// Is this an .elv file (to be joined instead of encoded)?
bool is_elv(const std::string& path);
int join_files();
