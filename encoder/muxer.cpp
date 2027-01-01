#include "muxer.h"

#include <strings.h>

bool load_audio(Muxer& muxer) {
  if (opt.audio.empty() || muxer.audio.load(opt.audio)) return true;
  printf("%s: cannot read audio or not ELA\n", opt.audio.c_str());
  return false;
}

// If audio and video lengths differ, most likely the wrong file or wrong frame rate was given.
void check_audio_length(const Muxer& muxer) {
  if (!muxer.audio.packet_ms) return;
  const double video = muxer.frame_count / frame_rate.fps(), audio = muxer.audio.count() * muxer.audio.packet_ms / 1e3;
  printf("audio %.2f s, video %.2f s, %.1f kbps audio\n", audio, video, muxer.audio_bytes * 8e-3 / video);
  if (fabs(audio - video) > 0.5) printf("WARNING: audio and video durations differ by %.2f s\n", audio - video);
}

// Join .elv files without re-encoding. Old ELV1 and ELV2 files are also converted to ELV3; ELV4 stays as it is.
// Audio is given with -audio; with a single input and no -audio, the input's audio is kept.
int join_files() {
  Muxer muxer;
  if (!load_audio(muxer)) return 1;
  int W = 0, H = 0;
  for (auto& path : opt.inputs) {
    vector<u8> data;
    read_file(path, data);
    if (data.size() > 4 && !memcmp(data.data(), "ELV2", 4)) data[3] = '3';  // only difference is the missing group headers
    const bool old = data.size() > 16 && !memcmp(data.data(), "ELV1", 4);
    FileHeader header;
    if (old) {
      const u8* b = data.data();
      header = {b[4] | b[5] << 8, b[6] | b[7] << 8, b[8] | b[9] << 8, b[10] | b[11] << 8,
                uint32_t(b[12] | b[13] << 8 | b[14] << 16)};
    } else if (data.size() < FILE_HDR || !read_file_header(data.data(), header)) {
      printf("%s: not an ELV file\n", path.c_str());
      return 1;
    }
    if (!W) {
      W = header.W;
      H = header.H;
      frame_rate.num = header.fps_num;
      frame_rate.den = header.fps_den;
      if (!muxer.open(opt.output, W, H)) {
        puts("cannot open output");
        return 1;
      }
    }
    if (header.W != W || header.H != H || header.fps_num != frame_rate.num || header.fps_den != frame_rate.den) {
      printf("%s: different size or frame rate\n", path.c_str());
      return 1;
    }
    const bool keep_audio = opt.audio.empty() && header.audio_packet_ms;
    if (keep_audio && opt.inputs.size() > 1) {
      puts("when joining files with audio, give the film's audio with -audio");
      return 1;
    }
    if (keep_audio) {
      muxer.audio.packet_ms = header.audio_packet_ms;
      muxer.audio.skip = header.audio_skip;
    }
    vector<EncodedFrame> frames;
    const size_t header_size = old ? 8 : HDR;
    size_t pos = old ? 16 : FILE_HDR;
    for (uint32_t i = 0; i < header.frames; i++) {
      const size_t frame_pos = skip_group_header(data.data() + pos, data.size() - pos) - data.data();
      if (keep_audio && frame_pos > pos) muxer.audio.add(data.data() + pos + GROUP_HDR, frame_pos - pos - GROUP_HDR);
      pos = frame_pos;
      const u8* b = data.data() + pos;
      const size_t size = pos + header_size <= data.size() ? b[0] | b[1] << 8 | b[2] << 16 : 0;
      if (pos + header_size + size > data.size() || (!i && (b[3] & 3) != FRAME_I)) {
        printf("%s: corrupt, frame %u\n", path.c_str(), i);
        return 1;
      }
      EncodedFrame frame;
      frame.type = b[3] & 3;
      frame.deblock = b[3] >> 2 & 7;
      frame.has_block32 = !old && (b[3] >> 5 & 1);
      frame.qp = b[4];
      frame.refs[0] = b[5] & 15;
      frame.refs[1] = b[5] >> 4;
      frame.store = b[6] & 15;
      frame.disp = old ? b[6] >> 4 | b[7] << 4 : b[7] | b[8] << 8 | b[9] << 16;
      frame.payload.assign(b + header_size, b + header_size + size);
      frames.push_back(std::move(frame));
      pos += header_size + size;
    }
    muxer.append(frames, header.frames);
  }
  if (!muxer.close()) {
    puts("cannot write output");
    return 1;
  }
  check_audio_length(muxer);
  printf("%zu files, %d frames, %d I frames, %.1f MB\n", opt.inputs.size(), muxer.frame_count, muxer.key_count,
         muxer.bytes / 1e6);
  return 0;
}

bool is_elv(const std::string& path) {
  char magic[4] = {0};
  const size_t dot = path.rfind('.');
  if (dot == std::string::npos || strcasecmp(path.c_str() + dot, ".elv")) return false;
  FILE* f = fopen(path.c_str(), "rb");
  if (!f) return false;
  const bool ok = fread(magic, 1, 4, f) == 4 && !memcmp(magic, "ELV", 3);
  fclose(f);
  return ok;
}
