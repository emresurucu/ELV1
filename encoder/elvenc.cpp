// ELV encoder (PC; x86 SSE2 or ARM NEON).
//
// Every decision minimizes J = distortion + lambda * bits + mu * decoder_cycles (RDO).
// Modules:
//   options         command line
//   cost_model      decoder cycle model
//   bit_writers     range coder and bit estimator
//   syntax          writing counterparts of the readers in elv_dec.h
//   metrics         SAD, SATD, SSE
//   picture         frame with planes for motion search
//   transform       forward DCT, RDOQ, reconstruction
//   coarse_motion   motion between source frames at 1/4 resolution
//   motion_search   vectors and inter candidates of one MB
//   mode_decision   residual, intra and inter decision of one MB
//   block32         32x32 blocks: four MBs with one motion
//   frame_encoder   one frame
//   gop             hierarchical B, decoder queue
//   muxer           output file
//   input           Y4M reader, scene cuts
//   parallel        segments on threads
//
// The film is split into segments at I frames; segments are independent and encoded in parallel. Input
// is read as a stream, only segments being encoded are held in memory. Output does not depend on thread count.
#include "input.h"
#include "parallel.h"

static double psnr(double squared_error, double samples) {
  return 10 * log10(255. * 255 * samples / std::max(squared_error, 1.));
}

static void print_stats(const Muxer& muxer, const ParallelEncoder& encoder, int W, int H) {
  const RateStats& stats = encoder.stats;
  const Totals& t = encoder.totals;
  const int frames = muxer.frame_count;
  const double samples = double(frames) * W * H;
  printf("[retries %d, late groups %d, below-threshold groups %d, late frames %d] ", stats.retries, stats.late_groups,
         stats.low_quality_groups, muxer.late_frames);
  printf("%s q%d kbps %.1f Y %.2f U %.2f V %.2f YUV %.2f | Mcyc/f %.2f max %.2f | I%d P%d B%d b%d\n",
         opt.inputs[0].c_str(), opt.qp, (muxer.bytes - muxer.audio_bytes) * 8 * frame_rate.fps() / frames / 1000,
         psnr(t.sse[0], samples), psnr(t.sse[1], samples / 4), psnr(t.sse[2], samples / 4),
         psnr(t.sse[0] + t.sse[1] + t.sse[2], samples * 1.5), t.cycles / frames / 1e6, t.max_cycles / 1e6,
         t.count[0], t.count[1], t.count[2], t.count[3]);
  for (int i = 0; i < 4; i++)
    if (t.count[i])
      printf("   type%d: %.0f B/frame  %.2f Mcyc\n", i, t.type_bytes[i] / t.count[i], t.type_cycles[i] / t.count[i] / 1e6);
}

int main(int argc, char** argv) {
  if (!parse_options(argc, argv)) return 1;
  if (opt.inputs.empty()) {
    puts("elvenc input.y4m [-q 28] [-mem octal|quad|MB/s] [-cpu %] [-min dB] [-n frames] [-j threads] [-audio audio.ela] -o output.elv     encode (/dev/stdin works)\n"
         "elvenc 1.elv 2.elv ... [-audio audio.ela] -o output.elv                                         join without re-encoding");
    return 1;
  }
  if (is_elv(opt.inputs[0])) return join_files();

  init_tables();
  Y4mReader reader;
  if (!reader.open(opt.inputs[0])) return 1;
  opt.tick_cycles = opt.cpu / 100 * 240e6 / frame_rate.fps();
  // Film needs room above the least time of a frame: with less than this, all of it would be ruined and still be late.
  const double load = least_time(reader.W, reader.H) / opt.tick_cycles;
  if (load > 0.85) {
    const double scale = sqrt(0.7 / load);
    printf("%dx%d at %.3g fps is too much for this board (-mem, -cpu). Scale the film to about %dx%d, or lower its frame rate.\n",
           reader.W, reader.H, frame_rate.fps(), int(reader.W * scale) / 16 * 16, int(reader.H * scale) / 16 * 16);
    return 1;
  }
  Muxer muxer;
  if (!load_audio(muxer)) return 1;
  if (!muxer.open(opt.output, reader.W, reader.H)) {
    puts("cannot open output");
    return 1;
  }
  ParallelEncoder encoder(reader.W, reader.H, muxer);

  // Split into segments at I frames. Very short segments make the decoder queue harder to control.
  const int min_segment = 96;
  vector<PicturePtr> frames;
  vector<char> key;
  PicturePtr previous;
  int since_key = 0;
  for (int t = 0; t < opt.max_frames; t++) {
    PicturePtr picture = reader.next();
    if (!picture) break;
    const bool is_key = !previous || since_key + 1 >= KEY_INTERVAL ||
                        (since_key + 1 >= MIN_KEY_INTERVAL && is_scene_cut(*previous, *picture));
    since_key = is_key ? 0 : since_key + 1;
    if (is_key && (int)frames.size() >= min_segment) {
      encoder.submit(std::move(frames), std::move(key));
      frames.clear();
      key.clear();
    }
    frames.push_back(picture);
    key.push_back(is_key);
    previous = picture;
  }
  if (!frames.empty()) encoder.submit(std::move(frames), std::move(key));
  encoder.finish();
  if (!muxer.frame_count) {
    puts("no frames in input");
    return 1;
  }
  if (!muxer.close()) {
    puts("cannot write output");
    return 1;
  }
  check_audio_length(muxer);
  print_stats(muxer, encoder, reader.W, reader.H);
  if (muxer.late_frames)
    printf("warning: about %d frames will be late on this board. Use a smaller picture, a higher -q or a lower frame rate.\n",
           muxer.late_frames);
}
