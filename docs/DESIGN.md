# How ELV1 works

## Codec
A deliberately chosen subset of the ideas in H.264 and HEVC, picked for what an ESP32-S3 can decode cheaply.

- 16x16 macroblocks with 16x16, 16x8, 8x16 and 8x8 motion partitions; forward, backward and bidirectional prediction; merge and skip with 4 candidates
- 32x32 blocks where four macroblocks share one motion
- Quarter-pel luma with a multiplication-free 6-tap filter, 1/8-pel chroma
- 4x4, 8x8 and 16x16 integer DCT, 12 intra modes, in-loop deblocking
- Context-adaptive binary range coder with one adaptive probability per context and trained start values
- Hierarchical B pyramid of 8 frames, 16 where little changes; 12 frame slots
- The decoder uses no heap, no floating point and no division

### The encoder knows the chip
Every mode decision minimises `J = distortion + λ·bits + μ·cycles`. The cycle term comes from a model fitted to 2,877
frames timed on a real ESP32-S3; 90% of its frame predictions are within ±10%. The encoder also simulates the
player's frame queue and predicts whether the rest of a group will be on time. Small misses are corrected frame by
frame; after a large one the group is encoded again with cheaper choices for all its frames.

This is the main difference from using an existing encoder: x264 can restrict its tools, but it does not know what
a particular block costs on this CPU and this memory bus.

## File format
Header (32 bytes), groups, seek index. Each group starts with an I frame (at most 240 frames), decodes on its own and
carries the audio of the same time span: standard Opus packets, CELT-only, mono, 48 kHz, 20 ms. Groups store the number
of their first frame and first audio packet, so sound and picture stay aligned after a seek or a damaged section.
The four-byte signature is `ELV5` (since v1.2). Files from earlier versions have to be encoded again. In v1.2 the headers of each
macroblock row come before the residual of the row above it, so the decoder knows one row ahead which reference pixels it needs. Field layout: `FileHeader` and `GroupHeader`
in `decoder/elv_dec.h`. Sides are multiples of 16, up to 2048.

## Player

    SD -> PSRAM ring -> core 1: the whole decoder, in internal RAM
                          ^ DMA: reference tiles   | DMA: finished rows
                        frame slots (PSRAM), 64-byte tiles
                          | DMA
                        core 0: YUV to RGB (SIMD) -> RGB panel; audio, SD, touch

- **No full-screen framebuffer.** The panel is fed from 8-line buffers in internal RAM. Only the YUV frame is read from PSRAM.
- **The panel refreshes at a multiple of the film rate** (47.95 Hz for 23.976 fps), so every frame stays up equally long.
- **The frame queue absorbs peaks.** A single frame may take longer than its 42 ms slot without a visible stall.

## What made the encoder fast
720 frames of Tears of Steel (five scenes, 800x448, `-q 22`), 22 threads on a Xeon X5650, before and after:

| | Before | After |
|---|---|---|
| Wall time | 57.7 s | 9.3 s |
| CPU time | 231 s | 35 s |
| Peak memory | 940 MB | 688 MB |
| File size | 1.693 MB | 1.677 MB |
| PSNR Y / YUV | 39.07 / 39.91 dB | 39.10 / 39.97 dB |
| Frames predicted to arrive late | 8 | 0 |

At equal quality over `-q 19..28` the bitrate changes by +0.8% (YUV PSNR), -0.3% (SSIM) and +2.8% (VMAF): compression
is about the same, not better.

- **Correcting frames instead of groups.** Half of all encoding work used to be thrown away.
- **Effort follows the bits** (`EFFORT` in `frame_encoder.cpp`). P frames are 1 in 8 but take 40% of the bits.
- **Blocks that must quantize to zero are recognized** from their energy, before any transform.
- **Integer SIMD transform**, cost tables for quantization, and 8 search planes per frame instead of 16.

**Tried and dropped:** stopping SATD once it exceeds the best cost (slower, and 1% larger files), profile-guided and
link-time optimization (no gain), taking skip in B frames whenever coding the residual does not pay off (visible blocks in
dark areas), raising QP only for the frames left in a group (the same). Averages hid the last two; look at single frames.

## What made the decoder fast
Measured on the board, on different scenes and versions, so the rows do not add up.

| Change | Effect |
|---|---|
| Run the decoder from internal RAM instead of flash | Decode time roughly halved in heavy scenes |
| SIMD for the inverse DCT and deblocking | About 11% faster decoding |
| Deblocking and PSRAM writes on the second core | 8.33 → 7.34 Mcycles/frame |
| DMA for PSRAM writes and display reads | 7.45 → 6.66 Mcycles/frame, core 0 load 79% → 52% |
| Ten times larger μ in the encoder | 7–9% less CPU for 3% more bits |

PSRAM is the bottleneck: before DMA, about 45% of the decode time was PSRAM traffic. It also bounds what is left to gain.
The bus moves at most 160 MB/s; reading and writing one 800x448 frame takes 6.7 ms of that, or 1.6 Mcycles. Even a
decoder that computed nothing could be only about 4 times faster than the 6.66 Mcycles above.

Later decoder changes: stages kept out of line (`ELV_STAGE`), skipped MBs predicted in runs, cheaper row bookkeeping.
The compiler used to merge the decoder into one function whose stack frame was too large for short loads.

| Measured | Before | After |
|---|---|---|
| Player on the board, 60 s sample, average | 8.54 Mcycles/frame | 7.98 |
| Same, frames over 10 Mcycles | 186 | 133 |
| Instructions per frame on the decoding core (emulator), quiet scene | 2.97 M | 2.42 M |
| Same, busy scene | 3.86 M | 3.25 M |

The board timings are from a build that could also decode 32x32 blocks, which the sample does not use. The encoder's
cycle model (`cost_model.h`) still describes the older decoder: refitting it to new timings should turn the saving
into picture quality.

**Tried and dropped:** PSRAM at 120 MHz (5% faster, experimental in ESP-IDF, sensitive to temperature), prefetching
reference blocks (slower: cache preload, and DMA into internal RAM, which took 24% longer with the bus idle and 39% with the panel running), removing bidirectional prediction (9% more bits for 4–5% CPU), removing 8x8 partitions (no gain).

**Traps:** `ee.vldbc.8` does not advance its address register. SIMD stores silently ignore the low address bits.
Raising the priority of our own DMA channel starves the panel. The panel does not accept a 25 Hz refresh reliably.
`IRAM_ATTR` has no effect on a function that the compiler inlines into a caller in flash. After building the player, run
`esp32s3_player/check_iram.sh`. The player's log line shows where the slowest screen buffer fill lost its time.

### 32x32 blocks
Four macroblocks (2x2, aligned) can share one motion, sent once. The block is either skipped as a whole, or each of its
macroblocks has a bit that tells whether a residual follows. Split motion, transforms and intra stay at 16x16. The decoder
still works one 16-pixel row at a time: the lower half takes its motion from the row above, so the row buffers do not grow.
Macroblocks at the right and bottom edge that do not fill a 32x32 block are coded one by one.

The encoder first chooses the four macroblocks separately, then tries their motions and the merge candidates on all four
(`encoder/block32.cpp`). Five scenes of 144 frames, with the limit on decoding time lifted (`-tick 100`) so that both sides
have the same quality:

| Scene | Bitrate at equal PSNR Y, `-q 22..28` | Instructions per frame, decoding core, `-q 22` |
|---|---|---|
| Quiet (60 s) | -5.4% | 1.74 M -> 1.54 M (-12%) |
| 270 s | -2.7% | not run |
| 390 s | -6.0% | 3.23 M -> 3.10 M (-4%) |
| 452 s | -6.0% | not run |
| Busy (540 s) | -2.7% | 4.94 M -> 4.86 M (-2%) |

SSIM and VMAF give the same picture. With the usual limit, the encoder spends the saving on quality: the 720 test frames keep
their size and gain 0.2 dB. Costs: 36% more encoder CPU time, 2.5 KB more internal RAM. The instructions were counted in the
emulator. On the board, the 60 s sample re-encoded with these blocks plays correctly: 7.83 Mcycles per frame on average,
against 7.98 for the original file, which came from the older encoder.

A bit in the frame header tells whether 32x32 blocks are used.
64x64 was not built: only 12% of the picture lies in blocks of that size with identical motion.

## Using the decoder in your own project
`decoder/` is self-contained. Include `elv_dec.h`, add `elv_pie.S`, define `ELV_PIE`, and set `ELV_MAXW` to your widest
video (it sizes internal RAM). `esp32s3_bench/main/main.cpp` is the smallest complete example.

- Frames need 12 × width × height × 1.5 bytes of PSRAM, 6.5 MB at 800x448.
- `Work` must be 16-byte aligned, frame slots 64-byte aligned with 64 spare bytes at the end. Do not call from an ISR.
- Before `slot[store]` is overwritten, the frame it held must be off the screen. Frames arrive in decode order; show them by `disp`.
- Frames are stored as 64-byte tiles, chroma interleaved (`elv_tiles.h`). `untile_frame()` converts one to planes on a PC.
- On the ESP32-S3, set `decoder.mover` to the DMA engine of `elv_dma.h` and allocate `Work` with `MALLOC_CAP_DMA`. Without a
  mover the CPU copies the tiles itself, which is much slower from PSRAM.
- Check `ok` after `decode(data, bytes_left)`. The decoder was fuzzed under ASan, but it has not had a security audit.

## Tests
The SIMD assembly is generated by `simd_test/gen_pie.py` and can be run on a PC: a small simulator executes
`elv_pie.S` and the result is compared with plain C++, frame by frame.

    cd decoder
    for t in hash pietest; do g++ -std=c++17 -O2 -w -I. -I../simd_test -o ../simd_test/$t ../simd_test/$t.cpp; done
    ../simd_test/hash ../sample/tears_of_steel_60s.elv > /tmp/a
    ../simd_test/pietest ../sample/tears_of_steel_60s.elv | cut -d' ' -f1 > /tmp/b && cmp /tmp/a /tmp/b && echo identical

On the board (the expected picture hash for the sample is `fb01c664`):

    cd esp32s3_bench && idf.py build flash
    parttool.py write_partition --partition-name=video --input ../sample/tears_of_steel_60s.elv
    parttool.py write_partition --partition-name=audio --input ../sample/tears_of_steel_60s.ela
    idf.py monitor

The same firmware runs without a board in Espressif's QEMU (release 9.2.2-20261109 or later, for the SIMD instructions).
With `-icount shift=2,sleep=off`, the cycle counter advances by a fixed amount per instruction (1 per 6.2):

    qemu-system-xtensa -nographic -machine esp32s3 -m 8M -global driver=ssi_psram,property=is_octal,value=true \
      -drive file=flash.bin,if=mtd,format=raw -icount shift=2,sleep=off

The benchmark is there to check correctness and compare decoder changes. It does not place the decoder in internal RAM as the
player does, so it is slower than the player. The sample takes 7.3 Mcycles per frame here on one core (v1.0 needed 10.2 on two),
and 8.9 with audio decoding on the other core. Its heaviest frames go over the budget of 10 and are reported as late.

**Quad PSRAM is too slow for 800x448.** An M5Stack CoreS3 SE (quad at 80 MHz, about 40 MB/s peak instead of 160) decodes the
sample correctly, but needs 18.5 Mcycles per frame in this benchmark, about 13 fps
([#5](https://github.com/emresurucu/ELV1/issues/5), measured with v1.0.0). An octal board with its PSRAM clock lowered to the same 40 MB/s peak
got 12.0 fps with v1.0.0 on two cores, and 17.8 fps with this version on one. Use a smaller picture on such boards.
