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
Every mode decision minimises `J = distortion + λ·bits + μ·cycles`. The cycle term comes from a model fitted to frames
timed on a real ESP32-S3 (`encoder/cost_model.h`). The encoder also simulates the player's frame queue and predicts
whether the rest of a group will be on time. Small misses are corrected frame by frame; after a large one the group is
encoded again with cheaper choices for all its frames.

This is the main difference from using an existing encoder: x264 can restrict its tools, but it does not know what
a particular block costs on this CPU and this memory bus.

## File format
Header (32 bytes), groups, seek index. Each group starts with an I frame (at most 240 frames), decodes on its own and
carries the audio of the same time span: standard Opus packets, CELT-only, mono, 48 kHz, 20 ms. Groups store the number
of their first frame and first audio packet, so sound and picture stay aligned after a seek or a damaged section.
The four-byte signature is `ELV5` (since v1.2). Files from earlier versions have to be encoded again. In v1.2 the headers of each
macroblock row come before the residual of the row above it, so the decoder knows one row ahead which reference pixels it needs. Field layout: `FileHeader` and `GroupHeader`
in `components/elv1/decoder/elv_dec.h`. Sides are multiples of 16, up to 2048.

## Player

    SD -> PSRAM ring -> core 1: the whole decoder, in internal RAM
                          ^ DMA: reference tiles   | DMA: finished rows
                        frame slots (PSRAM), 64-byte tiles
                          | DMA
                        core 0: YUV to RGB (SIMD) -> RGB panel; audio, SD, touch

- **No full-screen framebuffer.** The panel is fed from 8-line buffers in internal RAM. Only the YUV frame is read from PSRAM.
- **The panel refreshes at a multiple of the film rate** (47.95 Hz for 23.976 fps), so every frame stays up equally long.
- **The frame queue absorbs peaks.** A single frame may take longer than its 42 ms slot without a visible stall.

## The decoder and the memory
Frames do not fit in internal RAM, and the external PSRAM is the bottleneck: the processor would spend much of its time
waiting for it. So the processor never touches a frame.

- **Frames are stored as 64-byte tiles** (16x4 pixels), one DMA burst each.
- **The headers of a row are read one row early.** The decoder then knows which reference tiles the coming blocks need, and
  DMA brings them to internal RAM while the previous row is being decoded.
- **Finished rows go back by DMA too.**
- **The screen and the SD card go first.** Their DMA channels have a higher priority than the decoder's, so a busy scene cannot
  disturb them. At equal priority, SD reads fail with CRC errors. The component gives every other DMA channel priority by itself.

**Traps:** `ee.vldbc.8` does not advance its address register. SIMD stores silently ignore the low address bits.
A memory-to-memory DMA channel with a higher priority than the panel's own channel starves the panel. The panel does not
accept a 25 Hz refresh reliably. `IRAM_ATTR` has no effect on a function that the compiler inlines into a caller in flash.
The player's log line shows where the slowest screen buffer fill lost its time.

### 32x32 blocks
Four macroblocks (2x2, aligned) can share one motion, sent once. The block is either skipped as a whole, or each of its
macroblocks has a bit that tells whether a residual follows. Split motion, transforms and intra stay at 16x16. The lower half
takes its motion from the row above, so the row buffers do not grow. Macroblocks at the right and bottom edge that do not
fill a 32x32 block are coded one by one.

## Using only the decoder
To play films in your own project, use the [`elv1` component](../components/elv1). This section is for programs that want to read
the file and manage the frames themselves, or that do not run on an ESP32.

`components/elv1/decoder/` is self-contained. Include `elv_dec.h`, add `elv_pie.S`, define `ELV_PIE`, and set `ELV_MAXW` to your widest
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

    cd components/elv1/decoder
    T=../../../simd_test
    for t in hash pietest; do g++ -std=c++17 -O2 -w -I. -I$T -o $T/$t $T/$t.cpp; done
    $T/hash ../../../sample/tears_of_steel_60s.elv > /tmp/a
    $T/pietest ../../../sample/tears_of_steel_60s.elv | cut -d' ' -f1 > /tmp/b && cmp /tmp/a /tmp/b && echo identical

On the board (the expected picture hash for the sample is `fb01c664`):

    cd esp32s3_bench && idf.py build flash
    parttool.py write_partition --partition-name=video --input ../sample/tears_of_steel_60s.elv
    parttool.py write_partition --partition-name=audio --input ../sample/tears_of_steel_60s.ela
    idf.py monitor

**Quad PSRAM is too slow for 800x448.** An M5Stack CoreS3 SE (quad at 80 MHz, about 40 MB/s peak instead of 160) decodes the
sample correctly, but needs 18.5 Mcycles per frame in this benchmark, about 13 fps
([#5](https://github.com/emresurucu/ELV1/issues/5), measured with v1.0.0). An octal board with its PSRAM clock lowered to the same 40 MB/s peak
got 12.0 fps with v1.0.0 on two cores, and 17.8 fps with this version on one. Use a smaller picture on such boards.

**Encoding for another board.** Two encoder options describe it: `-mem`, the PSRAM speed (`octal`, `quad` or the MB/s that the
benchmark prints), and `-cpu`, the share of one core the decoder may use (default 90 %). The rest is the reserve for errors of the
model. The cycle model was fitted with fast memory; on slower memory a frame takes `(cycles³ + (a · bytes moved)³)^⅓`, because
DMA moves pixels while the core computes. The same formula says what an extra tile or an extra cycle costs in each frame, so on a
slow board the encoder saves mostly memory traffic, and on a fast one mostly computing. Every frame is written once and read
about once whatever the encoder does; where that alone takes most of the time, it refuses and suggests a smaller picture.
