# ELV1: Real-time 24 FPS video on an ESP32-S3

**Full-motion 800x448 film. No video hardware. Better compression than H.264.**

A video codec built from scratch for a few-dollar microcontroller. At the same quality it needs 6% fewer bits than H.264 High
and 34% fewer than H.264 Baseline ([how we measured](#why-not-just-h264-or-h265)).

![Decoded ELV1 output](docs/demo.webp)

*Actual ELV1 decoder output at 800x448 and 400 kbps, scaled down for this page. Clip: Tears of Steel, (CC) Blender Foundation.*

**400 kbps, 1.5x crops, source on the left**

![Source and ELV1 side by side](docs/quality.png)

## Why not just H.264 or H.265?

They are great codecs, and H.265 compresses better than ELV1. The problem is decoding them here.

**Bits needed for the same quality** (800x448, x264 and x265 at `veryslow`)

![Bits needed for the same quality](docs/bits.svg)

ELV1 beats H.264 High by a small margin and stays inside the CPU budget of the chip while doing it. The Baseline profile,
which the fast ESP32 decoders support, needs about 50% more bits. By SSIM the order is the same: H.265 81, ELV1 100,
High 111, Baseline 159. Reproduce it with `tools/compare.py`.

**What an ESP32-S3 can decode in software**

| Decoder | Picture | Speed | |
|---|---|---|---|
| **ELV1** | 800x448 film | **24 fps, no late frames** | including display and audio |
| H.264 Baseline, [VideoJet](https://github.com/ChirayuR/VideoJet) | 800x480 moving map | 17.6 fps | decode only |
| H.264 Baseline, Espressif `esp_h264` | same clip, same author | 9.1 fps | decode only |
| H.264 High, [FFmpeg port](https://github.com/menemy/esp-codec-bench) | 466x466 | 10.7 fps | including display |
| H.265 Main, [FFmpeg port](https://github.com/menemy/esp-codec-bench) | 320x192 | 11.1 fps | decode only |

The other rows are figures published by those projects, on their own clips and boards, so read them as orders of magnitude.
VideoJet is much faster on mostly static screens, which is what it was built for.

## Measured on real hardware

**Tested on:** [Waveshare ESP32-S3-Touch-LCD-7](https://www.waveshare.com/esp32-s3-touch-lcd-7.htm) (ESP32-S3 at 2 x 240 MHz, 8 MB PSRAM, 800x480 RGB panel, SD card).

| Screen on, audio decoding on | |
|---|---|
| Picture | 800x448, 24 fps, 400 kbps, Y-PSNR 39.4 dB |
| Late frames in the 60 s demo clip | **0** |
| CPU load | core 1 (decoding) 77–95%, core 0 (deblocking, display, audio) 62–68% |
| One hour of film at this bitrate | about 195 MB with sound |

## Try it in two minutes

You need a Waveshare ESP32-S3-Touch-LCD-7, a USB cable in its **UART** port and `pip install esptool`. This replaces the firmware on the board.
Get the files from the [latest release](https://github.com/emresurucu/ELV1/releases/latest).

**A. Flash only, no SD card.** One file with the player and the 60-second demo:

    python -m esptool --chip esp32s3 -b 921600 write_flash 0x0 ELV1-demo-flash.bin

**B. SD card, for whole films.** Copy `FILM.ELV` to the root of a FAT32 card, insert it, then:

    python -m esptool --chip esp32s3 -b 921600 write_flash 0x0 ELV1-player-sd.bin

Touch the picture to pause, drag the bar to seek. If a card with `FILM.ELV` is inserted, it is played instead of the demo.

**Your own video** (macOS or Linux; needs ffmpeg, libopus and a C++ compiler):

    tools/encode.sh movie.mp4 FILM.ELV

## How is that possible?

- **The encoder knows the chip.** Each decision weighs quality, bits *and the CPU cycles it will cost on an ESP32-S3*, using a
  model fitted to 2,877 frames timed on the board. It simulates the player and re-encodes whatever would arrive late.
- **The memory bus is the real limit**, so frames move between PSRAM and internal RAM by DMA, and there is no RGB framebuffer.
- **Both cores and the S3's SIMD unit** share the work: interpolation, inverse DCT, deblocking and colour conversion are vectorised.

More in [docs/DESIGN.md](docs/DESIGN.md), including what we tried and dropped, and how to use the decoder in your own project.

## Limits

- Videos must be converted first; this is not an H.264 player. No Wi-Fi streaming.
- 800x448 at 24 fps is the ceiling of this chip. In very busy scenes the encoder lowers quality to stay in real time.
- The board has no audio output. Sound is decoded in sync but silent until you add an I2S amplifier and fill in `write_audio()`.
- The player is written for this one board. The decoder itself has no board dependencies and also runs on a PC; other ESP32-S3 boards are untested.
- Young project, one developer board tested. The file format may still change.

## Repository

| | |
|---|---|
| `decoder/` | The decoder: portable C++ plus ESP32-S3 SIMD |
| `encoder/`, `audio_enc/`, `tools/` | PC encoder and decoder, audio encoder, conversion and comparison scripts |
| `esp32s3_player/` | Film player (ESP-IDF 5.5): `idf.py build flash` |
| `esp32s3_bench/`, `simd_test/` | On-board benchmark, SIMD simulator, fuzzer |

## License

[MIT](LICENSE). The audio decoder is trimmed from libopus and keeps its
[BSD license](esp32s3_bench/components/elv_audio/src/COPYING_OPUS). The demo clip and images are from *Tears of Steel*,
(CC) Blender Foundation | [mango.blender.org](https://mango.blender.org), [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/),
cropped to 16:9, scaled and re-encoded. Developed with the help of Claude Code.

The codec uses techniques that are common in modern video coding. No patent search was done; check this before commercial use.
