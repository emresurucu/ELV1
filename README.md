<p align="center"><img src="docs/logo.svg" width="80" alt="ELV1 logo"></p>

<h1 align="center">ELV1</h1>

<p align="center"><b>Real-time 24 FPS video on an ESP32-S3.</b><br>
Full-motion 800x448 film on a few-dollar microcontroller.<br>
No video hardware. Better compression than H.264.</p>

<p align="center">
  <a href="#quick-start"><b>Quick start</b></a> ·
  <a href="https://github.com/emresurucu/ELV1/releases/latest"><b>Download</b></a> ·
  <a href="docs/DESIGN.md"><b>How it works</b></a>
</p>

<p align="center">
  <a href="https://github.com/emresurucu/ELV1/releases/latest"><img src="https://img.shields.io/github/v/release/emresurucu/ELV1?label=release" alt="Latest release"></a>
  <img src="https://img.shields.io/badge/chip-ESP32--S3-e7352c" alt="ESP32-S3">
  <img src="https://img.shields.io/badge/ESP--IDF-5.5-e7352c" alt="ESP-IDF 5.5">
  <img src="https://img.shields.io/badge/encoder-Linux%20%C2%B7%20macOS-555" alt="Encoder for Linux and macOS">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT license"></a>
</p>

<p align="center"><a href="https://youtu.be/s5uoTiaUXoc"><img src="docs/board.webp" width="800" alt="A film playing on the ESP32-S3 board with live statistics: 24 fps, 0 late frames"></a><br>
<sub>Filmed on a Waveshare ESP32-S3-Touch-LCD-7 at 800x448, 24 fps, 400 kbps. <a href="https://youtu.be/s5uoTiaUXoc">Watch the full video on YouTube</a> or <a href="docs/board.mp4">as an MP4</a> (no sound).<br>
Clip: Tears of Steel, (CC) Blender Foundation.</sub></p>

<p align="center"><img src="docs/quality.png" width="800" alt="Two film frames, source on the left and ELV1 on the right"><br>
<sub>Source on the left, ELV1 at 400 kbps on the right. 1.5x crops.</sub></p>

> **This is the `development` branch.** One core now does all the decoding, so the other one is free for the screen and sound,
> and should have room left for Wi-Fi or your own code. Files made with v1.1 or older have to be encoded again.
> The measurements below are still from the released versions.

ELV1 is a **video codec**, a **PC encoder** and a **film player**, built from scratch for one small chip.
The encoder knows what every block costs to decode on an ESP32-S3, and spends bits and quality to keep the film within its CPU budget.

| | |
|---|---|
| **Smooth** | 24 fps with 0 late frames in the 60-second demo, screen and audio decoding on |
| **Small files** | About 195 MB for an hour of 800x448 film with sound |
| **Complete player** | Whole films from an SD card, touch controls, seeking, live statistics |
| **Yours to use** | MIT license, a portable C++ decoder with S3 SIMD, no heap use in the decoder |

## Why not just H.264 or H.265?

They are great codecs, and H.265 compresses better than ELV1. The problem is decoding them on this chip.

<p align="center"><img src="docs/bits.svg" width="800" alt="Relative bitrate at equal PSNR: H.265 76, ELV1 100, H.264 High 106, H.264 Baseline 152"></p>

At the same quality ELV1 needs **6% fewer bits than H.264 High** and **34% fewer than H.264 Baseline**, the profile that the fast
ESP32 decoders support. By SSIM the order is the same: H.265 81, ELV1 100, High 111, Baseline 159.
Reproduce it with [`tools/compare.py`](tools/compare.py).

### What an ESP32-S3 can decode in software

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

| | |
|---|---|
| **Board** | [Waveshare ESP32-S3-Touch-LCD-7](https://www.waveshare.com/esp32-s3-touch-lcd-7.htm): 2 x 240 MHz, 8 MB PSRAM, 800x480 RGB panel, SD card |
| **Clip** | 60 s of Tears of Steel, 800x448, 24 fps, 400 kbps, Y-PSNR 39.4 dB |
| **Late frames** | **0** |
| **Core 1** | 77–95%: decoding |
| **Core 0** | 62–68%: deblocking, display, audio, SD card |

## Quick start

You need the [Waveshare ESP32-S3-Touch-LCD-7](https://www.waveshare.com/esp32-s3-touch-lcd-7.htm) and a USB data cable in its **UART** port.

### 1. Install the flashing tool

```sh
pip install esptool
```

### 2. Choose how to try it

Download the files from the [latest release](https://github.com/emresurucu/ELV1/releases/latest). Flashing replaces the firmware on the board.

| Flash only, no SD card | SD card, for whole films |
|---|---|
| Player and 60-second demo in one file: `ELV1-demo-flash.bin` | Copy `FILM.ELV` to the root of a FAT32 card and insert it. Then flash `ELV1-player-sd.bin` |

```sh
python -m esptool --chip esp32s3 -b 921600 write_flash 0x0 ELV1-demo-flash.bin
```

```sh
python -m esptool --chip esp32s3 -b 921600 write_flash 0x0 ELV1-player-sd.bin
```

Touch the picture to pause and drag the bar to seek. If a card with `FILM.ELV` is inserted, it plays instead of the demo.

### 3. Play your own video

On Linux or macOS with ffmpeg, libopus and a C++ compiler:

```sh
git clone https://github.com/emresurucu/ELV1
cd ELV1
tools/encode.sh movie.mp4 FILM.ELV
```

Copy `FILM.ELV` to the SD card. That's it.

<details>
<summary><b>Build the player from source</b></summary>

With ESP-IDF 5.5:

```sh
cd esp32s3_player
idf.py build flash monitor
```

</details>

## How it works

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

## Documentation

| Where | Contents |
|---|---|
| [Design notes](docs/DESIGN.md) | Codec, file format, player pipeline, what we tried and dropped, using the decoder in your project, tests |
| [`decoder/`](decoder) | The decoder: portable C++ plus ESP32-S3 SIMD |
| [`encoder/`](encoder), [`audio_enc/`](audio_enc) | PC encoder and decoder, audio encoder |
| [`tools/`](tools) | Conversion script and the H.264/H.265 comparison |
| [`esp32s3_player/`](esp32s3_player) | Film player for the board |
| [`esp32s3_bench/`](esp32s3_bench), [`simd_test/`](simd_test) | On-board benchmark, SIMD simulator, fuzzer |

Tried it on another board? [Open an issue](https://github.com/emresurucu/ELV1/issues) with your results.

## Credits

- [@ryzen3100](https://github.com/ryzen3100): about 5 times faster encoder, 7% faster decoder and 32x32 blocks
  ([#2](https://github.com/emresurucu/ELV1/pull/2), [#3](https://github.com/emresurucu/ELV1/pull/3), [#4](https://github.com/emresurucu/ELV1/pull/4))

## License

[MIT](LICENSE). The audio decoder is trimmed from libopus and keeps its
[BSD license](esp32s3_bench/components/elv_audio/src/COPYING_OPUS). The demo clip and images are from *Tears of Steel*,
(CC) Blender Foundation | [mango.blender.org](https://mango.blender.org), [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/),
cropped to 16:9, scaled and re-encoded. Developed with the help of Claude Code.

The codec uses techniques that are common in modern video coding. No patent search was done; check this before commercial use.
