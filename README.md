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

> **This is the `development` branch.** The component and the examples are new since v1.2 and not released yet.

## What it is

<p align="center"><img src="docs/split.png" width="800" alt="Your computer converts the film once. The ESP32-S3 only decodes and plays it, on one core"></p>

- **The chip does not encode.** You convert a film once on your computer. ELV1 is designed to make the chip's half, decoding, as easy as possible
- **One core is enough.** v1.2 decodes on a single core. The other one runs the screen and sound, and should have room left for Wi-Fi or your own code
- **Small files.** About 195 MB for an hour of 800x448 film with sound
- **A complete player.** SD card, touch controls, seeking and live statistics

## Quick start

You need a [Waveshare ESP32-S3-Touch-LCD-7](https://www.waveshare.com/esp32-s3-touch-lcd-7.htm), a USB cable in its **UART** port and a FAT32 SD card.

**1. Convert a film.** On Linux or macOS with ffmpeg, libopus and a C++ compiler:

```sh
git clone https://github.com/emresurucu/ELV1
cd ELV1
tools/encode.sh movie.mp4 FILM.ELV
```

**2. Copy `FILM.ELV`** to the SD card and insert it.

**3. Flash the player.** Download `ELV1-player-sd.bin` from the [latest release](https://github.com/emresurucu/ELV1/releases/latest):

```sh
pip install esptool
python -m esptool --chip esp32s3 -b 921600 write_flash 0x0 ELV1-player-sd.bin
```

No SD card? Flash `ELV1-demo-flash.bin` instead. It includes a one-minute film.

<details>
<summary>Build the player from source</summary>

With ESP-IDF 5.5:

```sh
cd esp32s3_player
idf.py build flash monitor
```

</details>

### Another ESP32-S3 board?

The encoder plans every scene for the speed of the board. Tell it which memory yours has, and it makes the heavy frames lighter:

```sh
tools/encode.sh movie.mp4 FILM.ELV 22 quad    # quad PSRAM: fits the film into 640x352
```

If a film is too large for the board, the encoder says so and suggests a size.

The player above only supports the Waveshare board. There are small [examples](examples) for the **M5Stack CoreS3**, the
**ESP32-S3-BOX-3** and **any board with an ST7789 SPI display**, and one that plays a film over **Wi-Fi**.

### In your own project

The [`elv1` component](components/elv1) plays a film in a few lines:

```c
elv_config_t config = ELV_CONFIG_DEFAULT();
config.path = "/sd/FILM.ELV";
elv_open(&config, &film);
while (elv_wait_frame(film)) {
    // elv_rgb565() gives you the rows for your display
}
```

## How fast is it?

<p align="center"><img src="docs/speed.png" width="800" alt="Frames per second at 800x448. v1.2: 42.5 on one core. v1.1: 35.4 on two cores, 28.7 on one. v1.0: 31.4 on two cores, 25.6 on one"></p>

**The second core is no longer needed.** An average just above 24 is not enough: heavy scenes take much longer than quiet ones.
That is why the v1.0 and v1.1 players share the work between both cores. v1.2 is 1.7 times as fast as v1.0 on one core,
so a single core has room to spare.

<sub>Average over 1,000 frames of the same film clip at `-q 22`, decoding only. The two-core results of v1.0 and v1.1 leave out a memory shortcut (DMA) that their player uses, so the player itself is somewhat faster.</sub>

## How small are the files?

<p align="center"><img src="docs/size.png" width="800" alt="File size at equal quality: H.265 76, ELV1 100, H.264 High 106, H.264 Baseline 152"></p>

H.265 is smaller still, but too heavy for this chip at this size.

<sub>Equal PSNR on three Tears of Steel clips, measured with v1.0 against x264 and x265 at `veryslow`. Reproduce it with [`tools/compare.py`](tools/compare.py).</sub>

## How it works

1. The **encoder** knows what each block costs to decode on this chip and keeps every scene within the time budget.
2. The **decoder** runs on one core from internal RAM. DMA brings reference pixels in and takes finished rows out.
3. The **player** converts each frame to RGB on the fly, so it needs no full-screen framebuffer.

More in the [design notes](docs/DESIGN.md).

## Questions people ask

**Can the ESP32-S3 record or encode ELV1 video?**
No. Encoding needs a computer. The chip only plays.

**Why not MJPEG?**
MJPEG stores every frame as a full picture, so the files get much bigger. ELV1 mostly stores what changes between frames.

**Why not H.264 or H.265?**
They are great codecs, but software decoders for them are too slow on this chip for film at this size. ELV1 was built around what the chip is good at.

**What was the hard part?**
Memory, not the processor. Frames live in external PSRAM, which is slow to reach. v1.2 fetches the pixels it needs ahead of time.

**Is there sound?**
The sound is Opus and is decoded in real time, but this board has no audio output. Add an I2S amplifier and fill in `write_audio()`.

## Good to know

- Films must be converted first. Files made for v1.1 or older must be converted again.
- The full player supports one board; the [component](components/elv1) works on any ESP32-S3 with PSRAM. The decoder is portable C++ and also runs on a PC.
- Wi-Fi playback is new and works up to 640x352.

## Credits

[@ryzen3100](https://github.com/ryzen3100): about 5 times faster encoder, 7% faster decoder and 32x32 blocks.

Tried it on another board? [Open an issue](https://github.com/emresurucu/ELV1/issues) with your results.

## License

[MIT](LICENSE). The audio decoder is trimmed from libopus and keeps its [BSD license](components/elv1/audio/COPYING_OPUS). The demo clip and images are from *Tears of Steel*, (CC) Blender Foundation | [mango.blender.org](https://mango.blender.org), [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/), cropped to 16:9, scaled and re-encoded. Developed with the help of Claude Code.

The codec uses techniques that are common in modern video coding. No patent search was done; check this before commercial use.
