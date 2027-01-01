<p align="center"><img src="docs/banner.svg" width="100%" alt="ELV1. Real films on a tiny chip"></p>

<p align="center">
  <a href="https://github.com/emresurucu/ELV1/releases/latest"><img src="https://img.shields.io/github/v/release/emresurucu/ELV1?style=for-the-badge&labelColor=24292f&label=release&color=fb8c00" alt="Latest release"></a>
  <img src="https://img.shields.io/badge/ESP32--S3-240_MHz-fb8c00?style=for-the-badge&labelColor=24292f&logo=espressif&logoColor=white" alt="ESP32-S3">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-fb8c00?style=for-the-badge&labelColor=24292f" alt="MIT license"></a>
  <a href="https://youtu.be/s5uoTiaUXoc"><img src="https://img.shields.io/badge/watch-demo-fb8c00?style=for-the-badge&labelColor=24292f&logo=youtube&logoColor=white" alt="Watch the demo"></a>
</p>

<p align="center"><b>A video codec and film player for the ESP32-S3.</b><br>
800x448 film at 24 fps, all in software, on a chip with no video hardware.</p>

<p align="center"><a href="https://youtu.be/s5uoTiaUXoc"><img src="docs/board.webp" width="800" alt="A film playing on the ESP32-S3 board with live statistics: 24 fps, 0 late frames"></a><br>
<sub>Filmed on a Waveshare ESP32-S3-Touch-LCD-7 at 800x448, 24 fps, 400 kbps. <a href="https://youtu.be/s5uoTiaUXoc">Watch the full video on YouTube</a> or <a href="docs/board.mp4">as an MP4</a> (no sound).<br>
Clip: Tears of Steel, (CC) Blender Foundation.</sub></p>

<p align="center"><img src="docs/quality.png" width="800" alt="Two film frames, source on the left and ELV1 on the right"><br>
<sub>Source on the left, ELV1 at 400 kbps on the right. 1.5x crops.</sub></p>

> **This is the `development` branch (v1.2, not released yet).** The release downloads are still v1.1 and play v1.1 files only.
> To try v1.2, clone with `-b development`, convert your film again and build the player from source.

## What it does

- **Real films.** 800x448 at 24 frames a second, from an SD card
- **One core does it all.** The other one runs the screen and sound, and should have room left for Wi-Fi or your own code
- **Small files.** About 195 MB for an hour of film with sound
- **A complete player.** Touch controls, seeking and live statistics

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

## How fast is it?

<p align="center"><img src="docs/speed.png" width="800" alt="Frames decoded in one second on one core at 800x448: v1.2 42.5, v1.1 28.7, v1.0 17.8"></p>

One core of v1.2 even beats two cores of v1.1 (35.4 fps).

<sub>Average over 1,000 frames of the same film clip at `-q 22`, decoding only.</sub>

## How small are the files?

<p align="center"><img src="docs/size.png" width="800" alt="File size at equal quality: H.265 76, ELV1 100, H.264 High 106, H.264 Baseline 152"></p>

H.265 is smaller still, but too heavy for this chip at this size.

<sub>Equal PSNR on three Tears of Steel clips, measured with v1.0 against x264 and x265 at `veryslow`. Reproduce it with [`tools/compare.py`](tools/compare.py).</sub>

## How it works

1. The **encoder** knows what each block costs to decode on this chip and keeps every scene within the time budget.
2. The **decoder** runs on one core from internal RAM. DMA brings reference pixels in and takes finished rows out.
3. The **player** converts each frame to RGB on the fly, so it needs no full-screen framebuffer.

Details, and what we tried and dropped, are in the [design notes](docs/DESIGN.md).

## Good to know

- Films must be converted first. Files made for v1.1 or older must be converted again.
- The board has no audio output. Sound is decoded in sync, but you need to add an I2S amplifier and fill in `write_audio()`.
- The player supports this one board. The decoder is portable C++ and also runs on a PC.
- No Wi-Fi streaming yet.

## Credits

[@ryzen3100](https://github.com/ryzen3100): about 5 times faster encoder, 7% faster decoder and 32x32 blocks.

Tried it on another board? [Open an issue](https://github.com/emresurucu/ELV1/issues) with your results.

## License

[MIT](LICENSE). The audio decoder is trimmed from libopus and keeps its [BSD license](esp32s3_bench/components/elv_audio/src/COPYING_OPUS). The demo clip and images are from *Tears of Steel*, (CC) Blender Foundation | [mango.blender.org](https://mango.blender.org), [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/), cropped to 16:9, scaled and re-encoded. Developed with the help of Claude Code.

The codec uses techniques that are common in modern video coding. No patent search was done; check this before commercial use.
