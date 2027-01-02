# Examples

Small programs that use the [`elv1` component](../components/elv1). The first three flash a one-minute 320x176 film together with the
program, so no SD card is needed.

| Example | Board | Sound | Tested |
|---|---|---|---|
| [`film_m5stack_core_s3`](film_m5stack_core_s3) | M5Stack CoreS3 and CoreS3 SE | yes | compiles, not run on the board yet |
| [`film_esp_box_3`](film_esp_box_3) | Espressif ESP32-S3-BOX-3 | yes | compiles, not run on the board yet |
| [`film_spi_display`](film_spi_display) | any ESP32-S3 with PSRAM and an ST7789 display | no | runs at 24 fps; tested without a display connected |
| [`film_over_wifi`](film_over_wifi) | the same, film from a web server | no | with a web server on the chip itself, not over the air yet |

Did you run one on your board? [Tell us](https://github.com/emresurucu/ELV1/issues) how it went.

```sh
cd examples/film_m5stack_core_s3
idf.py flash monitor
```

For the SPI display, set your pins first with `idf.py menuconfig`, *Display (ST7789 on SPI)*. The defaults are for octal PSRAM; with quad
PSRAM replace `CONFIG_SPIRAM_MODE_OCT` by `CONFIG_SPIRAM_MODE_QUAD` in `sdkconfig.defaults`.

## Your own film

```sh
tools/encode.sh movie.mp4 FILM.ELV 22 quad 320x240
cd examples/film_m5stack_core_s3
idf.py -D FILM=$PWD/../../FILM.ELV flash
```

The film partition holds 14 MB on the CoreS3 and BOX-3, about 9 minutes, and 6 MB in the SPI example.

## Film over Wi-Fi

1. Serve the folder with your films: `tools/serve.py films`
2. In `idf.py menuconfig`, *Film from the network*, set the Wi-Fi name, the password and the address, for example
   `http://192.168.1.10:8000/FILM.ELV`. They end up in `sdkconfig`, which git ignores.
3. `idf.py flash monitor`

Internal RAM is the limit: with Wi-Fi running, about 60 KB stay free with a 320x176 film and 17 KB at 640x352. 800x448 does not fit.
