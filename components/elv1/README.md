# ELV1 video for the ESP32-S3

Plays [ELV1](https://github.com/emresurucu/ELV1) films: reads the file, decodes picture and sound in the background and hands
out RGB565 rows for your display. Needs an ESP32-S3 with PSRAM and ESP-IDF 5.5.

## Add it to your project

`main/idf_component.yml`:

```yaml
dependencies:
  elv1:
    git: https://github.com/emresurucu/ELV1.git
    path: components/elv1
    version: development
```

Settings in `sdkconfig.defaults`:

```
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y
CONFIG_SPIRAM=y
CONFIG_SPIRAM_MODE_OCT=y                # boards with quad PSRAM: CONFIG_SPIRAM_MODE_QUAD=y
CONFIG_SPIRAM_SPEED_80M=y
CONFIG_ESP32S3_DATA_CACHE_LINE_64B=y
CONFIG_FREERTOS_HZ=1000
CONFIG_ELV1_MAX_WIDTH=320               # your widest film; smaller saves internal RAM
```

## Play a film

```c
#include "elv1.h"

elv_config_t config = ELV_CONFIG_DEFAULT();
config.path = "/sd/FILM.ELV";
elv_handle_t film;
ESP_ERROR_CHECK(elv_open(&config, &film));
elv_info_t info = elv_get_info(film);

while (elv_wait_frame(film)) {
    for (int y = 0; y < info.height; y += 8) {
        elv_rgb565(film, y, 8, pixels, info.width, true);
        // send 8 rows to the display
    }
}
elv_close(film);
```

- **Source:** a file (`path`), a flash partition (`partition`) or your own function (`read`), for example the network
- **Sound:** set `sound` to a function that takes 48 kHz mono samples
- **Seeking:** `elv_seek()`, `elv_position()`. To pause, stop calling `elv_wait_frame()`

All functions are described in [`elv1.h`](include/elv1.h). Complete programs are in [`examples`](../../examples).

## What it needs

| Widest film | One block of internal RAM | Internal RAM in all, with sound | PSRAM |
|---|---|---|---|
| 320 | 91 KB | about 135 KB | 1.9 MB at 320x176 |
| 800 | 126 KB | about 180 KB | 7.8 MB at 800x448 |

About 50 KB more internal RAM holds the decoder's code. The decoder takes one core (`decoder_core`), two DMA channel pairs, and
one more pair for `elv_rgb565()`. Start the display, the SD card and I2S before `elv_open()`.

If `elv_open()` reports `ESP_ERR_NO_MEM` although enough is free, memory is fragmented: turn on `CONFIG_ELV1_RESERVE_MEMORY`.
