// Waveshare ESP32-S3-Touch-LCD-7: I/O expander, SD card and touch controller.
#pragma once
#include <stdint.h>

#include "sd_protocol_types.h"

// CH422G expander. Addresses double as registers: 0x24 = config, 0x38 = EXIO outputs.
enum { EXIO_TOUCH_RST = 1 << 1, EXIO_BACKLIGHT = 1 << 2, EXIO_LCD_RST = 1 << 3, EXIO_SD_CS = 1 << 4 };
void init_expander();
void set_outputs(uint8_t exio);

const sdmmc_card_t* mount_sd();  // nullptr if there is no card

void init_touch();
// false if no new sample; else pressed and (if pressed) x, y are updated.
bool read_touch(bool& pressed, int& x, int& y);
