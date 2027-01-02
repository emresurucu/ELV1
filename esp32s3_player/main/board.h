// Waveshare ESP32-S3-Touch-LCD-7: I/O expander, SD card and touch controller.
#pragma once
#include <stdint.h>

// CH422G expander. Addresses double as registers: 0x24 = config, 0x38 = EXIO outputs.
enum { EXIO_TOUCH_RST = 1 << 1, EXIO_BACKLIGHT = 1 << 2, EXIO_LCD_RST = 1 << 3, EXIO_SD_CS = 1 << 4 };
void init_expander();
void set_outputs(uint8_t exio);

bool mount_sd();
// After a read error. ESP-IDF 5.5 leaves the card in the middle of a multi-block read, where it refuses other commands.
void stop_sd_read();

void init_touch();
// false if no new sample; else pressed and (if pressed) x, y are updated.
bool read_touch(bool& pressed, int& x, int& y);
