// ST7789 display on SPI. Set the pins with idf.py menuconfig.
#pragma once
#include "elv1.h"

void display_start(void);
void display_frame(elv_handle_t film);  // draw the current frame, centered
