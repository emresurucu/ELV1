#include "ui.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "font.inc"

static const int GLYPHS = sizeof(FONT_CHARS) / sizeof(FONT_CHARS[0]);
static const int TOP_ROWS = 5, TOP_Y = 2, BOTTOM_Y = 378;
static const int SCREEN_W = UI_COLUMNS * UI_CELL_W;

struct Cell {
  uint8_t glyph, style;
};
static Cell cells[UI_ROWS][UI_COLUMNS];
static uint32_t pixel_pairs[UI_STYLES][16];  // two 2-bit pixels (2 + 2) -> two RGB565
static volatile int bar_fill = UI_BAR_LEFT, bar_marker = -1;

static uint16_t rgb(int r, int g, int b) { return r >> 3 << 11 | g >> 2 << 5 | b >> 3; }

void ui_init() {
  static const uint8_t COLORS[UI_STYLES][2][3] = {
    // text, background
    {{230, 230, 230}, {0, 0, 0}},    // NORMAL
    {{140, 145, 150}, {0, 0, 0}},    // DIM
    {{255, 190, 60}, {0, 0, 0}},     // TITLE
    {{90, 220, 110}, {0, 0, 0}},     // GOOD
    {{255, 100, 70}, {0, 0, 0}},     // WARN
    {{255, 255, 255}, {40, 50, 70}}, // BUTTON
  };
  for (int s = 0; s < UI_STYLES; s++) {
    uint16_t shade[4];
    for (int i = 0; i < 4; i++) {
      int c[3];
      for (int k = 0; k < 3; k++) c[k] = (COLORS[s][0][k] * i + COLORS[s][1][k] * (3 - i)) / 3;
      shade[i] = rgb(c[0], c[1], c[2]);
    }
    for (int i = 0; i < 16; i++) pixel_pairs[s][i] = shade[i & 3] | (uint32_t)shade[i >> 2] << 16;
  }
}

static int find_glyph(int code) {
  if (code >= 32 && code < 127) return code - 32;
  for (int i = 95; i < GLYPHS; i++)
    if (FONT_CHARS[i] == code) return i;
  return '?' - 32;
}

int ui_text(int row, int column, UiStyle style, const char* text, int width) {
  const int end = column + width;
  while (*text && column < UI_COLUMNS && (!width || column < end)) {
    int code = (uint8_t)*text++;
    if (code >= 0xC0) {  // UTF-8: 2 or 3 bytes
      code &= code >= 0xE0 ? 15 : 31;
      while ((*text & 0xC0) == 0x80) code = code << 6 | (*text++ & 63);
    }
    cells[row][column++] = {(uint8_t)find_glyph(code), style};
  }
  while (column < end && column < UI_COLUMNS) cells[row][column++] = {0, style};
  return column;
}

int ui_printf(int row, int column, UiStyle style, int width, const char* format, ...) {
  char text[200];
  va_list args;
  va_start(args, format);
  vsnprintf(text, sizeof text, format, args);
  va_end(args);
  return ui_text(row, column, style, text, width);
}

void ui_set_progress(int permille, int marker) {
  const int span = UI_BAR_RIGHT - UI_BAR_LEFT;
  bar_fill = UI_BAR_LEFT + span * permille / 1000;
  bar_marker = marker < 0 ? -1 : UI_BAR_LEFT + span * marker / 1000;
}

static void fill(uint16_t* out, int from, int to, uint16_t color) {
  for (int x = from; x < to; x++) out[x] = color;
}

static void draw_bar_line(int y, uint16_t* out) {
  const int position = bar_marker >= 0 ? bar_marker : bar_fill;
  if (y >= UI_BAR_TOP && y < UI_BAR_BOTTOM) {
    fill(out, UI_BAR_LEFT, UI_BAR_RIGHT, rgb(60, 65, 75));
    fill(out, UI_BAR_LEFT, bar_fill, rgb(255, 190, 60));
  }
  fill(out, position - 3, position + 3, rgb(255, 255, 255));  // the handle extends slightly past the bar
}

void ui_draw_line(int y, uint16_t* out) {
  const bool top = y < TOP_Y + TOP_ROWS * UI_CELL_H;
  const int line = y - (top ? TOP_Y : BOTTOM_Y);
  const int row = line / UI_CELL_H + (top ? 0 : TOP_ROWS);
  if (line < 0 || row >= UI_ROWS) {
    memset(out, 0, SCREEN_W * 2);
    return;
  }
  uint32_t* pixels = (uint32_t*)out;
  for (const Cell& cell : cells[row]) {
    uint32_t bits = FONT[cell.glyph][line % UI_CELL_H];
    const uint32_t* pairs = pixel_pairs[cell.style];
    for (int i = 0; i < UI_CELL_W / 2; i++, bits >>= 4) *pixels++ = pairs[bits & 15];
  }
  if (y >= UI_BAR_TOP - 3 && y < UI_BAR_BOTTOM + 3) draw_bar_line(y, out);
}
