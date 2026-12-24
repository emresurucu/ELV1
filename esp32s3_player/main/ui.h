// Text, buttons and a progress bar in the bands above and below the video.
//
// There is no framebuffer; the UI is an 80x10 character grid, and ui_draw_line() draws it line by
// line straight into the panel's bounce buffer.
#pragma once
#include <stdint.h>

enum { UI_COLUMNS = 80, UI_ROWS = 10, UI_CELL_W = 10, UI_CELL_H = 20 };  // rows 0-4 top, 5-9 bottom band
enum { UI_BAR_LEFT = 10, UI_BAR_RIGHT = 790, UI_BAR_TOP = 383, UI_BAR_BOTTOM = 393 };
enum UiStyle : uint8_t { UI_NORMAL, UI_DIM, UI_TITLE, UI_GOOD, UI_WARN, UI_BUTTON, UI_STYLES };

void ui_init();

// Put UTF-8 text into the grid; if width is given, pad with spaces. Returns the next column
int ui_text(int row, int column, UiStyle style, const char* text, int width = 0);
int ui_printf(int row, int column, UiStyle style, int width, const char* format, ...)
    __attribute__((format(printf, 5, 6)));

// Progress bar, in permille. marker: drag position (-1 = none)
void ui_set_progress(int permille, int marker);

// Is screen line y inside one of the UI bands
static inline bool ui_covers(int y) { return y < 104 || y >= 376; }

// Draw screen line y (800 pixels).
void ui_draw_line(int y, uint16_t* out);
