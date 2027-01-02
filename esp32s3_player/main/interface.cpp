// Touch buttons, progress and statistics. Drawing primitives: ui.h
#include <stdio.h>

#include "driver/temperature_sensor.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"

#include "board.h"
#include "player.h"
#include "ui.h"

static int frames_to_ms(int frames) { return (int64_t)frames * 1000 * info.fps_den / info.fps_num; }

enum { BUTTON_ROW = 7, BUTTON_ROWS = 3, BUTTON_STEP = 13, BUTTON_WIDTH = 12, BUTTONS = 5 };

static void draw_buttons() {
  const char* labels[BUTTONS] = {"  « 1 min", "  « 10 sec", paused ? "    PLAY" : "   PAUSE", "  10 sec »", "  1 min »"};
  for (int i = 0; i < BUTTONS; i++) {
    const int column = 1 + i * BUTTON_STEP;
    ui_text(BUTTON_ROW, column, UI_BUTTON, "", BUTTON_WIDTH);
    ui_text(BUTTON_ROW + 1, column, UI_BUTTON, labels[i], BUTTON_WIDTH);
    ui_text(BUTTON_ROW + 2, column, UI_BUTTON, "", BUTTON_WIDTH);
  }
}

static void press_button(int button) {
  const int jumps_s[BUTTONS] = {-60, -10, 0, 10, 60};
  if (button == 2) {
    paused = !paused;
  } else {
    static int target;
    if (!elv_seeking(film)) target = elv_position(film);
    target += jumps_s[button] * info.fps_num / info.fps_den;
    elv_seek(film, target);
  }
  draw_buttons();
}

// Returns the drag position on the bar (permille), else -1
static int handle_touch() {
  static bool was_pressed;
  static int dragging = -1, x, y;
  static int64_t last_touch;
  const bool overlaps = ui_covers((LCD_H - info.height) / 2);  // does the UI overlap the video
  if (overlaps && !paused && dragging < 0 && esp_timer_get_time() - last_touch > 6000000) controls_visible = false;
  bool pressed;
  if (!read_touch(pressed, x, y)) return dragging;
  last_touch = esp_timer_get_time();
  if (pressed && !was_pressed) printf("tap: %d, %d\n", x, y);
  if (pressed && !controls_visible) {  // the first touch only shows the UI
    controls_visible = was_pressed = true;
    return dragging;
  }
  if (pressed && !was_pressed) {
    const int column = x / UI_CELL_W - 1;
    if (y >= UI_BAR_TOP - 20 && y < UI_BAR_BOTTOM + 20) {
      dragging = 0;
    } else if (y >= LCD_H - (int(BUTTON_ROWS) * int(UI_CELL_H) + 4)) {
      if (column >= 0 && column / BUTTON_STEP < BUTTONS) press_button(column / BUTTON_STEP);
    } else if (!ui_covers(y)) {
      press_button(2);
    }
  }
  if (dragging >= 0 && pressed) {
    const int permille = (x - UI_BAR_LEFT) * 1000 / (UI_BAR_RIGHT - UI_BAR_LEFT);
    dragging = permille < 0 ? 0 : permille > 1000 ? 1000 : permille;
  } else if (dragging >= 0) {
    elv_seek(film, (int64_t)info.frames * dragging / 1000);
    dragging = -1;
  }
  was_pressed = pressed;
  return dragging;
}

// ==== Statistics =================================================================================

static temperature_sensor_handle_t thermometer;

static void format_time(char* out, size_t size, int frames) {
  const int s = frames_to_ms(frames) / 1000;
  snprintf(out, size, "%02d:%02d:%02d", s / 3600, s / 60 % 60, s % 60);
}

static void draw_position(int marker) {
  const int position = elv_position(film);
  ui_set_progress((int64_t)position * 1000 / info.frames, marker);
  char now[16], total[16], rest[16];
  const int shown = marker >= 0 ? (int64_t)info.frames * marker / 1000 : position;
  format_time(now, sizeof now, shown);
  format_time(total, sizeof total, info.frames);
  format_time(rest, sizeof rest, info.frames - shown);
  ui_text(6, 1, marker >= 0 ? UI_TITLE : UI_NORMAL, now, 8);
  ui_printf(6, 10, UI_DIM, 13, "/ %s", total);
  ui_printf(6, 24, UI_NORMAL, 8, "%.1f%%", shown * 100. / info.frames);
  ui_printf(6, 34, UI_DIM, 16, "left %s", rest);
  const char* state = marker >= 0 ? "seek to" : elv_seeking(film) ? "seeking" : paused ? "paused" : "";
  ui_text(6, 66, UI_TITLE, state, 13);
}

static void draw_load(int column, const char* name, int percent) {
  const UiStyle style = percent > 90 ? UI_WARN : UI_GOOD;
  column = ui_printf(1, column, UI_NORMAL, 9, "%s %d%%", name, percent);
  for (int i = 0; i < 20; i++)
    ui_text(1, column + 1 + i, i * 5 < percent ? style : UI_DIM, i * 5 < percent ? "█" : "░");
}

// Called once a second.
static void draw_stats() {
  static elv_stats_t last;
  static ScreenStats last_screen;
  static int64_t last_time;
  static uint32_t last_idle[2], stall_history[10], second;
  static uint32_t decode_max;  // since the last log line
  const elv_stats_t now = elv_get_stats(film);
  const ScreenStats screen = screen_stats;
  if (now.max_cycles > decode_max) decode_max = now.max_cycles;
  const int64_t time = esp_timer_get_time();
  const double seconds = (time - last_time) / 1e6;
  const bool valid = last_time != 0;

  int load[2];
  for (int core = 0; core < 2; core++) {
    const uint32_t idle = ulTaskGetIdleRunTimeCounterForCore(core);
    load[core] = valid ? 100 - (int)((idle - last_idle[core]) / (seconds * 1e4)) : 0;
    load[core] = load[core] < 0 ? 0 : load[core] > 100 ? 100 : load[core];
    last_idle[core] = idle;
  }
  const uint32_t stalls = now.late - last.late;
  stall_history[second++ % 10] = stalls;
  uint32_t recent = 0;
  for (uint32_t n : stall_history) recent += n;

  const double fps = (screen.shown - last_screen.shown) / seconds;
  const double refresh = (screen.refreshes - last_screen.refreshes) / seconds;
  const uint32_t decoded = now.decoded - last.decoded;
  const double decode_ms = decoded ? (now.cycles - last.cycles) / 240e3 / decoded : 0;
  static double kbps;  // smoothed
  if (decoded) kbps += 0.2 * ((now.video_bytes - last.video_bytes) * 8e-3 * info.fps_num / info.fps_den / decoded - kbps);
  const uint64_t read_us = now.read_us - last.read_us;
  static double read_speed;
  if (read_us) read_speed = double(now.read_bytes - last.read_bytes) / read_us;
  float celsius = 0;
  if (thermometer) temperature_sensor_get_celsius(thermometer, &celsius);
  const int ram_kb = heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024;
  const int psram_kb = heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024;

  if (valid) {
    ui_printf(0, 1, UI_TITLE, 40, "ELV  %dx%d  %d fps", info.width, info.height, info.fps_num / info.fps_den);
    ui_printf(0, 42, UI_DIM, 37, "%s", from_sd ? "source: SD" : "source: flash");
    draw_load(1, "CPU0", load[0]);
    draw_load(41, "CPU1", load[1]);
    ui_printf(2, 1, UI_NORMAL, 18, "Speed %.1f fps", fps);
    ui_printf(2, 20, recent ? UI_WARN : UI_GOOD, 38, "Late frames %lu  (last 10 s: %lu)", (unsigned long)now.late,
              (unsigned long)recent);
    ui_printf(2, 60, now.corrupt ? UI_WARN : UI_DIM, 19, "Corrupt %lu", (unsigned long)now.corrupt);
    ui_printf(3, 1, UI_NORMAL, 36, "Decode %.1f ms, max %.0f (limit %d)", decode_ms, decode_max / 240e3,
              frames_to_ms(1));
    ui_printf(3, 40, UI_NORMAL, 18, "Ready %d/11 frames", now.ready);
    ui_printf(3, 60, UI_DIM, 19, "Screen %.1f Hz", refresh);
    ui_printf(4, 1, UI_DIM, 17, "Bitrate %.0f kb/s", kbps);
    ui_printf(4, 20, UI_DIM, 30, "SD %.1f MB/s, buffered %.1f s", read_speed, now.buffered * (double)info.fps_den / info.fps_num);
    ui_printf(4, 51, UI_DIM, 28, "RAM %d kB  PSRAM %.1f MB", ram_kb, psram_kb / 1024.);
    ui_printf(0, 72, celsius > 80 ? UI_WARN : UI_DIM, 7, "%.0f °C", celsius);
  }
  if (valid && second % 10 == 0) {
    printf("%.1f s | %.1f fps | late %lu (10 s: %lu) | decode %.1f ms max %.1f | CPU %d%% %d%% | screen %.2f Hz, "
           "draw %.0f%%, buffer max %.0f us (line %lu: start %.0f), late %lu | "
           "audio %.1f%% | ready %d, buffered %d | SD %.2f MB/s | RAM %d kB (largest %d), PSRAM %d kB | %.0f C\n",
           frames_to_ms(elv_position(film)) / 1000., fps, (unsigned long)now.late, (unsigned long)recent, decode_ms,
           decode_max / 240e3, load[0], load[1], refresh, (screen.fill_cycles - last_screen.fill_cycles) / 2.4e6 / seconds,
           screen.fill_delay_max / 240., (unsigned long)screen.slowest_line, screen.slowest_start / 240.,
           (unsigned long)screen.late_fills,
           (now.sound_cycles - last.sound_cycles) / 2.4e6 / seconds, now.ready, now.buffered, read_speed,
           ram_kb, (int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024, psram_kb, celsius);
    decode_max = 0;
    screen_stats.fill_delay_max = 0;
  }
  last = now;
  last_screen = screen;
  last_time = time;
}

void run_interface() {
  temperature_sensor_config_t config = TEMPERATURE_SENSOR_CONFIG_DEFAULT(20, 100);
  if (temperature_sensor_install(&config, &thermometer) == ESP_OK) temperature_sensor_enable(thermometer);
  draw_buttons();
  for (int tick = 0;; tick++) {
    const int marker = handle_touch();
    if (tick % 5 == 0) draw_position(marker);
    if (tick % 50 == 0) draw_stats();
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}
