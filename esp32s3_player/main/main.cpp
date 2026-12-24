// ELV film player: Waveshare ESP32-S3-Touch-LCD-7 (800x480 RGB, 8 MB PSRAM).
//
// Plays FILM.ELV from the SD card (FAT32) with its audio and loops at the end. Without a card
// it plays the "video" partition in flash.
//
// Tasks:
//   reader   (core 0)      file -> ring buffers in PSRAM; seeking
//   decoder  (core 1)      video -> MB rows
//   row      (core 0)      MB row -> deblocking filter -> frame slot
//   audio    (core 0)      packets -> PCM -> write_audio()
//   screen   (core 0, highest priority)       frame slot + UI -> RGB565 -> panel
//   UI       (app_main)    touch, statistics
//
// There is no full framebuffer: on every refresh the YUV slot is converted straight into the panel's
// bounce buffer in internal RAM. Only the video itself is read from PSRAM. The refresh rate is an exact
// multiple of the film frame rate, so every frame stays on screen equally long.
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include <initializer_list>

#include "driver/i2c_master.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "driver/temperature_sensor.h"
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_partition.h"
#include "esp_private/gdma.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "hal/dma_types.h"
#include "rom/cache.h"
#include "sdmmc_cmd.h"

#include "elv_audio.h"
#include "elv_dec.h"
#include "ui.h"

static const int LCD_W = 800, LCD_H = 480;
static const int LCD_TOTAL_W = LCD_W + 20, LCD_TOTAL_H = LCD_H + 20;  // including blanking
static const int BOUNCE_LINES = 10;       // must be even and divide LCD_H
static const int PREROLL_FRAMES = 6;

// ==== Shared state ==============================================================================
// Frames are identified by a number that increases in display order. It restarts at 0 on every seek and
// keeps increasing when the film loops: position in film = (start_frame + number) % film_frames.

static int video_w, video_h, fps_num, fps_den;
static int audio_packet_ms, audio_skip;  // elv::FileHeader
static uint8_t* slots[elv::NREF];

// Frames ready for display, [number % READY_COUNT]
enum { READY_COUNT = 64 };
struct ReadyFrame {
  volatile int number;  // -1 = empty
  const uint8_t* volatile pixels;
};
static ReadyFrame ready[READY_COUNT];
static volatile int decoded_frames;
static volatile int shown_frame = -1;  // number of the frame on screen

static int film_frames;
static volatile int start_frame;        // film position of frame number 0
static volatile int seek_request = -1;  // requested film frame, -1 = none
static volatile bool flushing;          // seeking: discard everything pending
static volatile bool paused;
static volatile int refresh_hz;
static volatile bool controls_visible = true;  // if the UI overlaps the video, a touch shows it

static int film_position() {
  const int shown = shown_frame;
  return film_frames ? (start_frame + (shown < 0 ? 0 : shown)) % film_frames : 0;
}
static int frames_to_ms(int frames) { return (int64_t)frames * 1000 * fps_den / fps_num; }

static struct {
  volatile uint32_t stalls;          // frames not ready on time
  volatile uint32_t refreshes;
  volatile uint32_t fill_delay_max;   // from request until the bounce buffer is filled
  volatile uint32_t late_fills;       // buffers that missed the panel
  volatile uint64_t fill_cycles;
  uint64_t decode_cycles, audio_cycles;
  uint32_t decode_max, decode_count, audio_count, audio_errors, bad_frames;
  uint64_t video_bytes, sd_bytes, sd_micros;
} stats;

// ==== PSRAM <-> internal RAM copy ==============================================================
//
// Frames are written to PSRAM only by DMA and read for the screen only by DMA. The CPUs never wait
// for PSRAM, and the cache is left to the decoder's reference frames.

class MemoryDma {
 public:
  // No priority is set: the panel's own DMA channel is at priority 0; outranking it starves the screen.
  void init() {
    gdma_channel_alloc_config_t tx_config = {}, rx_config = {};
    tx_config.direction = GDMA_CHANNEL_DIRECTION_TX;
    ESP_ERROR_CHECK(gdma_new_ahb_channel(&tx_config, &tx_));
    rx_config.direction = GDMA_CHANNEL_DIRECTION_RX;
    rx_config.sibling_chan = tx_;
    ESP_ERROR_CHECK(gdma_new_ahb_channel(&rx_config, &rx_));
    gdma_transfer_config_t transfer = {};
    transfer.max_data_burst_size = 64;
    transfer.access_ext_mem = true;
    gdma_strategy_config_t strategy = {};
    strategy.auto_update_desc = true;
    // Memory-to-memory copy also needs a peripheral ID: take one of the free ones
    uint32_t free_ids = 0;
    ESP_ERROR_CHECK(gdma_get_free_m2m_trig_id_mask(tx_, &free_ids));
    gdma_trigger_t trigger = GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_M2M, 0);
    trigger.instance_id = __builtin_ctz(free_ids);
    for (auto channel : {rx_, tx_}) {
      ESP_ERROR_CHECK(gdma_connect(channel, trigger));
      ESP_ERROR_CHECK(gdma_config_transfer(channel, &transfer));
      ESP_ERROR_CHECK(gdma_apply_strategy(channel, &strategy));
    }
  }
  // Queue copies, then start them together. When writing to PSRAM, dst and n are multiples of 64.
  void IRAM_ATTR add(void* dst, const void* src, uint32_t n) {
    for (uint32_t offset = 0; offset < n; count_++) {
      const uint32_t part = n - offset < MAX_PART ? n - offset : MAX_PART;
      if (count_ == MAX_DESCRIPTORS) abort();
      set(in_[count_], (uint8_t*)src + offset, part);
      set(out_[count_], (uint8_t*)dst + offset, part);
      if (count_) {
        in_[count_ - 1].next = &in_[count_];
        out_[count_ - 1].next = &out_[count_];
      }
      offset += part;
    }
  }
  void IRAM_ATTR start() {
    in_[count_ - 1].dw0.suc_eof = 1;
    last_ = &out_[count_ - 1];
    count_ = 0;
    __sync_synchronize();
    gdma_start(rx_, (intptr_t)out_);
    gdma_start(tx_, (intptr_t)in_);
  }
  void IRAM_ATTR wait() const {
    while (last_ && last_->dw0.owner == DMA_DESCRIPTOR_BUFFER_OWNER_DMA) {}
  }

 private:
  enum { MAX_DESCRIPTORS = 12, MAX_PART = 4032 };
  static void IRAM_ATTR set(dma_descriptor_t& descriptor, uint8_t* buffer, uint32_t bytes) {
    descriptor.dw0.size = descriptor.dw0.length = bytes;
    descriptor.dw0.suc_eof = descriptor.dw0.err_eof = 0;
    descriptor.dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
    descriptor.buffer = buffer;
    descriptor.next = nullptr;
  }
  gdma_channel_handle_t tx_ = nullptr, rx_ = nullptr;
  dma_descriptor_t in_[MAX_DESCRIPTORS], out_[MAX_DESCRIPTORS];
  volatile dma_descriptor_t* volatile last_ = nullptr;
  int count_ = 0;
};
static DRAM_ATTR MemoryDma screen_dma, row_dma;

// ==== Screen =====================================================================================

// yuv_rgb565.S: BT.601, 16-235 range
extern "C" void yuv_chroma_line(int8_t* out, const uint8_t* u, const uint8_t* v, int n, const void* k);
extern "C" void yuv_rgb_line(uint16_t* out, const uint8_t* y, const int8_t* chroma, int n, const void* k);

#define REPEAT4(v) (int8_t)(v), (int8_t)(v), (int8_t)(v), (int8_t)(v)
#define REPEAT16(v) {REPEAT4(v), REPEAT4(v), REPEAT4(v), REPEAT4(v)}
static DRAM_ATTR const int8_t YUV_CONST[11][16] ELV_ALIGN16 = {
  REPEAT16(102), REPEAT16(-25), REPEAT16(-52), REPEAT16(1), REPEAT16(128), REPEAT16(21),
  REPEAT16(2), REPEAT16(0xF8), REPEAT16(4), REPEAT16(16), REPEAT16(0xE0),
};

// Video lines within BOUNCE_LINES panel lines. While one is converted, DMA fetches the next.
struct Strip {
  uint8_t* data;  // Y, U, V
  const uint8_t* pixels;
  int first, rows;  // first video line (even) and count
};
static Strip strips[2];
static int next_strip;  // strip next in turn, fetched or being fetched

static void IRAM_ATTR fetch_strip(const uint8_t* pixels, int first, int rows) {
  const int W = video_w, H = video_h;
  Strip& strip = strips[next_strip];
  strip.pixels = pixels;
  strip.first = first;
  strip.rows = rows;
  if (!pixels || rows <= 0) return;
  const uint8_t* chroma = pixels + W * H + first / 2 * (W / 2);
  screen_dma.add(strip.data, pixels + first * W, rows * W);
  screen_dma.add(strip.data + rows * W, chroma, rows / 2 * (W / 2));
  screen_dma.add(strip.data + rows * W * 5 / 4, chroma + W * H / 4, rows / 2 * (W / 2));
  screen_dma.start();
}

// Convert lines y and y+1 of a fetched strip (y even). out: first video pixel in the panel line
static void IRAM_ATTR convert_two_lines(const Strip& strip, int y, uint16_t* out) {
  static int8_t chroma[elv::MAXW * 3 + 96] ELV_ALIGN16;
  // SIMD writes only to 16-byte aligned addresses (low bits are ignored). The panel driver's buffers
  // are 4-byte aligned; writing straight into them would shift the strips sideways.
  static uint16_t line[elv::MAXW] ELV_ALIGN16;
  const int W = video_w;
  const uint8_t* u = strip.data + strip.rows * W + y / 2 * (W / 2);
  const uint8_t* v = u + strip.rows * W / 4;
  yuv_chroma_line(chroma, u, v, (W + 16) / 32, YUV_CONST);
  for (int k = 0; k < 2; k++) {
    yuv_rgb_line(line, strip.data + (y + k) * W, chroma, W / 16, YUV_CONST);
    memcpy(out + k * LCD_W, line, W * 2);
  }
}

static const uint8_t* shown_pixels;
static int64_t next_due;  // display time of the next frame, µs

// At the start of a refresh, advance to the next frame if due. If it is not ready, the old one stays
// on screen and the whole schedule (audio included) slips by that much.
static void advance_frame() {
  stats.refreshes = stats.refreshes + 1;
  if (flushing) return;
  const int64_t now = esp_timer_get_time();
  const int next = shown_frame + 1;
  static bool was_paused;
  if (paused && next > 0) {
    was_paused = true;
    return;
  }
  if (was_paused) next_due = now;
  was_paused = false;
  if (next == 0 && decoded_frames < PREROLL_FRAMES) return;
  const int64_t period = 1000000LL * fps_den / fps_num;
  if (next == 0) next_due = now;
  if (now + 500000 / refresh_hz < next_due) return;  // half a refresh of slack

  static int stalled_frame = -1;
  const ReadyFrame& frame = ready[next % READY_COUNT];
  if (frame.number != next) {
    if (stalled_frame != next) {
      stalled_frame = next;
      stats.stalls = stats.stalls + 1;
    }
    return;
  }
  shown_pixels = frame.pixels;
  shown_frame = next;
  next_due = (stalled_frame == next ? now : next_due) + period;
}

// Start fetching the video lines within the BOUNCE_LINES panel lines starting at first_line.
static void IRAM_ATTR fetch_lines(int first_line) {
  const int top = (LCD_H - video_h) / 2 & ~1;
  const int first = first_line > top ? first_line - top : 0;
  const int end = first_line + BOUNCE_LINES - top < video_h ? first_line + BOUNCE_LINES - top : video_h;
  fetch_strip(shown_pixels, first, end - first);
}

// Fill the bounce buffer with the panel lines starting at first_pixel.
static void IRAM_ATTR fill_bounce(uint16_t* out, int first_pixel) {
  const int first_line = first_pixel / LCD_W;
  const int top = (LCD_H - video_h) / 2 & ~1, left = (LCD_W - video_w) / 2;
  const int right = LCD_W - left - video_w;
  if (first_pixel == 0) {
    advance_frame();
    fetch_lines(0);
  }
  screen_dma.wait();
  const Strip& strip = strips[next_strip];
  next_strip ^= 1;
  if (first_line + BOUNCE_LINES < LCD_H) fetch_lines(first_line + BOUNCE_LINES);
  for (int i = 0; i < BOUNCE_LINES; i += 2, out += 2 * LCD_W) {
    const int y = first_line + i - top;
    if (controls_visible && ui_covers(first_line + i)) {
      ui_draw_line(first_line + i, out);
      ui_draw_line(first_line + i + 1, out + LCD_W);
      continue;
    }
    if (!strip.pixels || y < strip.first || y >= strip.first + strip.rows) {
      memset(out, 0, 2 * LCD_W * 2);
      continue;
    }
    for (int k = 0; k < 2; k++) {
      memset(out + k * LCD_W, 0, left * 2);
      memset(out + k * LCD_W + left + video_w, 0, right * 2);
    }
    convert_two_lines(strip, y - strip.first, out + left);
  }
}

// The ISR only reports the emptied buffer; SIMD cannot be used in an ISR, so a task does the work.
struct BounceRequest {
  uint16_t* buffer;
  int first_pixel;
  uint32_t requested_at;  // cycles
};
static QueueHandle_t bounce_requests;

static bool IRAM_ATTR on_bounce_empty(esp_lcd_panel_handle_t, void* buffer, int first_pixel, int, void*) {
  const BounceRequest request = {(uint16_t*)buffer, first_pixel, esp_cpu_get_cycle_count()};
  if (xPortInIsrContext()) {
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(bounce_requests, &request, &woken);
    return woken == pdTRUE;
  }
  xQueueSend(bounce_requests, &request, 0);  // first two buffers during panel startup
  return false;
}

static void screen_task(void*) {
  for (;;) {
    BounceRequest request;
    xQueueReceive(bounce_requests, &request, portMAX_DELAY);
    const uint32_t start = esp_cpu_get_cycle_count();
    fill_bounce(request.buffer, request.first_pixel);
    const uint32_t end = esp_cpu_get_cycle_count();
    stats.fill_cycles = stats.fill_cycles + (end - start);
    // Must be ready before the panel finishes the other buffer (about BOUNCE_LINES line times)
    const uint32_t delay = end - request.requested_at;
    if (delay > stats.fill_delay_max) stats.fill_delay_max = delay;
    if (delay > 240000000u / refresh_hz * BOUNCE_LINES / LCD_TOTAL_H) stats.late_fills = stats.late_fills + 1;
  }
}

// CH422G expander. Addresses double as registers: 0x24 = config, 0x38 = EXIO outputs.
enum { EXIO_TOUCH_RST = 1 << 1, EXIO_BACKLIGHT = 1 << 2, EXIO_LCD_RST = 1 << 3, EXIO_SD_CS = 1 << 4 };
static const gpio_num_t TOUCH_INT = GPIO_NUM_4;
static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t expander_config, expander_output;

static void expander_write(i2c_master_dev_handle_t device, uint8_t value) {
  ESP_ERROR_CHECK(i2c_master_transmit(device, &value, 1, 100));
}

static void init_expander() {
  i2c_master_bus_config_t bus_config = {};
  bus_config.i2c_port = I2C_NUM_0;
  bus_config.sda_io_num = GPIO_NUM_8;
  bus_config.scl_io_num = GPIO_NUM_9;
  bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
  bus_config.glitch_ignore_cnt = 7;
  bus_config.flags.enable_internal_pullup = true;
  ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &i2c_bus));
  i2c_device_config_t device = {};
  device.scl_speed_hz = 400000;
  device.device_address = 0x24;
  ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &device, &expander_config));
  device.device_address = 0x38;
  ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &device, &expander_output));

  expander_write(expander_config, 0x01);  // EXIOs as outputs
  // If INT is low as the touch controller (GT911) leaves reset, its address is 0x5D.
  gpio_set_direction(TOUCH_INT, GPIO_MODE_OUTPUT);
  gpio_set_level(TOUCH_INT, 0);
  expander_write(expander_output, EXIO_SD_CS);
  vTaskDelay(pdMS_TO_TICKS(20));
  expander_write(expander_output, EXIO_TOUCH_RST | EXIO_SD_CS);
  vTaskDelay(pdMS_TO_TICKS(20));
  gpio_set_direction(TOUCH_INT, GPIO_MODE_INPUT);
  expander_write(expander_output, EXIO_TOUCH_RST | EXIO_SD_CS | EXIO_LCD_RST);
  vTaskDelay(pdMS_TO_TICKS(100));
}

static esp_lcd_panel_handle_t panel;

static void init_screen() {
  ui_init();
  // Refresh: smallest multiple of the film frame rate reaching 45 Hz. The panel does not accept 25 Hz
  // reliably and may drop into its own color test.
  const int multiple = (45 * fps_den + fps_num - 1) / fps_num;
  refresh_hz = fps_num * multiple / fps_den;
  bounce_requests = xQueueCreate(8, sizeof(BounceRequest));
  xTaskCreatePinnedToCore(screen_task, "screen", 4096, nullptr, configMAX_PRIORITIES - 2, nullptr, 0);
  esp_lcd_rgb_panel_config_t config = {};
  config.clk_src = LCD_CLK_SRC_DEFAULT;
  config.timings.pclk_hz = (int64_t)LCD_TOTAL_W * LCD_TOTAL_H * fps_num * multiple / fps_den;
  config.timings.h_res = LCD_W;
  config.timings.v_res = LCD_H;
  config.timings.hsync_pulse_width = config.timings.vsync_pulse_width = 4;
  config.timings.hsync_back_porch = config.timings.vsync_back_porch = 8;
  config.timings.hsync_front_porch = config.timings.vsync_front_porch = 8;
  config.timings.flags.pclk_active_neg = true;
  config.data_width = 16;
  config.bits_per_pixel = 16;
  config.bounce_buffer_size_px = LCD_W * BOUNCE_LINES;
  config.flags.no_fb = true;
  config.hsync_gpio_num = 46;
  config.vsync_gpio_num = 3;
  config.de_gpio_num = 5;
  config.pclk_gpio_num = 7;
  config.disp_gpio_num = -1;
  static const int data_pins[16] = {14, 38, 18, 17, 10, 39, 0, 45, 48, 47, 21, 1, 2, 42, 41, 40};
  for (int i = 0; i < 16; i++) config.data_gpio_nums[i] = data_pins[i];
  ESP_ERROR_CHECK(esp_lcd_new_rgb_panel(&config, &panel));
  esp_lcd_rgb_panel_event_callbacks_t callbacks = {};
  callbacks.on_bounce_empty = on_bounce_empty;
  ESP_ERROR_CHECK(esp_lcd_rgb_panel_register_event_callbacks(panel, &callbacks, nullptr));
  ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
  ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
}

// ==== File source ================================================================================

// Sequentially reads a file on SD or a partition in flash.
class Source {
 public:
  explicit Source(size_t buffer_bytes) : capacity_(buffer_bytes) {}
  bool open_file(const char* path) {
    close();
    fd_ = ::open(path, O_RDONLY);
    return fd_ >= 0;
  }
  bool open_partition(const char* name) {
    close();
    const esp_partition_t* partition =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, name);
    if (!partition) return false;
    if (!mapped_) {
      esp_partition_mmap_handle_t handle;
      const void* data;
      if (esp_partition_mmap(partition, 0, partition->size, ESP_PARTITION_MMAP_DATA, &data, &handle) != ESP_OK)
        return false;
      mapped_ = (const uint8_t*)data;
    }
    flash_ = mapped_;
    flash_end_ = mapped_ + partition->size;
    return true;
  }
  void close() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
    flash_ = nullptr;
    pos_ = filled_ = 0;
  }
  bool seek(uint32_t offset) {
    if (flash_) {
      flash_ = mapped_ + offset;
      return flash_ < flash_end_;
    }
    pos_ = filled_ = 0;
    return lseek(fd_, offset, SEEK_SET) >= 0;
  }
  bool skip(size_t n) {
    uint8_t scratch[64];
    for (; n > sizeof scratch; n -= sizeof scratch)
      if (!read(scratch, sizeof scratch)) return false;
    return read(scratch, n);
  }
  void free_buffer() {
    close();
    heap_caps_free(buffer_);
    buffer_ = nullptr;
  }
  // false unless all n bytes can be read
  bool read(uint8_t* out, size_t n) {
    if (flash_) {
      if (n > (size_t)(flash_end_ - flash_)) return false;
      memcpy(out, flash_, n);
      flash_ += n;
      return true;
    }
    while (n) {
      if (pos_ == filled_) {
        // The SD driver needs DMA-capable internal RAM; reading directly into PSRAM is very slow.
        if (!buffer_)
          buffer_ = (uint8_t*)heap_caps_malloc(capacity_, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        const int64_t start = esp_timer_get_time();
        const int got = buffer_ && fd_ >= 0 ? ::read(fd_, buffer_, capacity_) : -1;
        if (got <= 0) return false;
        stats.sd_micros += esp_timer_get_time() - start;
        stats.sd_bytes += got;
        filled_ = got;
        pos_ = 0;
      }
      size_t part = filled_ - pos_ < n ? filled_ - pos_ : n;
      memcpy(out, buffer_ + pos_, part);
      pos_ += part;
      out += part;
      n -= part;
    }
    return true;
  }

 private:
  const size_t capacity_;
  int fd_ = -1;
  const uint8_t *mapped_ = nullptr, *flash_ = nullptr, *flash_end_ = nullptr;
  uint8_t* buffer_ = nullptr;
  size_t pos_ = 0, filled_ = 0;
};

static bool use_sd;
static Source source(8192);

static bool mount_sd() {
  spi_bus_config_t bus = {};
  bus.mosi_io_num = 11;
  bus.sclk_io_num = 12;
  bus.miso_io_num = 13;
  bus.quadwp_io_num = bus.quadhd_io_num = -1;
  bus.max_transfer_sz = 16384;
  if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) return false;

  // The CS pin is on the expander. It is the only device on the bus, so it can stay selected.
  expander_write(expander_output, EXIO_TOUCH_RST | EXIO_LCD_RST);
  sdmmc_host_t host = SDSPI_HOST_DEFAULT();
  host.slot = SPI2_HOST;
  sdspi_device_config_t device = SDSPI_DEVICE_CONFIG_DEFAULT();
  device.host_id = SPI2_HOST;
  device.gpio_cs = SDSPI_SLOT_NO_CS;
  esp_vfs_fat_mount_config_t mount = {};
  mount.format_if_mount_failed = false;  // never touch the data on the card
  mount.max_files = 4;
  mount.allocation_unit_size = 0;
  sdmmc_card_t* card;
  const esp_err_t error = esp_vfs_fat_sdspi_mount("/sd", &host, &device, &mount, &card);
  if (error != ESP_OK) {
    printf("SD card mount failed: %s\n", esp_err_to_name(error));
    return false;
  }
  printf("SD: %s, %llu MB, %d kHz\n", card->cid.name,
         (unsigned long long)card->csd.capacity * card->csd.sector_size >> 20, card->real_freq_khz);
  return true;
}

static bool open_video(elv::FileHeader& header) {
  uint8_t b[elv::FILE_HDR];
  return (use_sd ? (source.open_file("/sd/FILM.ELV") || source.open_file("/sd/FILM/FILM.ELV")) : source.open_partition("video")) &&
         source.read(b, elv::FILE_HDR) && elv::read_file_header(b, header) && header.H <= LCD_H;
}

// ==== Seek index ==================================================================================
//
// Decoding can start only at group starts (I frames, at most ~10 seconds apart). Their offsets are in
// the file index; a group carries its own audio, so audio and video resume together after a seek.

struct KeyFrame {
  uint32_t frame, offset;  // same layout as the index in the file
};
static KeyFrame* keys;
static int key_count;

static bool load_key_frames(const elv::FileHeader& header) {
  const size_t bytes = header.key_count * sizeof(KeyFrame);
  keys = (KeyFrame*)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
  key_count = header.key_count;
  return keys && key_count > 0 && source.seek(header.index_offset) && source.read((uint8_t*)keys, bytes);
}

// Nearest I frame before target. When seeking forward, the next one if that is not past `from`.
static KeyFrame find_start(int target, int from) {
  int low = 0, high = key_count;  // keys[low - 1].frame <= target < keys[low].frame
  while (low < high) {
    const int middle = (low + high) / 2;
    if ((int)keys[middle].frame <= target) low = middle + 1; else high = middle;
  }
  const int before = low > 0 ? low - 1 : 0;
  const bool too_early = target > from && (int)keys[before].frame <= from && low < key_count;
  return keys[too_early ? low : before];
}

// ==== Packet queues ==============================================================================

struct Packet {
  uint8_t* data;
  uint32_t size;
  uint32_t end;     // position freed once consumed (PacketQueue::head_)
  int32_t number;   // video: number of film frame 0 (may be negative after seek); audio: first packet time, ms
  bool first;       // video: the film looped
  bool restart;     // first packet after a seek
};

// Single producer, single consumer. Packets are always contiguous in the ring buffer.
class PacketQueue {
 public:
  bool init(uint32_t capacity, int max_packets) {
    capacity_ = capacity;
    memory_ = (uint8_t*)heap_caps_malloc(capacity, MALLOC_CAP_SPIRAM);
    queue_ = xQueueCreate(max_packets, sizeof(Packet));
    return memory_ && queue_;
  }
  // nullptr if no space. The returned space is queued by commit().
  uint8_t* reserve(uint32_t size) {
    if (size > capacity_ || !uxQueueSpacesAvailable(queue_)) return nullptr;
    uint32_t start = head_;
    const uint32_t offset = start % capacity_;
    if (offset + size > capacity_) start += capacity_ - offset;
    if (start + size - tail_ > capacity_) return nullptr;
    reserved_ = start;
    return memory_ + start % capacity_;
  }
  void commit(uint32_t size, int number, bool first, bool restart) {
    head_ = reserved_ + size;
    Packet packet = {memory_ + reserved_ % capacity_, size, head_, number, first, restart};
    xQueueSend(queue_, &packet, portMAX_DELAY);
  }
  void pop(Packet& packet) { xQueueReceive(queue_, &packet, portMAX_DELAY); }
  void release(const Packet& packet) { tail_ = packet.end; }
  bool drained() const { return head_ == tail_; }
  int count() const { return uxQueueMessagesWaiting(queue_); }

 private:
  uint8_t* memory_ = nullptr;
  // Increasing counters. Capacity is a power of 2, so 32-bit overflow is harmless.
  uint32_t capacity_ = 0, head_ = 0, reserved_ = 0;
  volatile uint32_t tail_ = 0;
  QueueHandle_t queue_ = nullptr;
};
static PacketQueue video_packets, audio_packets;

// ==== Reader task ================================================================================

static volatile int queued_frames;  // number of the last queued frame

// Wait for space; nullptr if a seek is requested meanwhile
static uint8_t* wait_reserve(PacketQueue& queue, uint32_t size) {
  uint8_t* place;
  while (!(place = queue.reserve(size))) {
    if (seek_request >= 0) return nullptr;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return place;
}

// Queue the group's audio (packets back to back) as one block. On read error ok = false.
// Returns false if a seek was requested
static bool queue_audio(const elv::GroupHeader& group, int film_start, bool restart, bool& ok) {
  if (!group.audio_bytes) return true;
  uint8_t* place = wait_reserve(audio_packets, group.audio_bytes);
  if (!place) return false;
  ok = source.read(place, group.audio_bytes);
  if (ok)
    audio_packets.commit(group.audio_bytes, frames_to_ms(film_start) + group.first_packet * audio_packet_ms, restart,
                         restart);
  return true;
}

// Queue the film from start to its end or until a seek is requested. number: number of the start frame.
// Returns the number where the film ends
static int queue_film(const KeyFrame& start, int number, bool restart) {
  const int film_start = number - (int)start.frame;  // number of film frame 0
  bool ok = source.seek(start.offset);
  int i = start.frame;
  for (bool first = true; ok && i < film_frames; i++, first = false) {
    uint8_t frame_header[elv::HDR];
    ok = source.read(frame_header, elv::HDR);
    if (ok && elv::is_group(frame_header)) {
      uint8_t b[elv::GROUP_HDR];
      elv::GroupHeader group;
      memcpy(b, frame_header, elv::HDR);
      ok = source.read(b + elv::HDR, elv::GROUP_HDR - elv::HDR) && elv::read_group_header(b, group) &&
           (int)group.first_frame == i;
      if (ok && !queue_audio(group, film_start, restart, ok)) return 0;  // seek
      ok = ok && source.read(frame_header, elv::HDR);
    }
    const auto info = elv::Decoder::peek(frame_header);
    if (!ok || !info.ok || info.size > 400000) {
      ok = false;
      break;
    }
    uint8_t* place = wait_reserve(video_packets, elv::HDR + info.size);
    if (!place) return 0;  // seek
    memcpy(place, frame_header, elv::HDR);
    ok = source.read(place + elv::HDR, info.size);
    if (!ok) break;
    video_packets.commit(elv::HDR + info.size, film_start, first, restart);
    restart = false;
    queued_frames = film_start + i;
    if (seek_request >= 0) return 0;
  }
  if (!ok) {  // missing frames must not stall playback: seek 10 s past the bad spot
    printf("video read failed, frame %d\n", i);
    vTaskDelay(pdMS_TO_TICKS(500));
    const int next = i + 10 * fps_num / fps_den;
    if (seek_request < 0) seek_request = next < film_frames ? next : 0;
    return 0;
  }
  return film_start + film_frames;
}

// Drain the queues and restart numbering from film_frame.
static void restart_pipeline(int film_frame) {
  flushing = true;
  while (!video_packets.drained() || !audio_packets.drained()) vTaskDelay(1);
  // All slots will be freed; show the on-screen frame from a copy
  static uint8_t* still;
  const size_t bytes = video_w * video_h * 3 / 2;
  if (!still) still = (uint8_t*)heap_caps_aligned_alloc(64, bytes, MALLOC_CAP_SPIRAM);
  if (still && shown_pixels && shown_pixels != still) {
    memcpy(still, shown_pixels, bytes);
    esp_cache_msync(still, bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);  // the screen reads it by DMA
  }
  if (shown_pixels) shown_pixels = still;
  for (auto& frame : ready) frame.number = -1;
  decoded_frames = 0;
  queued_frames = 0;
  start_frame = film_frame;
  shown_frame = -1;
  flushing = false;
}

static void reader_task(void*) {
  KeyFrame start = keys[0];
  int number = 0;
  bool restart = true;
  for (;;) {
    if (seek_request >= 0) {
      start = find_start(seek_request, film_position());
      restart_pipeline(start.frame);
      seek_request = -1;
      number = 0;
      restart = true;
    }
    number = queue_film(start, number, restart);
    start = keys[0];
    restart = false;
  }
}

// ==== Decoder task ===============================================================================

// decode.cpp
elv::FrameInfo decode_frame(elv::Decoder& decoder, const uint8_t* data, size_t size);
void finish_row(elv::Decoder& decoder, int row);

static elv::Work* work;
static elv::Decoder decoder;

// Task that finishes on core 0 the MB rows decoded by core 1 (elv::RowWorker)
static TaskHandle_t row_task_handle;
static volatile int posted_row = -1, finished_row = -1;  // a finished row's DMA may still be running

// finish_row() passes the row's planes here; they are all started together.
static struct {
  void* data[3];
  uint32_t bytes[3];
} written[2];  // [row % 2]

static void IRAM_ATTR write_plane(void*, void* dst, const void* src, uint32_t n) {
  static int plane;
  if (plane == 0) row_dma.wait();
  const int row = finished_row + 1;
  written[row & 1].data[plane] = dst;
  written[row & 1].bytes[plane] = n;
  row_dma.add(dst, src, n);
  if (++plane == 3) {
    plane = 0;
    row_dma.start();
  }
}

static void row_task(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    while (finished_row < posted_row) {
      __sync_synchronize();
      finish_row(decoder, finished_row + 1);
      __sync_synchronize();
      finished_row = finished_row + 1;
    }
  }
}

static void IRAM_ATTR post_row(void*, int row) {
  if (row == 0) finished_row = posted_row = -1;  // the previous frame was done
  __sync_synchronize();
  posted_row = row;
  xTaskNotifyGive(row_task_handle);
}

static void IRAM_ATTR wait_row(void*, int row) {
  if (row < 0) return;
  while (finished_row < row) {}
  __sync_synchronize();
  if (finished_row == row) row_dma.wait();  // if the next row has started, this copy is already done
  // Drop what is left in the cache from the slot's previous frame
  static int invalidated_row;
  if (row == 0) invalidated_row = -1;
  while (invalidated_row < row) {
    const auto& w = written[++invalidated_row & 1];
    for (int plane = 0; plane < 3; plane++) Cache_Invalidate_Addr((uint32_t)w.data[plane], w.bytes[plane]);
  }
}

static void decoder_task(void*) {
  decoder.init(work, video_w, video_h, slots);
  decoder.worker = {nullptr, post_row, wait_row, write_plane};
  int held_until[elv::NREF];  // frame number in the slot; freed once a later frame is on screen
  for (int& number : held_until) number = -1000;

  for (int count = 0;; count++) {
    Packet packet;
    video_packets.pop(packet);
    if (flushing) {
      video_packets.release(packet);
      continue;
    }
    if (packet.restart) {
      for (int& number : held_until) number = -1000;
    } else if (packet.first) {
      // The start of the film does not reference its end but uses the same slots. Sorting the slots by
      // release order keeps the wait for the last frames from stalling the first ones.
      for (int i = 0; i < elv::NREF; i++)
        for (int k = i + 1; k < elv::NREF; k++)
          if (held_until[k] < held_until[i]) {
            const int number = held_until[i];
            held_until[i] = held_until[k];
            held_until[k] = number;
            uint8_t* slot = decoder.slot[i];
            decoder.slot[i] = decoder.slot[k];
            decoder.slot[k] = slot;
          }
    }
    const int store = elv::Decoder::peek(packet.data).store;
    while (shown_frame <= held_until[store] && !flushing) vTaskDelay(1);
    if (flushing) {
      video_packets.release(packet);
      continue;
    }

    uint32_t cycles = esp_cpu_get_cycle_count();
    const auto info = decode_frame(decoder, packet.data, packet.size);
    cycles = esp_cpu_get_cycle_count() - cycles;
    if (!info.ok) stats.bad_frames++;
    stats.video_bytes += packet.size;
    stats.decode_cycles += cycles;
    stats.decode_count++;
    if (cycles > stats.decode_max) stats.decode_max = cycles;

    const int number = packet.number + info.disp;
    held_until[store] = number;
    ReadyFrame& frame = ready[number % READY_COUNT];
    frame.pixels = decoder.slot[store];
    frame.number = number;
    decoded_frames = decoded_frames + 1;
    video_packets.release(packet);  // last: if the queue is drained, the decoder has stopped too
    if (count % 32 == 0) vTaskDelay(1);  // give the idle task some time
  }
}

// ==== Audio task =================================================================================

// The board has no audio output. With an external I2S amplifier, PCM (48 kHz, mono) goes out here.
static void write_audio(const int16_t* pcm, int samples) {
  (void)pcm;
  (void)samples;
}

static void audio_task(void*) {
  static int16_t pcm[ELVA_SAMPLES];
  static uint8_t data[1300];
  void* state = heap_caps_aligned_alloc(16, elva_size(), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!state || elva_init(state) != 0) {
    printf("audio init failed\n");
    vTaskDelete(nullptr);
  }
  int skip = audio_skip;  // encoder delay; unless skipped, audio lags video by that much
  for (;;) {
    Packet group;  // all the audio of one group
    audio_packets.pop(group);
    if (group.restart) {
      elva_init(state);
      skip = audio_skip;
    }
    int ms = group.number;
    for (uint32_t pos = 0; pos + 2 <= group.size; ms += audio_packet_ms) {
      const uint32_t size = group.data[pos] | group.data[pos + 1] << 8;
      pos += 2;
      if (size > sizeof data || pos + size > group.size) {
        stats.audio_errors++;
        break;
      }
      while (!flushing && (shown_frame < 0 || frames_to_ms(shown_frame) < ms)) vTaskDelay(pdMS_TO_TICKS(5));
      if (flushing) break;
      memcpy(data, group.data + pos, size);
      pos += size;
      uint32_t cycles = esp_cpu_get_cycle_count();
      if (elva_decode(state, data, size, pcm) != ELVA_SAMPLES) stats.audio_errors++;
      stats.audio_cycles += esp_cpu_get_cycle_count() - cycles;
      stats.audio_count++;
      const int skipped = skip < ELVA_SAMPLES ? skip : ELVA_SAMPLES;
      skip -= skipped;
      write_audio(pcm + skipped, ELVA_SAMPLES - skipped);
    }
    audio_packets.release(group);
  }
}

// ==== Startup ====================================================================================

static bool allocate_buffers() {
  work = (elv::Work*)heap_caps_aligned_alloc(64, sizeof(elv::Work), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
  bool ok = work != nullptr;
  for (auto& strip : strips) {
    strip.data = (uint8_t*)heap_caps_aligned_alloc(16, video_w * BOUNCE_LINES * 3 / 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    ok &= strip.data != nullptr;
  }
  for (auto& slot : slots) {
    slot = (uint8_t*)heap_caps_aligned_calloc(elv::SLOT_ALIGN, 1, (elv::slot_bytes(video_w, video_h) + 63) & ~63,
                                              MALLOC_CAP_SPIRAM);
    ok &= slot != nullptr;
  }
  ok &= video_packets.init(512 << 10, 1024);
  ok &= audio_packets.init(256 << 10, 64);  // at least two groups: elv::MAX_GROUP_AUDIO
  for (auto& frame : ready) frame.number = -1;
  if (!ok) return false;
  // keep calloc's cached zeros from later overwriting what DMA wrote
  for (auto slot : slots)
    esp_cache_msync(slot, (elv::slot_bytes(video_w, video_h) + 63) & ~63,
                    ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE);
  screen_dma.init();
  row_dma.init();
  return true;
}

// ==== Touch and buttons ==========================================================================

static i2c_master_dev_handle_t touch;

static void init_touch() {
  static const uint8_t ADDRESSES[] = {0x5D, 0x14};
  for (const int address : ADDRESSES) {
    if (i2c_master_probe(i2c_bus, address, 50) != ESP_OK) continue;
    i2c_device_config_t device = {};
    device.scl_speed_hz = 400000;
    device.device_address = address;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &device, &touch));
    printf("touch: 0x%02x\n", address);
    return;
  }
  printf("touch not found\n");
}

// false if no new sample; else pressed and (if pressed) x, y are updated.
static bool read_touch(bool& pressed, int& x, int& y) {
  static const uint8_t STATUS[2] = {0x81, 0x4E}, CLEAR[3] = {0x81, 0x4E, 0};
  uint8_t b[6];  // status, track id, x (2), y (2)
  if (!touch || i2c_master_transmit_receive(touch, STATUS, 2, b, 6, 20) != ESP_OK || !(b[0] & 0x80)) return false;
  i2c_master_transmit(touch, CLEAR, 3, 20);
  pressed = (b[0] & 15) > 0;
  if (pressed) {
    x = b[2] | b[3] << 8;
    y = b[4] | b[5] << 8;
  }
  return true;
}

static void seek_to(int film_frame) {
  seek_request = film_frame < 0 ? 0 : film_frame >= film_frames ? film_frames - 1 : film_frame;
}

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
    const int from = seek_request >= 0 ? seek_request : film_position();
    seek_to(from + jumps_s[button] * fps_num / fps_den);
  }
  draw_buttons();
}

// Returns the drag position on the bar (permille), else -1
static int handle_touch() {
  static bool was_pressed;
  static int dragging = -1, x, y;
  static int64_t last_touch;
  const bool overlaps = ui_covers((LCD_H - video_h) / 2);  // does the UI overlap the video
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
    seek_to((int64_t)film_frames * dragging / 1000);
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
  const int position = film_position();
  ui_set_progress((int64_t)position * 1000 / film_frames, marker);
  char now[16], total[16], rest[16];
  const int shown = marker >= 0 ? (int64_t)film_frames * marker / 1000 : position;
  format_time(now, sizeof now, shown);
  format_time(total, sizeof total, film_frames);
  format_time(rest, sizeof rest, film_frames - shown);
  ui_text(6, 1, marker >= 0 ? UI_TITLE : UI_NORMAL, now, 8);
  ui_printf(6, 10, UI_DIM, 13, "/ %s", total);
  ui_printf(6, 24, UI_NORMAL, 8, "%.1f%%", shown * 100. / film_frames);
  ui_printf(6, 34, UI_DIM, 16, "left %s", rest);
  const char* state = marker >= 0 ? "seek to" : seek_request >= 0 ? "seeking" : paused ? "paused" : "";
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
  static auto last = stats;
  static int64_t last_time;
  static uint32_t last_idle[2], stall_history[10], second;
  static int last_number;
  const auto now = stats;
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
  const uint32_t stalls = now.stalls - last.stalls;
  stall_history[second++ % 10] = stalls;
  uint32_t recent = 0;
  for (uint32_t n : stall_history) recent += n;

  const int number = shown_frame;
  const double fps = number >= last_number ? (number - last_number) / seconds : 0;
  const double refresh = (now.refreshes - last.refreshes) / seconds;
  const uint32_t decoded = now.decode_count - last.decode_count;
  const double decode_ms = decoded ? (now.decode_cycles - last.decode_cycles) / 240e3 / decoded : 0;
  static double kbps;  // smoothed
  if (decoded) kbps += 0.2 * ((now.video_bytes - last.video_bytes) * 8e-3 * fps_num / fps_den / decoded - kbps);
  const uint64_t sd_micros = now.sd_micros - last.sd_micros;
  static double sd_speed;
  if (sd_micros) sd_speed = double(now.sd_bytes - last.sd_bytes) / sd_micros;
  const int buffered = queued_frames - number;
  float celsius = 0;
  if (thermometer) temperature_sensor_get_celsius(thermometer, &celsius);
  const int ram_kb = heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024;
  const int psram_kb = heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024;

  if (valid) {
    ui_printf(0, 1, UI_TITLE, 40, "ELV  %dx%d  %d fps", video_w, video_h, fps_num / fps_den);
    ui_printf(0, 42, UI_DIM, 37, "%s", use_sd ? "source: SD" : "source: flash");
    draw_load(1, "CPU0", load[0]);
    draw_load(41, "CPU1", load[1]);
    ui_printf(2, 1, UI_NORMAL, 18, "Speed %.1f fps", fps);
    ui_printf(2, 20, recent ? UI_WARN : UI_GOOD, 38, "Late frames %lu  (last 10 s: %lu)", (unsigned long)now.stalls,
              (unsigned long)recent);
    ui_printf(2, 60, now.bad_frames ? UI_WARN : UI_DIM, 19, "Corrupt %lu", (unsigned long)now.bad_frames);
    ui_printf(3, 1, UI_NORMAL, 36, "Decode %.1f ms, max %.0f (limit %d)", decode_ms, now.decode_max / 240e3,
              frames_to_ms(1));
    ui_printf(3, 40, UI_NORMAL, 18, "Ready %d/11 frames", decoded_frames - number - 1);
    ui_printf(3, 60, UI_DIM, 19, "Screen %.1f Hz", refresh);
    ui_printf(4, 1, UI_DIM, 17, "Bitrate %.0f kb/s", kbps);
    ui_printf(4, 20, UI_DIM, 30, "SD %.1f MB/s, buffered %.1f s", sd_speed, buffered * (double)fps_den / fps_num);
    ui_printf(4, 51, UI_DIM, 28, "RAM %d kB  PSRAM %.1f MB", ram_kb, psram_kb / 1024.);
    ui_printf(0, 72, celsius > 80 ? UI_WARN : UI_DIM, 7, "%.0f °C", celsius);
  }
  if (valid && second % 10 == 0) {
    printf("%.1f s | %.1f fps | late %lu (10 s: %lu) | decode %.1f ms max %.1f | CPU %d%% %d%% | screen %.2f Hz, "
           "draw %.0f%%, buffer max %.0f us, late %lu | audio %.1f%% | ready %d, buffered %d | SD %.2f MB/s | "
           "RAM %d kB (largest %d), PSRAM %d kB | %.0f C\n",
           frames_to_ms(film_position()) / 1000., fps, (unsigned long)now.stalls, (unsigned long)recent, decode_ms,
           now.decode_max / 240e3, load[0], load[1], refresh, (now.fill_cycles - last.fill_cycles) / 2.4e6 / seconds,
           now.fill_delay_max / 240., (unsigned long)now.late_fills,
           (now.audio_cycles - last.audio_cycles) / 2.4e6 / seconds, decoded_frames - number - 1, buffered, sd_speed,
           ram_kb, (int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024, psram_kb, celsius);
    stats.decode_max = 0;
    stats.fill_delay_max = 0;
  }
  last = now;
  last_time = time;
  last_number = number;
}

static void run_interface() {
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

extern "C" void app_main() {  // runs on core 0; the panel ISR is installed here too
  init_expander();
  elv::FileHeader header;
  use_sd = mount_sd();
  if (use_sd && !open_video(header)) {
    printf("no valid FILM.ELV on SD\n");
    use_sd = false;
  }
  if (!use_sd && !open_video(header)) {
    printf("no video to play\n");
    return;
  }
  video_w = header.W;
  video_h = header.H;
  film_frames = header.frames;
  fps_num = header.fps_num;
  fps_den = header.fps_den;
  audio_packet_ms = header.audio_packet_ms;
  audio_skip = header.audio_skip;
  printf("%s: %dx%d, %d/%d fps\n", use_sd ? "SD" : "flash", video_w, video_h, fps_num, fps_den);
  if (!load_key_frames(header)) {
    printf("video index read failed\n");
    return;
  }
  printf("%d frames, %d I frames\n", film_frames, key_count);
  if (!allocate_buffers()) {
    printf("out of memory\n");
    return;
  }
  init_touch();
  init_screen();
  // The panel may enter its color test without a signal: reset it with signal running, backlight last.
  const uint8_t outputs = EXIO_TOUCH_RST | (use_sd ? 0 : EXIO_SD_CS);
  vTaskDelay(pdMS_TO_TICKS(100));
  expander_write(expander_output, outputs);
  vTaskDelay(pdMS_TO_TICKS(20));
  expander_write(expander_output, outputs | EXIO_LCD_RST);
  vTaskDelay(pdMS_TO_TICKS(200));
  expander_write(expander_output, outputs | EXIO_LCD_RST | EXIO_BACKLIGHT);

  xTaskCreatePinnedToCore(reader_task, "reader", 6144, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(audio_task, "audio", 12288, nullptr, 11, nullptr, 0);
  xTaskCreatePinnedToCore(row_task, "row", 4096, nullptr, 15, &row_task_handle, 0);
  xTaskCreatePinnedToCore(decoder_task, "decoder", 8192, nullptr, 10, nullptr, 1);
  vTaskPrioritySet(nullptr, 3);
  run_interface();
}
