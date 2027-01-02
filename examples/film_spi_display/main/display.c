#include "display.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define ROWS 8  // elv_rgb565() works in steps of 8 rows

static esp_lcd_panel_handle_t panel;
static uint16_t* buffers[2];  // one is filled while the other is sent
static SemaphoreHandle_t free_buffers;

static bool on_sent(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t* event, void* arg) {
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(free_buffers, &woken);
    return woken;
}

static void start_panel(void) {
    const spi_bus_config_t bus = {
        .sclk_io_num = CONFIG_LCD_CLK, .mosi_io_num = CONFIG_LCD_MOSI, .miso_io_num = -1, .quadwp_io_num = -1,
        .quadhd_io_num = -1, .max_transfer_sz = CONFIG_LCD_WIDTH * ROWS * 2,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
    const esp_lcd_panel_io_spi_config_t io_config = {
        .cs_gpio_num = CONFIG_LCD_CS, .dc_gpio_num = CONFIG_LCD_DC, .pclk_hz = CONFIG_LCD_MHZ * 1000000,
        .lcd_cmd_bits = 8, .lcd_param_bits = 8, .trans_queue_depth = 4, .on_color_trans_done = on_sent,
    };
    esp_lcd_panel_io_handle_t io;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI2_HOST, &io_config, &io));
#if CONFIG_LCD_BGR
    const lcd_rgb_element_order_t order = LCD_RGB_ELEMENT_ORDER_BGR;
#else
    const lcd_rgb_element_order_t order = LCD_RGB_ELEMENT_ORDER_RGB;
#endif
    const esp_lcd_panel_dev_config_t config = {.reset_gpio_num = CONFIG_LCD_RST, .rgb_ele_order = order, .bits_per_pixel = 16};
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io, &config, &panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
#if CONFIG_LCD_INVERT
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel, true));
#endif
#if CONFIG_LCD_SWAP_XY
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel, true));
#endif
    bool mirror_x = false, mirror_y = false;
#if CONFIG_LCD_MIRROR_X
    mirror_x = true;
#endif
#if CONFIG_LCD_MIRROR_Y
    mirror_y = true;
#endif
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel, mirror_x, mirror_y));
}

static void backlight_on(void) {
    if (CONFIG_LCD_BACKLIGHT < 0) return;
    gpio_set_direction(CONFIG_LCD_BACKLIGHT, GPIO_MODE_OUTPUT);
    gpio_set_level(CONFIG_LCD_BACKLIGHT, 1);
}

void display_start(void) {
    free_buffers = xSemaphoreCreateCounting(2, 2);
    for (int i = 0; i < 2; i++) {
        buffers[i] = heap_caps_aligned_calloc(16, CONFIG_LCD_WIDTH * ROWS, 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        ESP_ERROR_CHECK(buffers[i] ? ESP_OK : ESP_ERR_NO_MEM);
    }
    start_panel();
    for (int y = 0; y < CONFIG_LCD_HEIGHT; y += ROWS) {  // black
        xSemaphoreTake(free_buffers, portMAX_DELAY);
        esp_lcd_panel_draw_bitmap(panel, 0, y, CONFIG_LCD_WIDTH, y + ROWS, buffers[0]);
    }
    for (int i = 0; i < 2; i++) xSemaphoreTake(free_buffers, portMAX_DELAY);  // all sent
    for (int i = 0; i < 2; i++) xSemaphoreGive(free_buffers);
    esp_lcd_panel_disp_on_off(panel, true);
    backlight_on();
}

void display_frame(elv_handle_t film) {
    static int next;
    const elv_info_t info = elv_get_info(film);
    const int left = (CONFIG_LCD_WIDTH - info.width) / 2, top = (CONFIG_LCD_HEIGHT - info.height) / 2;
    for (int y = 0; y < info.height; y += ROWS, next ^= 1) {
        xSemaphoreTake(free_buffers, portMAX_DELAY);
        elv_rgb565(film, y, ROWS, buffers[next], info.width, true);
        esp_lcd_panel_draw_bitmap(panel, left, top + y, left + info.width, top + y + ROWS, buffers[next]);
    }
}
