// Plays the film in the "film" partition on the board's display and speaker.
#include "bsp/esp-bsp.h"
#include "elv1.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define ROWS 8  // elv_rgb565() works in steps of 8 rows

static SemaphoreHandle_t free_buffers;

static bool on_sent(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t* event, void* arg) {
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(free_buffers, &woken);
    return woken;
}

static void play_sound(void* speaker, const int16_t* samples, int count) {
    esp_codec_dev_write(speaker, (void*)samples, count * sizeof *samples);  // blocks until there is room
}

static esp_codec_dev_handle_t start_speaker(void) {
    esp_codec_dev_handle_t speaker = bsp_audio_codec_speaker_init();
    esp_codec_dev_sample_info_t format = {.sample_rate = 48000, .channel = 1, .bits_per_sample = 16};
    if (!speaker || esp_codec_dev_open(speaker, &format) != ESP_CODEC_DEV_OK) return NULL;
    esp_codec_dev_set_out_vol(speaker, 60);
    return speaker;
}

void app_main(void) {
    // Display and speaker first: the player takes DMA channels that are left
    esp_lcd_panel_handle_t panel;
    esp_lcd_panel_io_handle_t io;
    const bsp_display_config_t display = {.max_transfer_sz = BSP_LCD_H_RES * ROWS * 2};
    ESP_ERROR_CHECK(bsp_display_new(&display, &panel, &io));
    const esp_lcd_panel_io_callbacks_t callbacks = {.on_color_trans_done = on_sent};
    ESP_ERROR_CHECK(esp_lcd_panel_io_register_event_callbacks(io, &callbacks, NULL));
    esp_codec_dev_handle_t speaker = start_speaker();

    uint16_t* buffers[2];
    for (int i = 0; i < 2; i++) {
        buffers[i] = heap_caps_aligned_calloc(16, BSP_LCD_H_RES * ROWS, 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        ESP_ERROR_CHECK(buffers[i] ? ESP_OK : ESP_ERR_NO_MEM);
    }
    free_buffers = xSemaphoreCreateCounting(2, 2);
    for (int y = 0; y < BSP_LCD_V_RES; y += ROWS) {  // black
        xSemaphoreTake(free_buffers, portMAX_DELAY);
        esp_lcd_panel_draw_bitmap(panel, 0, y, BSP_LCD_H_RES, y + ROWS, buffers[0]);
    }
    for (int i = 0; i < 2; i++) xSemaphoreTake(free_buffers, portMAX_DELAY);  // all sent
    for (int i = 0; i < 2; i++) xSemaphoreGive(free_buffers);
    esp_lcd_panel_disp_on_off(panel, true);
    bsp_display_backlight_on();

    elv_config_t config = ELV_CONFIG_DEFAULT();
    config.partition = "film";
    config.loop = true;
    config.sound = speaker ? play_sound : NULL;
    config.sound_arg = speaker;
    elv_handle_t film;
    ESP_ERROR_CHECK(elv_open(&config, &film));
    const elv_info_t info = elv_get_info(film);
    ESP_ERROR_CHECK(info.width <= BSP_LCD_H_RES && info.height <= BSP_LCD_V_RES ? ESP_OK : ESP_ERR_INVALID_SIZE);
    const int left = (BSP_LCD_H_RES - info.width) / 2, top = (BSP_LCD_V_RES - info.height) / 2;

    for (int frame = 1, next = 0; elv_wait_frame(film); frame++) {
        for (int y = 0; y < info.height; y += ROWS, next ^= 1) {
            xSemaphoreTake(free_buffers, portMAX_DELAY);
            elv_rgb565(film, y, ROWS, buffers[next], info.width, BSP_LCD_BIGENDIAN);
            esp_lcd_panel_draw_bitmap(panel, left, top + y, left + info.width, top + y + ROWS, buffers[next]);
        }
        if (frame % 240 == 0) {
            const elv_stats_t stats = elv_get_stats(film);
            ESP_LOGI("film", "%d frames, late %lu, decoding %.1f ms per frame", frame, (unsigned long)stats.late,
                     stats.cycles / 240e3 / stats.decoded);
        }
    }
}
