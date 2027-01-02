// Plays a film from a web server on an SPI display. Set the network, the address and the pins with idf.py menuconfig.
#include "display.h"
#include "elv1.h"
#include "esp_log.h"
#include "network.h"

void app_main(void) {
    display_start();  // before the film: the player takes DMA channels that are left
    network_start();

    elv_config_t config = ELV_CONFIG_DEFAULT();
    config.read = network_read;
    config.loop = true;
    elv_handle_t film;
    ESP_ERROR_CHECK(elv_open(&config, &film));
    const elv_info_t info = elv_get_info(film);
    ESP_ERROR_CHECK(info.width <= CONFIG_LCD_WIDTH && info.height <= CONFIG_LCD_HEIGHT ? ESP_OK : ESP_ERR_INVALID_SIZE);

    for (int frame = 1; elv_wait_frame(film); frame++) {
        display_frame(film);
        if (frame % 240 == 0) {
            const elv_stats_t stats = elv_get_stats(film);
            ESP_LOGI("film", "%d frames, late %lu, %d read ahead, decoding %.1f ms per frame", frame,
                     (unsigned long)stats.late, stats.buffered, stats.cycles / 240e3 / stats.decoded);
        }
    }
}
