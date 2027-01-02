#include "network.h"

#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "nvs_flash.h"

static const char* const TAG = "network";
static EventGroupHandle_t events;
enum { CONNECTED = 1 };

static void on_event(void* arg, esp_event_base_t base, int32_t id, void* data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) ESP_LOGW(TAG, "no connection, trying again");
    if (base == WIFI_EVENT && (id == WIFI_EVENT_STA_START || id == WIFI_EVENT_STA_DISCONNECTED)) esp_wifi_connect();
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) xEventGroupSetBits(events, CONNECTED);
}

void network_start(void) {
    esp_err_t error = nvs_flash_init();
    if (error == ESP_ERR_NVS_NO_FREE_PAGES || error == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        error = nvs_flash_init();
    }
    ESP_ERROR_CHECK(error);
    events = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));
    wifi_config_t config = {.sta = {.ssid = CONFIG_FILM_WIFI_SSID, .password = CONFIG_FILM_WIFI_PASSWORD}};
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    xEventGroupWaitBits(events, CONNECTED, pdFALSE, pdTRUE, portMAX_DELAY);
}

// One request delivers the film from some offset to its end. A new one is needed only after a seek or an error.
int network_read(void* arg, uint32_t offset, void* buffer, int bytes) {
    static esp_http_client_handle_t client;
    static uint32_t position;
    static bool open;
    if (!client) {
        const esp_http_client_config_t config = {.url = CONFIG_FILM_URL, .timeout_ms = 3000};
        client = esp_http_client_init(&config);
        if (!client) return -1;
    }
    if (!open || offset != position) {
        esp_http_client_close(client);
        open = false;
        char range[32];
        snprintf(range, sizeof range, "bytes=%lu-", (unsigned long)offset);
        esp_http_client_set_header(client, "Range", range);
        if (esp_http_client_open(client, 0) != ESP_OK) return -1;
        esp_http_client_fetch_headers(client);
        const int status = esp_http_client_get_status_code(client);
        if (status != 206) {
            ESP_LOGE(TAG, "the server answered %d, expected 206 (range requests)", status);
            return -1;
        }
        open = true;
        position = offset;
    }
    const int got = esp_http_client_read(client, buffer, bytes);
    if (got <= 0) open = false;
    else position += got;
    return got;
}
