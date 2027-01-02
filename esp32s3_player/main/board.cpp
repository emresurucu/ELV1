#include "board.h"

#include <stdio.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sd_protocol_defs.h"
#include "sdmmc_cmd.h"

static const gpio_num_t TOUCH_INT = GPIO_NUM_4;
static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t expander_config, expander_output;

static void expander_write(i2c_master_dev_handle_t device, uint8_t value) {
  ESP_ERROR_CHECK(i2c_master_transmit(device, &value, 1, 100));
}
void set_outputs(uint8_t exio) { expander_write(expander_output, exio); }

void init_expander() {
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

static sdmmc_card_t* card;

bool mount_sd() {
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
  const esp_err_t error = esp_vfs_fat_sdspi_mount("/sd", &host, &device, &mount, &card);
  if (error != ESP_OK) {
    printf("SD card mount failed: %s\n", esp_err_to_name(error));
    return false;
  }
  printf("SD: %s, %llu MB, %d kHz\n", card->cid.name,
         (unsigned long long)card->csd.capacity * card->csd.sector_size >> 20, card->real_freq_khz);
  return true;
}

void stop_sd_read() {
  sdmmc_command_t stop = {};
  stop.opcode = MMC_STOP_TRANSMISSION;
  stop.flags = SCF_CMD_AC | SCF_RSP_R1B;
  card->host.do_transaction(card->host.slot, &stop);
}

static i2c_master_dev_handle_t touch;

void init_touch() {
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


bool read_touch(bool& pressed, int& x, int& y) {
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
