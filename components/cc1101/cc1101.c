// SPDX-License-Identifier: GPL-3.0-or-later
#include "cc1101.h"

#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_rom_sys.h"

#define READ_BURST 0xC0
#define FIFO_ADDR 0x3F

static spi_device_handle_t s_dev;
static int s_cs, s_miso;

// Pulls CS low and waits for CHIP_RDYn (MISO low), as the datasheet requires.
static void select_chip(void) {
  gpio_set_level(s_cs, 0);
  for (int i = 0; i < 1000 && gpio_get_level(s_miso); i++)
    esp_rom_delay_us(1);
}

static void transfer(const uint8_t *tx, uint8_t *rx, size_t len) {
  spi_transaction_t t = {.length = len * 8, .tx_buffer = tx, .rx_buffer = rx};
  select_chip();
  spi_device_polling_transmit(s_dev, &t);
  gpio_set_level(s_cs, 1);
}

esp_err_t cc1101_init(const cc1101_pins_t *pins, int spi_hz) {
  s_cs = pins->cs;
  s_miso = pins->miso;

  gpio_config_t cs = {.pin_bit_mask = 1ULL << pins->cs, .mode = GPIO_MODE_OUTPUT};
  ESP_ERROR_CHECK(gpio_config(&cs));
  gpio_set_level(pins->cs, 1);

  spi_bus_config_t bus = {
      .sclk_io_num = pins->sck,
      .mosi_io_num = pins->mosi,
      .miso_io_num = pins->miso,
      .quadwp_io_num = -1,
      .quadhd_io_num = -1,
      .max_transfer_sz = CC1101_FIFO_SIZE + 1,
  };
  esp_err_t err = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);
  if (err != ESP_OK)
    return err;

  spi_device_interface_config_t dev = {
      .clock_speed_hz = spi_hz,
      .mode = 0,
      .spics_io_num = -1,
      .queue_size = 1,
  };
  return spi_bus_add_device(SPI2_HOST, &dev, &s_dev);
}

uint8_t cc1101_strobe(uint8_t cmd) {
  uint8_t status;
  transfer(&cmd, &status, 1);
  return status;
}

void cc1101_write_reg(uint8_t addr, uint8_t value) {
  uint8_t tx[2] = {addr, value}, rx[2];
  transfer(tx, rx, 2);
}

static uint8_t read_status_once(uint8_t addr) {
  uint8_t tx[2] = {addr | READ_BURST, 0}, rx[2];
  transfer(tx, rx, 2);
  return rx[1];
}

uint8_t cc1101_read_status(uint8_t addr) {
  uint8_t a = read_status_once(addr), b;
  while ((b = read_status_once(addr)) != a)
    a = b;
  return a;
}

void cc1101_read_fifo(uint8_t *buf, size_t len) {
  uint8_t tx[CC1101_FIFO_SIZE + 1], rx[CC1101_FIFO_SIZE + 1];
  if (len > CC1101_FIFO_SIZE)
    len = CC1101_FIFO_SIZE;
  memset(tx, 0, len + 1);
  tx[0] = FIFO_ADDR | READ_BURST;
  transfer(tx, rx, len + 1);
  memcpy(buf, rx + 1, len);
}
