// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "wmbus_frame.h"

typedef struct {
  wmbus_mode_t mode;
  char format;
  int8_t rssi_dbm;
  uint16_t len;
  uint8_t data[WMBUS_FRAME_MAX];
} radio_frame_t;

typedef struct {
  uint32_t ok;       // frames that passed the CRC check
  uint32_t crc_err;  // frames with a DLL CRC mismatch
  uint32_t dec_err;  // invalid 3-of-6 symbols or unknown frame start (often noise)
  uint32_t overflow; // CC1101 RX FIFO overflows
  uint32_t timeout;  // FIFO stopped filling mid-frame
  uint32_t dropped;  // output queue full
} radio_stats_t;

typedef struct {
  int sck, mosi, miso, cs, gdo0;
  uint32_t freq_hz;
} radio_config_t;

// Configures the CC1101 and starts the receive task, which pushes
// radio_frame_t items to `frames`. Reports the chip's PARTNUM/VERSION.
esp_err_t radio_start(const radio_config_t *cfg, QueueHandle_t frames, uint8_t *partnum,
                      uint8_t *version);

extern volatile radio_stats_t radio_stats;
