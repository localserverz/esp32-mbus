// SPDX-License-Identifier: GPL-3.0-or-later
// wM-Bus radio coprocessor: receives T1/C1 telegrams on a CC1101 and writes
// them as JSON lines over USB-Serial-JTAG. Decoding happens on the host.
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "radio.h"

#define FW_VERSION "0.1.0"
#define LED_GPIO 19
#define STATS_INTERVAL_MS 60000
#define WRITE_TIMEOUT_MS 20

// IMMRMKW ESP32-C6 + CC1101 board.
static const radio_config_t RADIO = {
    .sck = 6, .mosi = 7, .miso = 2, .cs = 18, .gdo0 = 15, .freq_hz = 868950000,
};

static SemaphoreHandle_t s_out_lock;
static uint32_t s_write_dropped;
static uint8_t s_partnum, s_version;
static bool s_radio_ok;

// Writes one whole line. If the host is not reading, the line is dropped
// instead of blocking the caller.
static void out_line(const char *line, size_t len) {
  xSemaphoreTake(s_out_lock, portMAX_DELAY);
  if (usb_serial_jtag_write_bytes(line, len, pdMS_TO_TICKS(WRITE_TIMEOUT_MS)) < (int)len)
    s_write_dropped++;
  xSemaphoreGive(s_out_lock);
}

static int log_vprintf(const char *fmt, va_list args) {
  char buf[256];
  int n = vsnprintf(buf, sizeof buf, fmt, args);
  if (n > (int)sizeof buf - 1)
    n = sizeof buf - 1;
  if (n > 0)
    out_line(buf, n);
  return n;
}

static void send_hello(void) {
  char line[160];
  int n = snprintf(line, sizeof line,
                   "{\"type\":\"hello\",\"fw\":\"%s\",\"radio\":\"cc1101\",\"radio_ok\":%s,"
                   "\"partnum\":%u,\"version\":%u,\"freq_hz\":%lu}\n",
                   FW_VERSION, s_radio_ok ? "true" : "false", s_partnum, s_version,
                   (unsigned long)RADIO.freq_hz);
  out_line(line, n);
}

static void send_stats(void) {
  char line[200];
  int n = snprintf(line, sizeof line,
                   "{\"type\":\"stats\",\"ok\":%lu,\"crc_err\":%lu,\"dec_err\":%lu,"
                   "\"overflow\":%lu,\"timeout\":%lu,\"dropped\":%lu,\"uptime_s\":%lu}\n",
                   (unsigned long)radio_stats.ok, (unsigned long)radio_stats.crc_err,
                   (unsigned long)radio_stats.dec_err, (unsigned long)radio_stats.overflow,
                   (unsigned long)radio_stats.timeout,
                   (unsigned long)(radio_stats.dropped + s_write_dropped),
                   (unsigned long)(esp_timer_get_time() / 1000000));
  out_line(line, n);
}

static void send_frame(const radio_frame_t *f) {
  static char line[96 + 2 * WMBUS_FRAME_MAX];
  int n = snprintf(line, sizeof line,
                   "{\"type\":\"frame\",\"mode\":\"%s\",\"format\":\"%c\",\"rssi\":%d,\"hex\":\"",
                   f->mode == WMBUS_MODE_C1 ? "C1" : "T1", f->format, f->rssi_dbm);
  for (int i = 0; i < f->len; i++)
    n += snprintf(line + n, sizeof line - n, "%02x", f->data[i]);
  n += snprintf(line + n, sizeof line - n, "\"}\n");
  out_line(line, n);
}

// Sends frames, blinks the LED while frames arrive, and reports stats.
static void output_task(void *arg) {
  QueueHandle_t frames = arg;
  static radio_frame_t frame;
  TickType_t last_stats = xTaskGetTickCount();
  for (;;) {
    if (xQueueReceive(frames, &frame, pdMS_TO_TICKS(100)) == pdTRUE) {
      gpio_set_level(LED_GPIO, 1);
      send_frame(&frame);
    } else {
      gpio_set_level(LED_GPIO, 0);
    }
    if (xTaskGetTickCount() - last_stats >= pdMS_TO_TICKS(STATS_INTERVAL_MS)) {
      last_stats = xTaskGetTickCount();
      send_stats();
    }
  }
}

// Reads host commands, one JSON object per line. Only {"cmd":"hello"} exists.
static void command_task(void *arg) {
  char line[128];
  size_t len = 0;
  for (;;) {
    char c;
    if (usb_serial_jtag_read_bytes(&c, 1, portMAX_DELAY) != 1)
      continue;
    if (c != '\n' && c != '\r') {
      if (len < sizeof line - 1)
        line[len++] = c;
      continue;
    }
    line[len] = '\0';
    if (strstr(line, "\"cmd\":\"hello\""))
      send_hello();
    len = 0;
  }
}

void app_main(void) {
  usb_serial_jtag_driver_config_t usb = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
  usb.tx_buffer_size = 4096;
  ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
  s_out_lock = xSemaphoreCreateMutex();
  esp_log_set_vprintf(log_vprintf);

  gpio_config_t led = {.pin_bit_mask = 1ULL << LED_GPIO, .mode = GPIO_MODE_OUTPUT};
  ESP_ERROR_CHECK(gpio_config(&led));

  QueueHandle_t frames = xQueueCreate(8, sizeof(radio_frame_t));
  esp_err_t err = radio_start(&RADIO, frames, &s_partnum, &s_version);
  s_radio_ok = err == ESP_OK;
  if (!s_radio_ok)
    ESP_LOGE("main", "radio start failed: %s", esp_err_to_name(err));

  xTaskCreate(output_task, "output", 4096, frames, 5, NULL);
  xTaskCreate(command_task, "command", 3072, NULL, 4, NULL);
  send_hello();
}
