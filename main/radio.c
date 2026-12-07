// SPDX-License-Identifier: GPL-3.0-or-later
// CC1101 wM-Bus T1/C1 receiver. Register values and the receive flow are
// ported from SzczepanLeon/esphome-components (wmbus_radio), GPL-3.0.
#include "radio.h"

#include "cc1101.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/task.h"

static const char *TAG = "radio";

#define GDO_SYNC_WORD 0x06
#define GDO_RXFIFO_THR 0x00
#define GDO_HI_Z 0x2E
#define GDO_INVERT 0x40
#define FIFO_STALL_US 500000
#define POLL_US 200

volatile radio_stats_t radio_stats;

static TaskHandle_t s_task;
static QueueHandle_t s_frames;

// 2-FSK, 100 kchip/s, 16-bit sync 0x543D: receives both T1 (3-of-6) and C1.
static const uint8_t REGS[][2] = {
    {CC1101_IOCFG2, GDO_SYNC_WORD | GDO_INVERT},
    {CC1101_IOCFG1, GDO_HI_Z},
    {CC1101_IOCFG0, GDO_RXFIFO_THR | GDO_INVERT}, // GDO0 low when FIFO >= 32 bytes
    {CC1101_FIFOTHR, 0x07},
    {CC1101_SYNC1, 0x54},
    {CC1101_SYNC0, 0x3D},
    {CC1101_PKTLEN, 0xFF},
    {CC1101_PKTCTRL1, 0x00},
    {CC1101_PKTCTRL0, 0x02}, // infinite packet length, no CRC
    {CC1101_ADDR, 0x00},
    {CC1101_CHANNR, 0x00},
    {CC1101_FSCTRL1, 0x08},
    {CC1101_FSCTRL0, 0x00},
    {CC1101_MDMCFG4, 0x5C},
    {CC1101_MDMCFG3, 0x04},
    {CC1101_MDMCFG2, 0x06},
    {CC1101_MDMCFG1, 0x22},
    {CC1101_MDMCFG0, 0xF8},
    {CC1101_DEVIATN, 0x44},
    {CC1101_MCSM2, 0x07},
    {CC1101_MCSM1, 0x00},
    {CC1101_MCSM0, 0x18},
    {CC1101_FOCCFG, 0x2E},
    {CC1101_BSCFG, 0xBF},
    {CC1101_AGCCTRL2, 0x43},
    {CC1101_AGCCTRL1, 0x09},
    {CC1101_AGCCTRL0, 0xB5},
    {CC1101_WOREVT1, 0x87},
    {CC1101_WOREVT0, 0x6B},
    {CC1101_WORCTRL, 0xFB},
    {CC1101_FREND1, 0xB6},
    {CC1101_FREND0, 0x10},
    {CC1101_FSCAL3, 0xEA},
    {CC1101_FSCAL2, 0x2A},
    {CC1101_FSCAL1, 0x00},
    {CC1101_FSCAL0, 0x1F},
    {CC1101_RCCTRL1, 0x41},
    {CC1101_RCCTRL0, 0x00},
    {CC1101_FSTEST, 0x59},
    {CC1101_PTEST, 0x7F},
    {CC1101_AGCTEST, 0x3F},
    {CC1101_TEST2, 0x81},
    {CC1101_TEST1, 0x35},
    {CC1101_TEST0, 0x09},
};

static void IRAM_ATTR gdo0_isr(void *arg) {
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(s_task, &woken);
  portYIELD_FROM_ISR(woken);
}

static void restart_rx(void) {
  cc1101_strobe(CC1101_SIDLE);
  int64_t start = esp_timer_get_time();
  uint8_t state;
  do {
    state = cc1101_read_status(CC1101_MARCSTATE) & 0x1F;
  } while (state != CC1101_MARCSTATE_IDLE && state != CC1101_MARCSTATE_RXFIFO_OVERFLOW &&
           esp_timer_get_time() - start < 5000);
  cc1101_strobe(CC1101_SFRX);
  ulTaskNotifyTake(pdTRUE, 0); // drop FIFO-threshold edges from the frame just read
  cc1101_strobe(CC1101_SRX);
}

// Reads `len` bytes from the RX FIFO as they arrive. Keeps at least one byte
// in the FIFO while more are expected (CC1101 errata SWRZ020).
static bool read_fifo(uint8_t *buf, size_t len) {
  size_t total = 0;
  int64_t last_progress = esp_timer_get_time();
  while (total < len) {
    uint8_t rxbytes = cc1101_read_status(CC1101_RXBYTES);
    if (rxbytes & CC1101_RXBYTES_OVERFLOW) {
      radio_stats.overflow++;
      return false;
    }
    size_t avail = rxbytes & 0x7F;
    size_t remaining = len - total;
    size_t n = remaining <= avail ? remaining : (avail > 0 ? avail - 1 : 0);
    if (n > 0) {
      cc1101_read_fifo(buf + total, n);
      total += n;
      last_progress = esp_timer_get_time();
      continue;
    }
    if (esp_timer_get_time() - last_progress > FIFO_STALL_US) {
      radio_stats.timeout++;
      return false;
    }
    esp_rom_delay_us(POLL_US);
  }
  return true;
}

static int8_t rssi_dbm(uint8_t raw) {
  int16_t v = raw >= 128 ? (int16_t)raw - 256 : raw;
  return (int8_t)(v / 2 - 74); // 74 dB offset at 868 MHz (TI DN505)
}

static void receive_one(void) {
  static uint8_t raw[WMBUS_RAW_MAX];
  static radio_frame_t frame;

  if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(60000))) {
    restart_rx();
    return;
  }
  if (!read_fifo(raw, WMBUS_HEAD_LEN)) {
    restart_rx();
    return;
  }
  uint8_t rssi = cc1101_read_status(CC1101_RSSI);
  size_t need = wmbus_raw_size(raw);
  if (need == 0 || need > WMBUS_RAW_MAX) {
    radio_stats.dec_err++;
    restart_rx();
    return;
  }
  bool complete = read_fifo(raw + WMBUS_HEAD_LEN, need - WMBUS_HEAD_LEN);
  restart_rx();
  if (!complete)
    return;

  int n = wmbus_frame_decode(raw, need, frame.data, &frame.mode, &frame.format);
  if (n == WMBUS_ERR_CRC) {
    radio_stats.crc_err++;
    return;
  }
  if (n < 0) {
    radio_stats.dec_err++;
    return;
  }
  radio_stats.ok++;
  frame.len = (uint16_t)n;
  frame.rssi_dbm = rssi_dbm(rssi);
  if (xQueueSend(s_frames, &frame, 0) != pdTRUE)
    radio_stats.dropped++;
}

static void radio_task(void *arg) {
  for (;;)
    receive_one();
}

esp_err_t radio_start(const radio_config_t *cfg, QueueHandle_t frames, uint8_t *partnum,
                      uint8_t *version) {
  s_frames = frames;
  cc1101_pins_t pins = {.sck = cfg->sck, .mosi = cfg->mosi, .miso = cfg->miso, .cs = cfg->cs};
  esp_err_t err = cc1101_init(&pins, 5 * 1000 * 1000);
  if (err != ESP_OK)
    return err;

  cc1101_strobe(CC1101_SRES);
  vTaskDelay(pdMS_TO_TICKS(10));
  *partnum = cc1101_read_status(CC1101_PARTNUM);
  *version = cc1101_read_status(CC1101_VERSION);
  ESP_LOGI(TAG, "CC1101 partnum=0x%02X version=0x%02X", *partnum, *version);
  if (*version == 0x00 || *version == 0xFF)
    return ESP_ERR_NOT_FOUND;

  for (size_t i = 0; i < sizeof REGS / sizeof REGS[0]; i++)
    cc1101_write_reg(REGS[i][0], REGS[i][1]);
  uint32_t freq = wmbus_cc1101_freq_reg(cfg->freq_hz);
  cc1101_write_reg(CC1101_FREQ2, (uint8_t)(freq >> 16));
  cc1101_write_reg(CC1101_FREQ1, (uint8_t)(freq >> 8));
  cc1101_write_reg(CC1101_FREQ0, (uint8_t)freq);
  cc1101_strobe(CC1101_SCAL);
  vTaskDelay(pdMS_TO_TICKS(2));

  // The FIFO fills in about 5 ms at 100 kchip/s, so this task runs at high priority.
  if (xTaskCreate(radio_task, "radio", 6144, NULL, configMAX_PRIORITIES - 2, &s_task) != pdPASS)
    return ESP_ERR_NO_MEM;

  gpio_config_t irq = {
      .pin_bit_mask = 1ULL << cfg->gdo0,
      .mode = GPIO_MODE_INPUT,
      .intr_type = GPIO_INTR_NEGEDGE,
  };
  ESP_ERROR_CHECK(gpio_config(&irq));
  ESP_ERROR_CHECK(gpio_install_isr_service(0));
  ESP_ERROR_CHECK(gpio_isr_handler_add(cfg->gdo0, gdo0_isr, NULL));

  restart_rx();
  return ESP_OK;
}
