// SPDX-License-Identifier: GPL-3.0-or-later
// Minimal TI CC1101 SPI access (register map from the CC1101 datasheet, SWRS061).
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Configuration registers
enum {
  CC1101_IOCFG2 = 0x00, CC1101_IOCFG1, CC1101_IOCFG0, CC1101_FIFOTHR, CC1101_SYNC1,
  CC1101_SYNC0, CC1101_PKTLEN, CC1101_PKTCTRL1, CC1101_PKTCTRL0, CC1101_ADDR,
  CC1101_CHANNR, CC1101_FSCTRL1, CC1101_FSCTRL0, CC1101_FREQ2, CC1101_FREQ1,
  CC1101_FREQ0, CC1101_MDMCFG4, CC1101_MDMCFG3, CC1101_MDMCFG2, CC1101_MDMCFG1,
  CC1101_MDMCFG0, CC1101_DEVIATN, CC1101_MCSM2, CC1101_MCSM1, CC1101_MCSM0,
  CC1101_FOCCFG, CC1101_BSCFG, CC1101_AGCCTRL2, CC1101_AGCCTRL1, CC1101_AGCCTRL0,
  CC1101_WOREVT1, CC1101_WOREVT0, CC1101_WORCTRL, CC1101_FREND1, CC1101_FREND0,
  CC1101_FSCAL3, CC1101_FSCAL2, CC1101_FSCAL1, CC1101_FSCAL0, CC1101_RCCTRL1,
  CC1101_RCCTRL0, CC1101_FSTEST, CC1101_PTEST, CC1101_AGCTEST, CC1101_TEST2,
  CC1101_TEST1, CC1101_TEST0,
};

// Command strobes
enum {
  CC1101_SRES = 0x30, CC1101_SCAL = 0x33, CC1101_SRX = 0x34, CC1101_SIDLE = 0x36,
  CC1101_SFRX = 0x3A,
};

// Status registers (read with the burst bit set)
enum {
  CC1101_PARTNUM = 0x30, CC1101_VERSION = 0x31, CC1101_RSSI = 0x34,
  CC1101_MARCSTATE = 0x35, CC1101_RXBYTES = 0x3B,
};

#define CC1101_MARCSTATE_IDLE 0x01
#define CC1101_MARCSTATE_RXFIFO_OVERFLOW 0x11
#define CC1101_RXBYTES_OVERFLOW 0x80
#define CC1101_FIFO_SIZE 64

typedef struct {
  int sck, mosi, miso, cs;
} cc1101_pins_t;

esp_err_t cc1101_init(const cc1101_pins_t *pins, int spi_hz);
uint8_t cc1101_strobe(uint8_t cmd);
void cc1101_write_reg(uint8_t addr, uint8_t value);
// Reads a status register. Repeats until two reads match (errata SWRZ020,
// SPI read synchronization issue).
uint8_t cc1101_read_status(uint8_t addr);
// Burst-reads up to CC1101_FIFO_SIZE bytes from the RX FIFO.
void cc1101_read_fifo(uint8_t *buf, size_t len);

#ifdef __cplusplus
}
#endif
