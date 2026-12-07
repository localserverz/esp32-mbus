// SPDX-License-Identifier: GPL-3.0-or-later
// Wireless M-Bus link-layer helpers: 3-of-6 decoding, DLL CRC, frame sizing.
// Ported from SzczepanLeon/esphome-components (wmbus_radio) and
// wmbusmeters (src/wmbus.cc), both GPL-3.0.
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Largest raw frame read from the radio: T1, L=255, 17 blocks, 3-of-6 coded.
#define WMBUS_RAW_MAX 440
// Largest frame after CRC removal: L-field + 255 bytes.
#define WMBUS_FRAME_MAX 256
// Bytes needed from the radio before wmbus_raw_size() can answer.
#define WMBUS_HEAD_LEN 3

typedef enum { WMBUS_MODE_T1, WMBUS_MODE_C1 } wmbus_mode_t;

typedef enum {
  WMBUS_OK = 0,
  WMBUS_ERR_DECODE = -1, // invalid 3-of-6 symbol or unknown C1 block preamble
  WMBUS_ERR_CRC = -2,    // DLL CRC mismatch
  WMBUS_ERR_LEN = -3,    // frame too short or buffer too small
} wmbus_err_t;

// CRC-16/EN-13757: poly 0x3D65, init 0, xorout 0xFFFF.
uint16_t wmbus_crc16(const uint8_t *data, size_t len);

// Decodes `symbols` 6-bit 3-of-6 symbols (two per output byte) from `in`.
// Returns WMBUS_OK or WMBUS_ERR_DECODE.
int wmbus_decode3of6(const uint8_t *in, size_t symbols, uint8_t *out);

// Number of raw bytes to read for the whole frame, computed from the first
// WMBUS_HEAD_LEN raw bytes. Returns 0 if the head is not a valid frame start.
size_t wmbus_raw_size(const uint8_t *head);

// Turns a complete raw frame into a telegram that starts at the L-field and
// has its DLL CRCs removed (the format wmbusmeters reads). Returns the
// telegram length, or a negative wmbus_err_t.
int wmbus_frame_decode(const uint8_t *raw, size_t raw_len, uint8_t *out,
                       wmbus_mode_t *mode, char *format);

// CC1101 FREQ2..0 register value for a carrier frequency (26 MHz crystal).
uint32_t wmbus_cc1101_freq_reg(uint32_t freq_hz);

#ifdef __cplusplus
}
#endif
