// SPDX-License-Identifier: GPL-3.0-or-later
// Host unit tests for components/wmbus. Build: see test/run.sh
#include <stdio.h>
#include <string.h>

#include "wmbus_frame.h"

static int failures;
#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) {                                                             \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                   \
      failures++;                                                              \
    }                                                                          \
  } while (0)

static size_t from_hex(const char *hex, uint8_t *out) {
  size_t n = 0;
  for (; hex[0] && hex[1]; hex += 2) {
    unsigned v;
    sscanf(hex, "%2x", &v);
    out[n++] = (uint8_t)v;
  }
  return n;
}

static void put_crc(uint8_t *at, const uint8_t *from, size_t len) {
  uint16_t crc = wmbus_crc16(from, len);
  at[0] = (uint8_t)(crc >> 8);
  at[1] = (uint8_t)crc;
}

// Telegram without CRCs -> format A frame with CRCs after each block.
static size_t to_format_a(const uint8_t *t, size_t len, uint8_t *out) {
  size_t n = 0;
  memcpy(out, t, 10);
  put_crc(out + 10, out, 10);
  n = 12;
  for (size_t pos = 10; pos < len; pos += 16) {
    size_t blen = len - pos < 16 ? len - pos : 16;
    memcpy(out + n, t + pos, blen);
    put_crc(out + n + blen, out + n, blen);
    n += blen + 2;
  }
  return n;
}

// Telegram without CRCs -> format B frame (L counts the CRC bytes).
static size_t to_format_b(const uint8_t *t, size_t len, uint8_t *out) {
  if (len <= 126) {
    memcpy(out, t, len);
    out[0] = (uint8_t)(len + 1);
    put_crc(out + len, out, len);
    return len + 2;
  }
  memcpy(out, t, 126);
  out[0] = (uint8_t)(len + 3);
  put_crc(out + 126, out, 126);
  memcpy(out + 128, t + 126, len - 126);
  put_crc(out + 128 + len - 126, out + 128, len - 126);
  return len + 4;
}

static const uint8_t NIBBLE_TO_SYMBOL[16] = {0x16, 0x0D, 0x0E, 0x0B, 0x1C, 0x19, 0x1A, 0x13,
                                             0x2C, 0x25, 0x26, 0x23, 0x34, 0x31, 0x32, 0x29};

static size_t encode3of6(const uint8_t *in, size_t len, uint8_t *out) {
  size_t bits = 0;
  memset(out, 0, (len * 12 + 7) / 8 + 1);
  for (size_t i = 0; i < len * 2; i++) {
    uint8_t nibble = i % 2 == 0 ? in[i / 2] >> 4 : in[i / 2] & 0x0F;
    uint8_t sym = NIBBLE_TO_SYMBOL[nibble];
    for (int b = 5; b >= 0; b--, bits++)
      if (sym & (1 << b))
        out[bits / 8] |= (uint8_t)(0x80 >> (bits % 8));
  }
  return (bits + 7) / 8;
}

static void check_roundtrip(const char *name, const uint8_t *raw, size_t raw_len,
                            const uint8_t *telegram, size_t len, wmbus_mode_t want_mode,
                            char want_format) {
  uint8_t out[WMBUS_FRAME_MAX];
  wmbus_mode_t mode;
  char format = 0;
  size_t need = wmbus_raw_size(raw);
  int got = wmbus_frame_decode(raw, raw_len, out, &mode, &format);
  printf("%s: raw_size=%zu raw_len=%zu decoded=%d mode=%d format=%c\n", name, need,
         raw_len, got, mode, format);
  CHECK(need <= raw_len);
  CHECK(got == (int)len);
  CHECK(got > 0 && memcmp(out, telegram, len) == 0);
  CHECK(mode == want_mode);
  CHECK(format == want_format);
}

int main(void) {
  // CRC-16/EN-13757 catalogue check value.
  CHECK(wmbus_crc16((const uint8_t *)"123456789", 9) == 0xC2B7);
  CHECK(wmbus_cc1101_freq_reg(868950000) == 0x216BD0);

  // Kamstrup Multical21 telegram from wmbusmeters' checkWMBusFrame comment.
  // The comment's copy is 39 bytes but its L-field says 0x2A, so fix L.
  uint8_t telegram[WMBUS_FRAME_MAX];
  size_t tlen = from_hex(
      "2A442D2C998734761B168D2021D087192158387802FF2071000413F81800004413F8180000615B",
      telegram);
  telegram[0] = (uint8_t)(tlen - 1);

  uint8_t frame[WMBUS_RAW_MAX], raw[WMBUS_RAW_MAX + 4];
  size_t flen, rlen;

  // T1: format A, 3-of-6 coded, followed by noise.
  flen = to_format_a(telegram, tlen, frame);
  rlen = encode3of6(frame, flen, raw);
  CHECK(wmbus_raw_size(raw) == rlen);
  raw[rlen] = 0xA5;
  check_roundtrip("T1", raw, rlen + 1, telegram, tlen, WMBUS_MODE_T1, 'A');

  // C1 format A.
  raw[0] = 0x54;
  raw[1] = 0xCD;
  memcpy(raw + 2, frame, flen);
  check_roundtrip("C1-A", raw, flen + 2, telegram, tlen, WMBUS_MODE_C1, 'A');

  // C1 format B, short (one CRC).
  raw[1] = 0x3D;
  flen = to_format_b(telegram, tlen, raw + 2);
  check_roundtrip("C1-B", raw, flen + 2, telegram, tlen, WMBUS_MODE_C1, 'B');

  // Long telegram: format A with many blocks, and format B with two CRCs.
  uint8_t big[200];
  memcpy(big, telegram, tlen);
  for (size_t i = tlen; i < sizeof big; i++)
    big[i] = (uint8_t)(i * 7);
  big[0] = sizeof big - 1;
  flen = to_format_a(big, sizeof big, frame);
  rlen = encode3of6(frame, flen, raw);
  check_roundtrip("T1-long", raw, rlen, big, sizeof big, WMBUS_MODE_T1, 'A');
  raw[0] = 0x54;
  raw[1] = 0x3D;
  flen = to_format_b(big, sizeof big, raw + 2);
  check_roundtrip("C1-B-long", raw, flen + 2, big, sizeof big, WMBUS_MODE_C1, 'B');

  // Corrupted payload byte -> CRC error.
  uint8_t out[WMBUS_FRAME_MAX];
  wmbus_mode_t mode;
  char format;
  raw[40] ^= 0x01;
  CHECK(wmbus_frame_decode(raw, flen + 2, out, &mode, &format) == WMBUS_ERR_CRC);

  // Invalid 3-of-6 symbol at the start -> not a frame.
  memset(raw, 0, 8);
  CHECK(wmbus_raw_size(raw) == 0);
  CHECK(wmbus_frame_decode(raw, 8, out, &mode, &format) == WMBUS_ERR_DECODE);

  // Unknown C1 block preamble.
  raw[0] = 0x54;
  raw[1] = 0x00;
  CHECK(wmbus_raw_size(raw) == 0);

  printf(failures ? "%d FAILED\n" : "all passed\n", failures);
  return failures != 0;
}
