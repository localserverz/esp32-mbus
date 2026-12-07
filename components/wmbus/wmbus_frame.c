// SPDX-License-Identifier: GPL-3.0-or-later
// Ported from SzczepanLeon/esphome-components (wmbus_radio: packet.cpp,
// decode3of6.cpp) and wmbusmeters (src/wmbus.cc: trimCRCsFrameFormatA/B).
#include "wmbus_frame.h"

#include <string.h>

#define C1_PREAMBLE 0x54
#define C1_BLOCK_A 0xCD
#define C1_BLOCK_B 0x3D
#define C1_PREFIX_LEN 2
#define FORMAT_A_BYTES_MAX (WMBUS_FRAME_MAX + 2 * 17)

uint16_t wmbus_crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x3D65) : (uint16_t)(crc << 1);
  }
  return crc ^ 0xFFFF;
}

// 3-of-6 symbol -> 0x10 | nibble; 0 marks an invalid symbol.
static const uint8_t SYMBOL_TO_NIBBLE[64] = {
    [0x16] = 0x10, [0x0D] = 0x11, [0x0E] = 0x12, [0x0B] = 0x13,
    [0x1C] = 0x14, [0x19] = 0x15, [0x1A] = 0x16, [0x13] = 0x17,
    [0x2C] = 0x18, [0x25] = 0x19, [0x26] = 0x1A, [0x23] = 0x1B,
    [0x34] = 0x1C, [0x31] = 0x1D, [0x32] = 0x1E, [0x29] = 0x1F,
};

int wmbus_decode3of6(const uint8_t *in, size_t symbols, uint8_t *out) {
  for (size_t i = 0; i < symbols; i++) {
    size_t bit = i * 6;
    size_t byte = bit / 8;
    unsigned shift = bit % 8;
    uint8_t code = (uint8_t)(in[byte] << shift);
    if (shift > 2)
      code |= in[byte + 1] >> (8 - shift);
    code >>= 2;
    uint8_t nibble = SYMBOL_TO_NIBBLE[code];
    if (!nibble)
      return WMBUS_ERR_DECODE;
    nibble &= 0x0F;
    if (i % 2 == 0)
      out[i / 2] = (uint8_t)(nibble << 4);
    else
      out[i / 2] |= nibble;
  }
  return WMBUS_OK;
}

// Format A size including DLL CRCs: first block 10 bytes, then 16-byte blocks,
// each followed by a 2-byte CRC.
static size_t format_a_bytes(uint8_t l_field) {
  size_t blocks = l_field < 26 ? 2 : (size_t)(l_field - 26) / 16 + 3;
  return (size_t)l_field + 1 + 2 * blocks;
}

static size_t encoded_size(size_t decoded) { return (3 * decoded + 1) / 2; }

size_t wmbus_raw_size(const uint8_t *head) {
  if (head[0] == C1_PREAMBLE) {
    if (head[1] == C1_BLOCK_A)
      return C1_PREFIX_LEN + format_a_bytes(head[2]);
    if (head[1] == C1_BLOCK_B)
      return C1_PREFIX_LEN + 1 + (size_t)head[2];
    return 0;
  }
  uint8_t l_field;
  if (wmbus_decode3of6(head, 2, &l_field) != WMBUS_OK)
    return 0;
  return encoded_size(format_a_bytes(l_field));
}

static int trim_format_a(const uint8_t *in, size_t len, uint8_t *out) {
  if (len < 12)
    return WMBUS_ERR_LEN;
  if (wmbus_crc16(in, 10) != (uint16_t)(in[10] << 8 | in[11]))
    return WMBUS_ERR_CRC;
  memcpy(out, in, 10);
  size_t n = 10;
  size_t pos = 12;
  for (; pos + 18 <= len; pos += 18) {
    if (wmbus_crc16(in + pos, 16) != (uint16_t)(in[pos + 16] << 8 | in[pos + 17]))
      return WMBUS_ERR_CRC;
    memcpy(out + n, in + pos, 16);
    n += 16;
  }
  if (pos + 2 < len) {
    size_t end = len - 2;
    if (wmbus_crc16(in + pos, end - pos) != (uint16_t)(in[end] << 8 | in[end + 1]))
      return WMBUS_ERR_CRC;
    memcpy(out + n, in + pos, end - pos);
    n += end - pos;
  }
  out[0] = (uint8_t)(n - 1);
  return (int)n;
}

static int trim_format_b(const uint8_t *in, size_t len, uint8_t *out) {
  if (len < 12)
    return WMBUS_ERR_LEN;
  size_t crc1 = len <= 128 ? len - 2 : 126;
  size_t crc2 = len <= 128 ? 0 : len - 2;
  if (wmbus_crc16(in, crc1) != (uint16_t)(in[crc1] << 8 | in[crc1 + 1]))
    return WMBUS_ERR_CRC;
  memcpy(out, in, crc1);
  size_t n = crc1;
  if (crc2) {
    size_t from = crc1 + 2;
    if (wmbus_crc16(in + from, crc2 - from) != (uint16_t)(in[crc2] << 8 | in[crc2 + 1]))
      return WMBUS_ERR_CRC;
    memcpy(out + n, in + from, crc2 - from);
    n += crc2 - from;
  }
  out[0] = (uint8_t)(n - 1);
  return (int)n;
}

int wmbus_frame_decode(const uint8_t *raw, size_t raw_len, uint8_t *out,
                       wmbus_mode_t *mode, char *format) {
  if (raw_len < WMBUS_HEAD_LEN)
    return WMBUS_ERR_LEN;
  size_t need = wmbus_raw_size(raw);
  if (need == 0)
    return WMBUS_ERR_DECODE;
  if (raw_len < need)
    return WMBUS_ERR_LEN;

  if (raw[0] == C1_PREAMBLE) {
    *mode = WMBUS_MODE_C1;
    const uint8_t *frame = raw + C1_PREFIX_LEN;
    if (raw[1] == C1_BLOCK_A) {
      *format = 'A';
      return trim_format_a(frame, format_a_bytes(frame[0]), out);
    }
    *format = 'B';
    return trim_format_b(frame, (size_t)frame[0] + 1, out);
  }

  *mode = WMBUS_MODE_T1;
  *format = 'A';
  uint8_t l_field;
  wmbus_decode3of6(raw, 2, &l_field);
  size_t n = format_a_bytes(l_field);
  uint8_t decoded[FORMAT_A_BYTES_MAX];
  if (wmbus_decode3of6(raw, 2 * n, decoded) != WMBUS_OK)
    return WMBUS_ERR_DECODE;
  return trim_format_a(decoded, n, out);
}

uint32_t wmbus_cc1101_freq_reg(uint32_t freq_hz) {
  return (uint32_t)(((uint64_t)freq_hz << 16) / 26000000u);
}
