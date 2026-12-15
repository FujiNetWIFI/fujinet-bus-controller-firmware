#ifndef CRC16_H
#define CRC16_H

#include <cstdint>

// After the three A1 sync bytes of a double-density field.
static constexpr uint16_t CRC16_AFTER_SYNC = 0xCDB4;

// The CRC a WD1773 writes after each ID and data field.
inline uint16_t crc16(uint16_t crc, uint8_t byte)
{
  crc ^= byte << 8;
  for (unsigned bit = 0; bit < 8; bit++)
    crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  return crc;
}

#endif // CRC16_H
