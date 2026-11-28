#ifndef ISAROM_H
#define ISAROM_H

// Patching the option ROM (fujinet-msdos option-rom/) for the jumpered
// addresses. No pico SDK here, so the host tests can use it.

#include "types.h"
#include <cstddef>
#include <cstdint>

namespace ISAROM {

static constexpr size_t PATCH_MAGIC = 0x10;
static constexpr size_t PATCH_IO_BASE = 0x15;
static constexpr size_t PATCH_FLAGS = 0x17;
static constexpr size_t PATCH_VERSION = 0x18;
static constexpr uint8_t FLAG_PCJR = 0x01;
static constexpr uint8_t FLAG_FD4 = 0x02;

// From D0000h up a PCjr checks the cartridge CRC instead of the checksum.
static constexpr uint32_t PCJR_CRC_BASE = 0xD0000;

// The CRC a PCjr checks a cartridge with: x^16 + x^12 + x^5 + 1 from FFFFh,
// over the whole module including the CRC, which must come out zero.
inline uint16_t pcjrCRC(const uint8_t *data, size_t length)
{
  uint16_t crc = 0xFFFF;

  for (size_t idx = 0; idx < length; idx++) {
    crc ^= (uint16_t) data[idx] << 8;
    for (int bit = 0; bit < 8; bit++)
      crc = crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

// Fills in the patch table, then makes the image pass the BIOS's check.
// Nothing is written to an image without the table.
inline error_is_true patch(uint8_t *rom, size_t size, uint16_t ioBase, uint32_t romBase,
                           bool pcjr, bool fd4, uint8_t version)
{
  static constexpr char MAGIC[] = "FNISA";

  if (size < 0x200)
    RETURN_ERROR_AS_TRUE();
  for (size_t idx = 0; idx < sizeof(MAGIC) - 1; idx++)
    if (rom[PATCH_MAGIC + idx] != (uint8_t) MAGIC[idx])
      RETURN_ERROR_AS_TRUE();

  rom[PATCH_IO_BASE] = ioBase & 0xFF;
  rom[PATCH_IO_BASE + 1] = ioBase >> 8;
  rom[PATCH_FLAGS] = (pcjr ? FLAG_PCJR : 0) | (fd4 ? FLAG_FD4 : 0);
  rom[PATCH_VERSION] = version;

  if (pcjr && romBase >= PCJR_CRC_BASE) {
    uint16_t crc = pcjrCRC(rom, size - 2);
    rom[size - 2] = crc >> 8;
    rom[size - 1] = crc & 0xFF;
  }
  else {
    uint8_t sum = 0;
    for (size_t idx = 0; idx < size - 1; idx++)
      sum += rom[idx];
    rom[size - 1] = -sum;
  }
  RETURN_SUCCESS_AS_FALSE();
}

} // namespace ISAROM

#endif // ISAROM_H
