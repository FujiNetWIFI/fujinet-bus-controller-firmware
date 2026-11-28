// g++ -std=c++20 -o isarom_test tests/isarom_test.cpp
#include "../ISAROM.h"
#include <cstdio>
#include <cstring>

static int failures = 0;

#define CHECK(cond) do {                                        \
    if (!(cond)) {                                              \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
      failures++;                                               \
    }                                                           \
  } while (0)

static constexpr size_t ROM_SIZE = 8192;

static void makeImage(uint8_t *rom)
{
  for (size_t idx = 0; idx < ROM_SIZE; idx++)
    rom[idx] = (uint8_t) (idx * 7 + 3);
  memcpy(rom + ISAROM::PATCH_MAGIC, "FNISA", 5);
}

// The PCjr BIOS's CRC_CHECK (Technical Reference, ROM BIOS listing), step for
// step: 0 over a module that checks.
static uint16_t biosCRC(const uint8_t *data, size_t length)
{
  uint16_t sum = 0xFFFF;
  uint16_t work = 0;

  for (size_t idx = 0; idx < length; idx++) {
    work = (work & 0xFF00) | data[idx];                   // LODSB
    sum ^= (uint16_t) (work & 0xFF) << 8;                 // XOR DH,AL
    work = (work & 0xFF00) | (sum >> 8);                  // MOV AL,DH
    work = (uint16_t) ((work << 4) | (work >> 12));       // ROL AX,4
    sum ^= work;                                          // XOR DX,AX
    work = (uint16_t) ((work << 1) | (work >> 15));       // ROL AX,1
    sum = (uint16_t) ((sum << 8) | (sum >> 8));           // XCHG DH,DL
    sum ^= work;                                          // XOR DX,AX
    work = (uint16_t) ((work >> 4) | (work << 12));       // ROR AX,4
    work &= 0xFFE0;                                       // AND AL,0E0H
    sum ^= work;                                          // XOR DX,AX
    work = (uint16_t) ((work >> 1) | (work << 15));       // ROR AX,1
    sum ^= (uint16_t) (work & 0xFF) << 8;                 // XOR DH,AL
  }
  return sum;
}

static uint8_t byteSum(const uint8_t *rom)
{
  uint8_t sum = 0;
  for (size_t idx = 0; idx < ROM_SIZE; idx++)
    sum += rom[idx];
  return sum;
}

static void testPC(void)
{
  uint8_t rom[ROM_SIZE];
  makeImage(rom);
  CHECK(ISAROM::patch(rom, ROM_SIZE, 0x2A0, 0xD8000, false, true, 1).is_success());
  CHECK(rom[ISAROM::PATCH_IO_BASE] == 0xA0);
  CHECK(rom[ISAROM::PATCH_IO_BASE + 1] == 0x02);
  CHECK(rom[ISAROM::PATCH_FLAGS] == ISAROM::FLAG_FD4);
  CHECK(rom[ISAROM::PATCH_VERSION] == 1);
  CHECK(byteSum(rom) == 0);
}

static void testPCjrBelowD000(void)
{
  uint8_t rom[ROM_SIZE];
  makeImage(rom);
  CHECK(ISAROM::patch(rom, ROM_SIZE, 0x2C0, 0xCC000, true, false, 1).is_success());
  CHECK(rom[ISAROM::PATCH_FLAGS] == ISAROM::FLAG_PCJR);
  CHECK(byteSum(rom) == 0);
}

static void testPCjrCartridgeCRC(void)
{
  uint8_t rom[ROM_SIZE];
  makeImage(rom);
  CHECK(ISAROM::patch(rom, ROM_SIZE, 0x2C0, 0xD0000, true, false, 1).is_success());
  CHECK(ISAROM::pcjrCRC(rom, ROM_SIZE) == 0);
  CHECK(biosCRC(rom, ROM_SIZE) == 0);
  rom[0x100] ^= 0x01;
  CHECK(biosCRC(rom, ROM_SIZE) != 0);
}

static void testNoTable(void)
{
  uint8_t rom[ROM_SIZE];
  uint8_t copy[ROM_SIZE];
  makeImage(rom);
  rom[ISAROM::PATCH_MAGIC] = 'X';
  memcpy(copy, rom, ROM_SIZE);
  CHECK(ISAROM::patch(rom, ROM_SIZE, 0x2C0, 0xCC000, false, false, 1).is_error());
  CHECK(memcmp(rom, copy, ROM_SIZE) == 0);
}

int main(void)
{
  testPC();
  testPCjrBelowD000();
  testPCjrCartridgeCRC();
  testNoTable();
  if (failures) {
    printf("%d failure(s)\n", failures);
    return 1;
  }
  printf("all checks passed\n");
  return 0;
}
