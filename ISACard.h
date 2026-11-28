#ifndef ISACARD_H
#define ISACARD_H

// The card on a PC's 8-bit ISA bus or a PCjr's side bus: an option ROM in a
// memory window and two I/O ports, both at jumpered addresses. Port +0 is
// GETC/PUTC on the FujiNet stream, +1 is STATUS/CONTROL. The option ROM
// (fujinet-msdos option-rom/) carries the rest.

#include "setup_sm.h"
#include <cstddef>
#include <cstdint>

class ISACard {
public:
  // core0, before core1 starts: jumpers, PC or PCjr, the ROM patched.
  void init(uint8_t *rom, size_t romSize);

  // core1: the bus. Never returns.
  void run();

  // core0, every pass of its loop.
  void service(bool connected);
  bool takeDropRequest();

  static void resetDrive(uint gpio, uint32_t events);

  static constexpr uint8_t ST_AVAIL = 0x80;
  static constexpr uint8_t ST_PCJR = 0x08;
  static constexpr uint8_t ST_BOOT = 0x04;
  static constexpr uint8_t ST_LINK = 0x02;
  static constexpr uint8_t ST_TXRDY = 0x01;

  static constexpr uint8_t CTL_BOOT_SET = 0x10;
  static constexpr uint8_t CTL_BOOT_CLEAR = 0x20;
  static constexpr uint8_t CTL_DROP_RX = 0x40;

private:
  void readJumpers();
  bool clockStopped();
  bool clockRunning();
  void usePC();
  void patchROM();
  void setupPIO();
  uint8_t status() const;
  void control(uint8_t command);

  uint8_t *_rom = nullptr;
  uint32_t _romSize = 0;
  uint32_t _romBase = 0;
  uint16_t _ioBase = 0;
  volatile bool _pcjr = false;
  bool _fd4 = false;

  pio_sm_t _cycle {};
  pio_sm_t _sample {};

  volatile bool _link = false;
  volatile bool _dropRequest = false;

  static volatile bool _boot;
};

#endif // ISACARD_H
