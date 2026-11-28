#include "IsaCard.h"
#include "isa_proto_260402.pio.h"

#include <pico/stdlib.h>
#include <hardware/pio.h>
#include <hardware/sync.h>
#include <hardware/structs/sio.h>

// The option ROM's patch table (see fujinet-msdos option-rom/README.md).
static constexpr size_t PATCH_MAGIC = 0x10;
static constexpr size_t PATCH_IO_BASE = 0x15;
static constexpr size_t PATCH_FLAGS = 0x17;
static constexpr size_t PATCH_VERSION = 0x18;
static constexpr uint8_t PATCH_FLAG_PCJR = 0x01;
static constexpr uint8_t PATCH_FLAG_FD4 = 0x02;
static constexpr uint8_t CARD_VERSION = 1;

// Jumper choices, none fitted first.
static constexpr uint16_t IO_BASES[] = { 0x2C0, 0x2A0, 0x280, 0x300 };
static constexpr uint32_t ROM_BASES[] = { 0xCC000, 0xC8000, 0xD0000, 0xD8000 };

// From D0000h up a PCjr wants the cartridge CRC instead of the checksum.
static constexpr uint32_t PCJR_CRC_BASE = 0xD0000;

static constexpr uint16_t IO_DECODE = 0x3FF;        // A0-A9, as PC cards decode

volatile bool IsaCard::_boot = false;

void IsaCard::init(uint8_t *rom, size_t romSize)
{
  _rom = rom;
  _romSize = romSize;
  readJumpers();
  _pcjr = clockStopped();
  patchRom();
  setupPio();

  // RESET DRV comes at power-on and from a reset button, never from
  // Ctrl-Alt-Del, which is what leaves BOOT set for a warm reboot.
  gpio_init(RESET_PIN);
  gpio_set_dir(RESET_PIN, GPIO_IN);
  gpio_set_irq_enabled_with_callback(RESET_PIN, GPIO_IRQ_EDGE_RISE, true, resetDrive);
}

void IsaCard::resetDrive(uint gpio, uint32_t events)
{
  (void) gpio;
  (void) events;
  _boot = false;
}

bool IsaCard::takeDropRequest()
{
  if (!_dropRequest)
    return false;
  _dropRequest = false;
  return true;
}

void IsaCard::readJumpers()
{
  static constexpr uint pins[] = { JUMPER_IO0, JUMPER_IO1, JUMPER_ROM0, JUMPER_ROM1,
                                   JUMPER_FD4 };
  bool fitted[5];

  for (uint idx = 0; idx < 5; idx++) {
    gpio_init(pins[idx]);
    gpio_set_dir(pins[idx], GPIO_IN);
    gpio_pull_up(pins[idx]);
  }
  sleep_us(100);
  for (uint idx = 0; idx < 5; idx++)
    fitted[idx] = !gpio_get(pins[idx]);

  _ioBase = IO_BASES[fitted[0] | fitted[1] << 1];
  _romBase = ROM_BASES[fitted[2] | fitted[3] << 1];
  _fd4 = fitted[4];
  return;
}

// A PC's bus clock always runs; the PCjr adapter holds CLK low instead, so
// the pin that is AEN on a PC can carry /CARD SLCTD.
bool IsaCard::clockStopped()
{
  gpio_init(CLK_PIN);
  gpio_set_dir(CLK_PIN, GPIO_IN);
  bool level = gpio_get(CLK_PIN);
  absolute_time_t until = make_timeout_time_ms(1);

  while (!time_reached(until))
    if (gpio_get(CLK_PIN) != level)
      return false;
  return true;
}

// The CRC a PCjr checks a cartridge with: x^16 + x^12 + x^5 + 1 from FFFFh,
// over the whole module including the CRC, which must come out zero.
static uint16_t pcjrCrc(const uint8_t *data, size_t length)
{
  uint16_t crc = 0xFFFF;

  for (size_t idx = 0; idx < length; idx++) {
    crc ^= (uint16_t) data[idx] << 8;
    for (int bit = 0; bit < 8; bit++)
      crc = crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

void IsaCard::patchRom()
{
  static constexpr char MAGIC[] = "FNISA";

  if (_romSize < 0x200)
    return;
  for (size_t idx = 0; idx < sizeof(MAGIC) - 1; idx++)
    if (_rom[PATCH_MAGIC + idx] != (uint8_t) MAGIC[idx])
      return;

  _rom[PATCH_IO_BASE] = _ioBase & 0xFF;
  _rom[PATCH_IO_BASE + 1] = _ioBase >> 8;
  _rom[PATCH_FLAGS] = (_pcjr ? PATCH_FLAG_PCJR : 0) | (_fd4 ? PATCH_FLAG_FD4 : 0);
  _rom[PATCH_VERSION] = CARD_VERSION;

  if (_pcjr && _romBase >= PCJR_CRC_BASE) {
    uint16_t crc = pcjrCrc(_rom, _romSize - 2);
    _rom[_romSize - 2] = crc >> 8;
    _rom[_romSize - 1] = crc & 0xFF;
  }
  else {
    uint8_t sum = 0;
    for (size_t idx = 0; idx < _romSize - 1; idx++)
      sum += _rom[idx];
    _rom[_romSize - 1] = -sum;
  }
  return;
}

// The cycle machine first: it needs GPIO base 16 and so takes the highest
// free PIO; the sampler then gets the one below it, which its "irq next"
// relies on.
void IsaCard::setupPio()
{
  uint selectPin = _pcjr ? AEN_PIN : SPARE_PIN;
  pin_range_t cyclePins[] = {
    { D0_PIN, DATA_WIDTH, GPIO_IN },
    { MEMR_PIN, 4, GPIO_IN        },
    { selectPin, 1, GPIO_IN       },
    {},
  };
  sm_setup_t cycle {};
  sm_setup_t sample {};

  for (uint pin = A0_PIN; pin <= RESET_PIN; pin++) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_disable_pulls(pin);
  }

  isa_cycle_init_setup(&cycle, selectPin);
  cycle.pins = cyclePins;
  setup_state_machine(&_cycle, &cycle);
  // Asserting the select drives it low: open drain against the PCjr's pull-up.
  pio_sm_set_pins_with_mask64(_cycle.pio, _cycle.sm, 0, 1ull << selectPin);

  isa_sample_init_setup(&sample);
  setup_state_machine(&_sample, &sample);
  return;
}

uint8_t __attribute__((section(".time_critical.isacard_status"))) IsaCard::status() const
{
  uint32_t fifo = sio_hw->fifo_st;

  return (fifo & SIO_FIFO_ST_VLD_BITS ? ST_AVAIL : 0)
    | (_pcjr ? ST_PCJR : 0)
    | (_boot ? ST_BOOT : 0)
    | (_link ? ST_LINK : 0)
    | (fifo & SIO_FIFO_ST_RDY_BITS ? ST_TXRDY : 0);
}

void __attribute__((section(".time_critical.isacard_control"))) IsaCard::control(uint8_t command)
{
  switch (command) {
  case CTL_BOOT_SET:
    _boot = true;
    break;
  case CTL_BOOT_CLEAR:
    _boot = false;
    break;
  case CTL_DROP_RX:
    while (sio_hw->fifo_st & SIO_FIFO_ST_VLD_BITS)
      (void) sio_hw->fifo_rd;
    _dropRequest = true;
    break;
  default:
    break;
  }
  return;
}

// Every read cycle gets an answer, ours or not, before the cycle machine
// moves on; writes get none.
void __attribute__((section(".time_critical.isacard_run"))) IsaCard::run()
{
  io_ro_32 *rxf = &_sample.pio->rxf[_sample.sm];
  io_ro_32 *fstat = &_sample.pio->fstat;
  const uint32_t empty = 1u << (PIO_FSTAT_RXEMPTY_LSB + _sample.sm);
  io_wo_32 *txf = &_cycle.pio->txf[_cycle.sm];
  const uint8_t *rom = _rom;
  const uint32_t romBase = _romBase;
  const uint32_t romSize = _romSize;
  const uint16_t ioBase = _ioBase;
  const bool pcjr = _pcjr;
  BusSignals bus;

  while (true) {
    while (*fstat & empty)
      ;
    bus.combined = *rxf;
    // AEN high is a DMA cycle, for some other card.
    bool dma = !pcjr && (sio_hw->gpio_hi_in & (1u << (AEN_PIN - 32)));

    if (!bus.memr) {
      uint32_t offset = bus.addr - romBase;
      *txf = (!dma && offset < romSize) ? ANSWER_DRIVE | rom[offset] : 0;
    }
    else if (!bus.ior) {
      uint16_t port = (bus.addr & IO_DECODE) - ioBase;
      if (dma || port > 1)
        *txf = 0;
      else if (port == 0)
        *txf = ANSWER_DRIVE
          | (sio_hw->fifo_st & SIO_FIFO_ST_VLD_BITS ? sio_hw->fifo_rd & 0xFF : 0);
      else
        *txf = ANSWER_DRIVE | status();
    }
    else if (!bus.iow && !dma) {
      uint16_t port = (bus.addr & IO_DECODE) - ioBase;
      if (port == 0)
        sio_hw->fifo_wr = bus.combined;
      else if (port == 1)
        control(bus.data);
    }
  }
}
