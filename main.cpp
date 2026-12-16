#include "setup_sm.h"
#include "board_defs.h"
#include "UserROM.h"
#include "RingBuffer.h"
#include "Mapper.h"
#include "Subslot.h"
#include "BoardDiskController.h"
#include "FujiBusPacket.h"
#include "fujiDeviceID.h"
#include "fujiCommandID.h"
#ifdef BOARD_isa_proto_260402
#define ISA_BOARD
#include "ISACard.h"
#endif // BOARD_isa_proto_260402
#include <cstddef>
#include <cstdint>

#define VERBOSE_DEBUG 0

#ifdef USE_STDIO
#include <stdio.h>
#define DEBUG_PRINTF printf
#else
#pragma GCC poison printf putchar getchar
#endif // USE_STDIO

#include <array>
#include <string.h>
#include <pico/stdlib.h>
#include <pico/multicore.h>
#include <hardware/pio.h>
#include <hardware/irq.h>
#include <hardware/watchdog.h>
#include <hardware/clocks.h>
#include <hardware/vreg.h>
#include <tusb.h>

#include <string>

#ifdef RW_PIN
#define IO_TOP     (IO_BASE + 2)
#else
#define IO_TOP     (IO_BASE + 4)
#endif

#define IO_FLAG_USERROM_READY    0x40
#define IO_FLAG_ROM_MODE_CMD     0b00000100
#define IO_FLAG_USERROM_ENABLE   0b00000001
#define IO_FLAG_AUTOSTART_ENABLE 0b00000010
#define IO_FLAG_ROM_BANK_CMD     0b10000000
#define IO_MASK_ROM_BANK         0b00001111

#define DEFAULT_ROM disk_rom

#if defined(BOARD_coco_proto_260402) || defined(BOARD_picorom_coco)
#define COCO_BOARD
// CTS also covers $8000-$BFFF in the CoCo 3's 32K external ROM mode; $FF00 up
// is I/O whichever mode. Constants: the read path cannot afford loads.
#define IS_ROM_READ(b) \
  (!Mapper::isWrite(b) && 0x8000 <= (b).addr && (b).addr < BUS_ROM_TOP)
#endif

#ifdef IO_FLAG_NOTIFY
#define IO_CMD_NOTIFY_CLEAR 0x10
#define IO_CMD_NOTIFY_SET   0x11
// Latched when the host raises RTS. SET lets the CoCo probe for the flag.
volatile uint8_t notify_flag = 0;
#define NOTIFY_STATUS notify_flag
#else
#define NOTIFY_STATUS 0
#endif

#define USE_IRQ 0

#define PSM_WAITSEL 0
#define PSM_READ    1
#if !defined(BOARD_picorom_coco) && !defined(BOARD_picorom_msx) && !defined(BOARD_msxrp2350)
#define PSM_SENDBUS 2
#define PSM_BUS     PSM_SENDBUS
#else
#define PSM_BUS     PSM_WAITSEL
#endif

pio_sm_t state_machine[3];
#define pio_get_fifo(n) pio_sm_get_blocking(state_machine[n].pio, state_machine[n].sm)
#define pio_put_fifo(n, d) pio_sm_put(state_machine[n].pio, state_machine[n].sm, d)
#define pio_fifo_empty(n) pio_sm_is_rx_fifo_empty(state_machine[n].pio, state_machine[n].sm)

#define POW2_CEIL(x_) ({      \
    unsigned int x = x_; \
    x -= 1;              \
    x = x | (x >> 1);    \
    x = x | (x >> 2);    \
    x = x | (x >> 4);    \
    x = x | (x >> 8);    \
    x = x | (x >>16);    \
    x + 1; })

#define RING_SIZE 1024
// Replies share this ring with IO_PUTC bytes so a reply can't be sent in the
// middle of a partly drained frame.
RingBuffer<RING_SIZE> ring_tx;
// Drops the byte if the ring is full: core1 can't be stalled, and waiting
// here would starve the watchdog.
#define check_tx() ({ \
      if (multicore_fifo_rvalid()) {                    \
        bus.combined = multicore_fifo_pop_blocking();   \
        ring_tx.put(bus.data);                          \
      }                                                 \
    })

UserROM user_rom;
Mapper mapper;
#ifdef RD_PIN
Subslot subslot;
#endif // RD_PIN
BoardDiskController disk_controller;

#ifdef HAS_DISK_CONTROLLER
// Otherwise the compiler recomputes the value on every pass of a loop.
#define KEEP_IN_REGISTER(v) __asm__ volatile("" : "+r" (v))

// Out of line: inlined, run() costs the bus loops their registers.
static void __noinline __time_critical_func(disk_service)(void)
{
  io_ro_32 *fstat = &state_machine[PSM_BUS].pio->fstat;
  uint32_t empty = 1u << (PIO_FSTAT_RXEMPTY_LSB + state_machine[PSM_BUS].sm);


  KEEP_IN_REGISTER(fstat);
  KEEP_IN_REGISTER(empty);
  disk_controller.run([=] { return *fstat & empty; });
  return;
}

#define disk_run() do { if (disk_controller.busy()) disk_service(); } while (0)

#define BUS_READ (1u << RW_PIN)

// The serial port's reads, and the SDC probe's. Through event() the reply is
// late; inlined, they cost the bus loop its registers.
static bool __noinline __time_critical_func(serial_read)(uint32_t event, io_wo_32 *txf)
{
  event &= BUS_READ | 0xFFFF;
  if (event == (BUS_READ | (IO_BASE + IO_GETC)))
    *txf = sio_hw->fifo_rd;
  else if (event == (BUS_READ | (IO_BASE + IO_STATUS)))
    *txf = (sio_hw->fifo_st & SIO_FIFO_ST_VLD_BITS ? IO_FLAG_AVAIL : 0x00)
      | (user_rom.isClosed() ? IO_FLAG_USERROM_READY : 0x00)
      | NOTIFY_STATUS;
  else if (event == (BUS_READ | SDCProbe::FLASH_CONTROL))
    *txf = disk_controller.probe.controlRead();
  else
    return false;
  return true;
}

#define EVENT_FUNC __attribute__((noinline, section(".time_critical.event")))
#define NEXT_EVENT return
#else
#define disk_run() do {} while (0)
#define NEXT_EVENT continue
#endif

#ifdef COCO_BOARD
// Reads served since the cart was switched on. A BASIC signature probe reads
// a handful; real execution reads thousands.
volatile uint32_t served_reads = 0;

// Inlined, the bank switch costs the read path its registers.
static void __noinline __not_in_flash_func(cart_remap)(BusSignals bus)
{
  mapper.remap(bus);
  return;
}
#endif

#ifdef BOARD_coco_proto_260402
// Power-on-like Program Pak boot: on user-ROM enable we point rom_ptr at the
// .CCC (so $C000 != "DK" and the reset routine can't start the disk ROM), pulse
// RESET_PIN low for a clean hardware reset, then toggle CART_PIN at ~60Hz like
// a real Program Pak's CART line so the reset routine autostarts the cartridge.
volatile bool reset_active = false;          // RESET asserted, pending release
volatile uint32_t reset_assert_ms = 0;       // when core 0 asserted RESET
volatile bool cart_toggle_active = false;    // core 0 toggles CART_PIN at ~60Hz
volatile uint32_t cart_toggle_start_ms = 0;  // when the CART toggle started
#define RESET_PULSE_MS 50                   // hold RESET low this long
#define CART_TOGGLE_MS 1500                 // toggle CART at most this long after autostart
#endif // BOARD_coco_proto_260402

#define SERIAL_BEGIN_DELAY 100
#define DW_IDLE_MS 20

#ifndef USE_STDIO
#include <stdarg.h>
#include <stdio.h>
#include "tusb.h"

#define DEBUG_PRINTF tusb_printf

void tusb_printf(const char *format, ...)
{
  char buf[256];
  va_list args;


  va_start(args, format);
  int len = vsnprintf(buf, sizeof(buf), format, args);
  va_end(args);

  if (len) {
    tud_cdc_write(buf, (uint32_t)len);
    tud_cdc_write_flush();
    while (tud_cdc_write_available() < CFG_TUD_CDC_TX_BUFSIZE)
      tud_task();
  }

  return;
}
#endif // ! USE_STDIO

#if USE_IRQ
bool selected = 0;

void __isr pio_irq_handler()
{
  if (pio_interrupt_get(pio0, 0)) {
    selected = 1;
    // Clear the PIO IRQ flag
    pio_interrupt_clear(pio0, 0);
  }
}
#endif

#ifndef ISA_BOARD
void setup_pio_irq_logic()
{
  pio_sm_config conf;
  uint offset;


  // Init all GPIO pins to inputs with no pulls
  for (uint pin = 0; pin < NUM_BANK0_GPIOS; pin++) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_disable_pulls(pin);
  }

  // Setup state machine that checks when we are selected
  {
    sm_setup_t waitsel_setup {};
    waitsel_init_setup(&waitsel_setup);
    setup_state_machine(&state_machine[PSM_WAITSEL], &waitsel_setup);
  }

#ifdef PSM_SENDBUS
  // Setup state machine that sends addr/data bus signals
  {
    sm_setup_t send_bus_setup {};
    send_bus_init_setup(&send_bus_setup);
    setup_state_machine(&state_machine[PSM_SENDBUS], &send_bus_setup);
  }
#endif // PSM_SENDBUS

  // Setup state machine that handles CPU read by putting byte on bus
  {
    sm_setup_t read_setup {};
    read_init_setup(&read_setup);
    setup_state_machine(&state_machine[PSM_READ], &read_setup);
  }
  disk_controller.setReadMachine(state_machine[PSM_READ].pio, state_machine[PSM_READ].sm);

#ifdef BOARD_coco_proto_260402
  // FIXME - doesn't belong here
  gpio_pull_up(IGNORE_PIN); // unused middle pin needs to be inverted to avoid false zero

  // Park CART_PIN high (deasserted) at boot; the autostart toggle drives it.
  gpio_init(CART_PIN);
  gpio_set_dir(CART_PIN, GPIO_OUT);
  gpio_put(CART_PIN, 1);

  // RESET_PIN is open-drain: latch 0 so driving it OUT asserts RESET low, and
  // start as input (released - the CoCo's pull-up holds RESET high).
  gpio_init(RESET_PIN);
  gpio_put(RESET_PIN, 0);
  gpio_set_dir(RESET_PIN, GPIO_IN);
#endif

  disk_controller.init();

#if USE_IRQ
  pio_set_irq0_source_enabled(pio0, pis_interrupt0, true);
  irq_set_exclusive_handler(PIO0_IRQ_0, pio_irq_handler);
  irq_set_enabled(PIO0_IRQ_0, true);
#endif

  return;
}

void __time_critical_func(romulan)(void)
{
  BusSignals bus;
  uint32_t rom_size = POW2_CEIL(sizeof(DEFAULT_ROM));
  uint8_t *rom_ptr = DEFAULT_ROM;
  uint32_t last_bus_state = -1;


  setup_pio_irq_logic();

#ifdef HAS_DISK_CONTROLLER
  // One bus event, out of line so that the loop below keeps its registers.
  auto event = [&](BusSignals bus) EVENT_FUNC -> void {
#else
  while (true) {
    bus.combined = pio_get_fifo(PSM_BUS);
#endif
#if !defined(BOARD_picorom_coco) && !defined(BOARD_coco_proto_260402)
    if (bus.combined == last_bus_state)
      NEXT_EVENT;
#endif

#if 0
    DEBUG_PRINTF("ADDR:%04x DATA:%02x CTS:%d SCS:%d RW:%d UN:%d COMBINED:0x%08x\r\n",
                 bus.addr, bus.data, 0, bus.scs, bus.rw, bus.unused, bus.combined);
#endif

#ifdef RD_PIN
    if (subslot.isRegister(bus)) {
      if (Mapper::isWrite(bus))
        subslot.writeRegister(bus.data);
      else
        pio_put_fifo(PSM_READ, subslot.readRegister());
      last_bus_state = bus.combined;
      continue;
    }
    if (!subslot.isSelected(bus)) {
      last_bus_state = bus.combined;
      continue;
    }
#endif // RD_PIN

    if (!user_rom.isActive() && rom_ptr != DEFAULT_ROM)
      rom_ptr = DEFAULT_ROM;

#ifdef COCO_BOARD
    // Once the cart is on, only its reads and bank writes concern us, and the
    // read path has no time for the checks below.
    if (user_rom.isActive()) {
      if (IS_ROM_READ(bus)) {
        bus.data = rom_ptr[mapper.calculateOffset(bus, user_rom)];
        pio_put_fifo(PSM_READ, bus.data);
        served_reads = served_reads + 1;
      }
      else if (mapper.isRemap(bus))
        cart_remap(bus);
      last_bus_state = bus.combined;
      NEXT_EVENT;
    }
    // The bus loop answers the controller's reads.
    if (disk_controller.isSelected(bus) && Mapper::isWrite(bus))
      disk_controller.write(bus.addr, bus.data);
    // A ROM must not drive the bus while the CPU is writing.
    if (Mapper::isWrite(bus) && !(IO_BASE <= bus.addr && bus.addr < IO_TOP)) {
      last_bus_state = bus.combined;
      disk_run();
      NEXT_EVENT;
    }
#endif

    if (!user_rom.isActive() && IO_BASE <= bus.addr && bus.addr < IO_TOP) {
      unsigned io_reg = (bus.addr - IO_BASE) & 0x3;
#ifdef RW_PIN
      if (!bus.rw)
        io_reg |= 2;
#endif // RW_PIN

      switch (io_reg) {
      case IO_GETC: // Read byte
        pio_put_fifo(PSM_READ, sio_hw->fifo_rd);
        break;
      case IO_STATUS: // Read status reg
        pio_put_fifo(PSM_READ,
                     (sio_hw->fifo_st & SIO_FIFO_ST_VLD_BITS ? IO_FLAG_AVAIL : 0x00)
                     | (user_rom.isClosed() ? IO_FLAG_USERROM_READY : 0x00)
                     | NOTIFY_STATUS
                     );
        break;
      case IO_PUTC: // Write byte
        sio_hw->fifo_wr = bus.combined;
        for (unsigned count = disk_controller.probe.dataWrite(bus.data); count; count--)
          sio_hw->fifo_wr = 0;
        break;

      case IO_CONTROL: // Write control reg
        // Command to enable/disable user ROM, or enable/disable ROM autostart
        if (bus.data & IO_FLAG_ROM_MODE_CMD) {
          // Enable/disable user ROM
          if (bus.data & IO_FLAG_USERROM_ENABLE) {
            user_rom.activate();
            mapper.setWrap(user_rom.wrapOffset());
            mapper.activate();
            rom_ptr = user_rom.activeBase;
#ifdef COCO_BOARD
            served_reads = 0;
#endif
            if (bus.data & IO_FLAG_AUTOSTART_ENABLE) {
#ifdef BOARD_coco_proto_260402
              // Enable auto start (CoCo)
              // Start the ~60Hz CART toggle and pulse RESET low;
              // the CoCo comes out of a clean hardware reset and its own reset
              // routine autostarts the cartridge.
              cart_toggle_active = true;
              cart_toggle_start_ms = to_ms_since_boot(get_absolute_time());
              gpio_put(RESET_PIN, 0);
              gpio_set_dir(RESET_PIN, GPIO_OUT);   // assert RESET low
              reset_active = true;
              reset_assert_ms = to_ms_since_boot(get_absolute_time());
#endif // BOARD_coco_proto_260402
            }
          }
          else {
            user_rom.deactivate();
            rom_ptr = DEFAULT_ROM;
          }
        }
        else if (bus.data & IO_FLAG_ROM_BANK_CMD) {
          user_rom.selectSegment(bus.data);
          mapper.setWrap(user_rom.wrapOffset());
          rom_ptr = user_rom.activeBase;
        }
#ifdef IO_FLAG_NOTIFY
        else if (bus.data == IO_CMD_NOTIFY_CLEAR)
          notify_flag = 0;
        else if (bus.data == IO_CMD_NOTIFY_SET)
          notify_flag = IO_FLAG_NOTIFY;
#endif
        break;
      }
    }
#ifdef RD_PIN
    else if (user_rom.isActive() && mapper.isRemap(bus)) {
      mapper.remap(bus);
    }
#endif
    else if (mapper.isMapped(bus, user_rom) && disk_controller.romSelected()) {
      unsigned rom_offset;


#ifndef RD_PIN
      // No banking hardware: serve directly to keep the response path short
      rom_offset = bus.addr - BUS_ROM_BASE;
      bus.data = rom_ptr[rom_offset];
      pio_put_fifo(PSM_READ, bus.data);
#else
      rom_offset = mapper.calculateOffset(bus, user_rom);
      bus.data = rom_ptr[rom_offset];
      pio_put_fifo(PSM_READ, bus.data);
#endif // RD_PIN
      disk_controller.afterRomRead();
    }

    last_bus_state = bus.combined;
    disk_run();
#ifdef HAS_DISK_CONTROLLER
  };

  // Register and disk ROM reads are answered here: at 1.78MHz a register
  // reply has nothing to spare, and code running from the ROM reads on
  // every cycle. Leaving the loop would make the next reply late.
  PIO pio = state_machine[PSM_BUS].pio;
  io_ro_32 *rxf = &pio->rxf[state_machine[PSM_BUS].sm];
  const uint32_t empty =
    1u << (PIO_FSTAT_RXEMPTY_LSB + state_machine[PSM_BUS].sm);
  io_wo_32 *txf =
    &state_machine[PSM_READ].pio->txf[state_machine[PSM_READ].sm];
  // Indexed by the bus address itself.
  const uint8_t *rom = (const uint8_t *) ((uintptr_t) DEFAULT_ROM - BUS_ROM_BASE);

  KEEP_IN_REGISTER(rxf);
  KEEP_IN_REGISTER(txf);
  KEEP_IN_REGISTER(rom);

  while (true) {
    while (pio->fstat & empty)
      ;
    bus.combined = *rxf;
    if (user_rom.isActive()) {
      // The cart's own reads can't afford the call either.
      if (IS_ROM_READ(bus)) {
        *txf = rom_ptr[mapper.calculateOffset(bus, user_rom)];
        served_reads = served_reads + 1;
        continue;
      }
    }
    else {
      if (disk_controller.isRegisterRead(bus)) {
        *txf = disk_controller.peek(bus.addr);
        disk_controller.afterRead(bus.addr);
        disk_run();
        continue;
      }
      if (!Mapper::isWrite(bus)
          && (uint16_t) (bus.addr - BUS_ROM_BASE) < BUS_ROM_TOP - BUS_ROM_BASE
          && disk_controller.romSelected()) {
        *txf = rom[bus.addr];
        disk_controller.afterRomRead();
        disk_run();
        continue;
      }
      if (serial_read(bus.combined, txf))
        continue;
    }
    event(bus);
  }
#else
  }
#endif

  return;
}

#else // ISA_BOARD
ISACard isa_card;

static void isa_core1(void)
{
  isa_card.run();
}
#endif // ISA_BOARD

void tx_drain(void)
{
  if (ring_tx.isEmpty())
    return;

#ifdef USE_STDIO
  putchar(ring_tx.peek());
  ring_tx.consume(1);
#else
  unsigned contig = ring_tx.contiguous();

  while (tud_cdc_write_available() < 1)
    tud_task();

  uint32_t room = tud_cdc_write_available();
  uint32_t to_write = (contig < room) ? contig : room;
  uint32_t written = tud_cdc_write(ring_tx.readPtr(), to_write);
  tud_cdc_write_flush();
  ring_tx.consume(written);
#endif // USE_STDIO
}

// Waits for room rather than dropping: a truncated reply desyncs the link.
void tx_enqueue(const uint8_t *data, size_t length)
{
  while (length--) {
    while (ring_tx.put(*data).is_error()) {
      tx_drain();
      tud_task();
    }
    data++;
  }
}

void sendReplyPacket(fujiDeviceID_t source, bool ack, void *data, size_t length)
{
  FujiBusPacket packet(source, ack ? CMD::FUJI_ACK : CMD::FUJI_NAK,
                       ack ? std::string(static_cast<const char*>(data), length) : "");
  ByteBuffer encoded = packet.serialize();
#if VERBOSE_DEBUG
  DEBUG_PRINTF("Sending reply: dev:%02x cmd:%02x len:%04x\n",
               packet.device(), packet.command(), encoded.size());
#endif // VERBOSE_DEBUG
  tx_enqueue(encoded.data(), encoded.size());
#if VERBOSE_DEBUG
  DEBUG_PRINTF("Sent\n");
#endif // VERBOSE_DEBUG
  return;
}

static void link_send(const uint8_t *data, size_t length)
{
  while (length) {
    uint32_t written = tud_cdc_write(data, (uint32_t) length);
    tud_cdc_write_flush();
    data += written;
    length -= written;
    if (length)
      tud_task();
  }
}

bool process_command(ByteBuffer &buffer)
{
  auto packet = FujiBusPacket::fromSerialized(buffer);


  if (!packet) {
#if VERBOSE_DEBUG
    DEBUG_PRINTF("Failed to decode packet\n");
#endif // VERBOSE_DEBUG
    return false;
  }

  switch (packet->command()) {
  case CMD::DBC_SEGMENT_OPEN:
    if (packet->paramCount() < 1)
      sendReplyPacket(packet->device(), false, nullptr, 0);
    else {
      user_rom.open(packet->param(0));

      fujiROMType_t type = ROM_TYPE_UNKNOWN;
      if (packet->paramCount() > 1)
        type = (fujiROMType_t) packet->param(1);
      mapper.setROMType(type);

      sendReplyPacket(packet->device(), true, nullptr, 0);
#if VERBOSE_DEBUG
      DEBUG_PRINTF("Opening RAM at 0x%04x\n", offset);
#endif // VERBOSE_DEBUG
    }
    break;

  case CMD::DBC_SEGMENT_WRITE:
    if (!packet->data().has_value())
      sendReplyPacket(packet->device(), false, nullptr, 0);
    else
      sendReplyPacket(packet->device(), user_rom.write(packet->data().value()).is_success(),
                      nullptr, 0);
    break;

  case CMD::DBC_SEGMENT_CLOSE:
    {
      size_t size = user_rom.close();
      if (size > 0)
        mapper.setROMSize(size);
      sendReplyPacket(packet->device(), size > 0, nullptr, 0);
#if VERBOSE_DEBUG
      DEBUG_PRINTF("Closing RAM %d\n", user_rom.closed);
#endif // VERBOSE_DEBUG
    }
    break;

  case CMD::DBC_MAPPER_SET_INFO:
    if (!packet->data().has_value())
      mapper.resetWindows();
    else {
      fujiROMType_t rtype = static_cast<fujiROMType_t>(packet->data().value()[0]);
      mapper.setROMType(rtype);
    }
    sendReplyPacket(packet->device(), true, nullptr, 0);
    break;

  case CMD::DBC_MAPPER_ADD_WINDOW:
    if (packet->paramCount() < 4
        || mapper.addWindow({
            .reg_base = packet->param(0),
            .reg_top = packet->param(1),
            .window_base = packet->param(2),
            .window_top = packet->param(3),
          }).is_error())
      sendReplyPacket(packet->device(), false, nullptr, 0);
    else
      sendReplyPacket(packet->device(), true, nullptr, 0);
    break;

  case CMD::DBC_MAPPER_ADD_MIRROR:
    if (packet->paramCount() < 3
        || mapper.addMirror({
            .mirror_base = packet->param(0),
            .mirror_top = packet->param(1),
            .source = packet->param(2),
          }).is_error())
      sendReplyPacket(packet->device(), false, nullptr, 0);
    else
      sendReplyPacket(packet->device(), true, nullptr, 0);
    break;

  case CMD::FUJI_RESET:
    user_rom.reset();
    sendReplyPacket(packet->device(), true, nullptr, 0);
    break;

  default:
    sendReplyPacket(packet->device(), false, nullptr, 0);
    break;
  }

  return true;
}

#if defined(IO_FLAG_NOTIFY) && !defined(USE_STDIO)
void tud_cdc_line_state_cb(uint8_t /*itf*/, bool /*dtr*/, bool rts)
{
  static bool was_rts = false;


  if (rts && !was_rts)
    notify_flag = IO_FLAG_NOTIFY;
  was_rts = rts;
  return;
}
#endif

int main()
{
  BusSignals bus;
  int input;
  unsigned int count = 0;
  RingBuffer<RING_SIZE> ring_rx;
  uint32_t last_cc_seen = 0, last_ring_sent = 0, now, loop_begin;
  bool our_command = false, serial_ready = false;
  ByteBuffer command_buf;
  uint8_t link_out[disk_controller.link.MAX_SEND];
  uint32_t last_dw_seen = 0;


#if defined(BOARD_coco_proto_260402) || defined(ISA_BOARD)
  // Needed to answer the bus in time (a 2MHz CoCo cart, ISA with no wait
  // states). Voltage must come up first and
  // settle; the clock alone leaves the chip unstable. Non-panicking form so a
  // failed request cannot hang before USB is up.
  vreg_set_voltage(VREG_VOLTAGE_1_20);
  sleep_ms(10);
  if (!set_sys_clock_khz(300000, false))
    set_sys_clock_khz(250000, true);
#else
  set_sys_clock_khz(250000, true);
#endif

#ifdef LED_PIN
  gpio_init(LED_PIN);
  gpio_set_dir(LED_PIN, GPIO_OUT);
#endif // LED_PIN

#ifdef ISA_BOARD
  isa_card.init(DEFAULT_ROM, sizeof(DEFAULT_ROM));
  multicore_launch_core1(isa_core1);
#else
  multicore_launch_core1(romulan);
#endif // ISA_BOARD

#ifdef USE_STDIO
  stdio_init_all();
  stdio_set_translate_crlf(&stdio_usb, false);

  while (!stdio_usb_connected())
    ;
#else
  tusb_init();
  while (!tud_cdc_connected()) {
    tud_task();
    check_tx();
  }
#endif // USE_STDIO

#if 0
  if (watchdog_caused_reboot())
    printf("Watchdog rebooted!\r\n");
#endif

  watchdog_enable(100, 1);

  loop_begin = to_ms_since_boot(get_absolute_time());
  while (true) {
    watchdog_update();
    now = to_ms_since_boot(get_absolute_time());

    if (!serial_ready && now - loop_begin > SERIAL_BEGIN_DELAY)
      serial_ready = true;

#ifdef BOARD_coco_proto_260402
    // Release RESET once the pulse has elapsed (open-drain: back to input) so
    // the CoCo boots from a clean hardware reset. Unsigned delta is
    // wraparound-safe.
    if (reset_active && now - reset_assert_ms >= RESET_PULSE_MS) {
      gpio_set_dir(RESET_PIN, GPIO_IN);
      reset_active = false;
    }
    // Toggle CART at ~60Hz (period ~16ms) like a Program Pak's CART line so the
    // reset routine's cart-FIRQ check fires and autostarts the .CCC. Stop once
    // the cart is running or the autostart window has passed, and park CART
    // high (deasserted) so leftover CART FIRQs don't disrupt a later
    // CFGLOAD/CONFIG.BIN boot. Unsigned delta is wraparound-safe.
    if (cart_toggle_active) {
      if (served_reads > 256 || now - cart_toggle_start_ms >= CART_TOGGLE_MS) {
        cart_toggle_active = false;
        gpio_put(CART_PIN, 1);
      }
      else
        gpio_put(CART_PIN, (now >> 3) & 1);
    }
#endif // BOARD_coco_proto_260402

    // The link shares the wire with the CoCo's own DriveWire traffic, and
    // the host handles one request at a time: wait for that traffic to stop.
    if (disk_controller.link.active()
        || (ring_tx.isEmpty() && now - last_dw_seen >= DW_IDLE_MS))
      link_send(link_out, disk_controller.link.poll(now, link_out));

    check_tx();

#ifdef ISA_BOARD
    isa_card.service(tud_cdc_connected());
    if (isa_card.takeDropRequest())
      ring_rx.consume(ring_rx.available());
#endif // ISA_BOARD

    if (command_buf.size()) {
      // Did we timeout waiting for final SLIP_END?
      if (now - last_cc_seen > 50) {
#if VERBOSE_DEBUG
        DEBUG_PRINTF("Command timeout %d\r\n", command_buf.size());
#endif // VERBOSE_DEBUG
        for (char c : command_buf)
          ring_rx.put((uint8_t) c);
        command_buf.clear();
      }
    }

    tud_task();
    if (!ring_rx.isFull() || now - last_ring_sent > 10) {
#ifdef LED_PIN
      //gpio_put(LED_PIN, 0);
#endif
      input = tud_cdc_available();
      if (input > 0) {
        unsigned char rc;
        tud_cdc_read(&rc, 1);
        input = rc;
        if (disk_controller.link.active())
          link_send(link_out, disk_controller.link.receive(rc, link_out));
        else if (!command_buf.size() && input != SLIP_END) {
          ring_rx.put(input);
          last_dw_seen = now;
        }
        else {
          // if SLIP_END or already capturing then push to command_buf
          last_cc_seen = to_ms_since_boot(get_absolute_time());

          // Keep track of when last command char was seen so we can timeout
          command_buf.push_back((char) input);

          size_t command_size = command_buf.size();
          if (command_buf.size()) {
            // If second char is not a command for us, send command_buf to RBS
            if (command_size == 2 && input != FUJI_DEVICEID_DBC) {
#if VERBOSE_DEBUG
              DEBUG_PRINTF("Command not us\r\n");
#endif // VERBOSE_DEBUG
              for (char c : command_buf)
                ring_rx.put((uint8_t) c);
              command_buf.clear();
            }
            else if (command_size > 1 && input == SLIP_END) {
              if (!process_command(command_buf)) {
                for (char c : command_buf)
                  ring_rx.put((uint8_t) c);
              }
              command_buf.clear();
            }
          }
        }
      }
    }
    else {
      //printf("RING FULL\r\n");
#ifdef LED_PIN
      //gpio_put(LED_PIN, 1);
#endif
    }

    if (!ring_rx.isEmpty()) {
      bool sent = multicore_fifo_push_timeout_us(ring_rx.peek(), 0);
      if (sent) {
        ring_rx.consume(1);
        last_ring_sent = now;
      }
    }

    if (serial_ready && !ring_tx.isEmpty() && !disk_controller.link.active()) {
      last_dw_seen = now;
      disk_controller.link.forget();
      tx_drain();
    }
  }

  return 0;
}
