// g++ -std=c++20 -o cocosdc_test tests/cocosdc_test.cpp
#include "../CoCoSDC.h"
#include <cstdio>
#include <cstdlib>

static int failures = 0;

#define CHECK(cond) do {                                        \
    if (!(cond)) {                                              \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
      failures++;                                               \
    }                                                           \
  } while (0)

struct Bench {
  SectorPort port;
  CoCoSDC sdc { port };

  Bench() { sdc.enable(); }

  static uint8_t pattern(unsigned idx) { return (uint8_t) (idx * 7 + 3); }

  void command(uint8_t code, uint32_t lsn) {
    sdc.write(CoCoSDC::REG_PARAM1, lsn >> 16);
    sdc.write(CoCoSDC::REG_DATA_A, lsn >> 8);
    sdc.write(CoCoSDC::REG_DATA_B, lsn);
    sdc.write(CoCoSDC::REG_COMMAND, code);
  }

  uint8_t status() {
    sdc.poll();
    return sdc.peek(CoCoSDC::REG_STATUS);
  }

  uint8_t read(uint8_t reg) {
    uint8_t value = sdc.peek(reg);

    sdc.afterRead(reg);
    return value;
  }

  void answerRead() {
    for (unsigned idx = 0; idx < CoCoSDC::SECTOR_SIZE; idx++)
      port.data[idx] = pattern(idx);
    port.state = SectorPort::READY;
  }
};

static void testRead()
{
  Bench bench;

  CHECK(bench.status() == 0);
  bench.command(0x81, 0x012345);
  CHECK(bench.port.state == SectorPort::REQUESTED);
  CHECK(bench.port.raw && !bench.port.write);
  CHECK(bench.port.drive == 1 && bench.port.lsn == 0x012345);
  CHECK(bench.status() == CoCoSDC::ST_BUSY);

  bench.answerRead();
  CHECK(bench.status() == (CoCoSDC::ST_BUSY | CoCoSDC::ST_READY));
  CHECK(bench.port.state == SectorPort::IDLE);
  CHECK(bench.sdc.sendsPairs());
  for (unsigned idx = 0; idx < CoCoSDC::SECTOR_SIZE; idx += 2) {
    CHECK(bench.read(CoCoSDC::REG_DATA_A) == Bench::pattern(idx));
    CHECK(bench.read(CoCoSDC::REG_DATA_B) == Bench::pattern(idx + 1));
  }
  CHECK(bench.status() == 0);
  CHECK(!bench.sdc.sendsPairs());
}

static void testReadByteWide()
{
  Bench bench;

  bench.command(0x84, 9);
  CHECK(bench.port.drive == 0 && bench.port.lsn == 9);
  bench.answerRead();
  CHECK(bench.status() == (CoCoSDC::ST_BUSY | CoCoSDC::ST_READY));
  CHECK(!bench.sdc.sendsPairs());
  for (unsigned idx = 0; idx < CoCoSDC::SECTOR_SIZE; idx++)
    CHECK(bench.read(CoCoSDC::REG_DATA_B) == Bench::pattern(idx));
  CHECK(bench.status() == 0);
}

static void testReadFails()
{
  Bench bench;

  bench.command(0x80, 5000);
  bench.port.state = SectorPort::FAILED;
  CHECK(bench.status() == (CoCoSDC::ST_FAILED | CoCoSDC::ST_INVALID));
  CHECK(bench.port.state == SectorPort::IDLE);
}

static void testSingleSided()
{
  Bench bench;

  bench.command(0x82, 17 * 18 + 2);
  CHECK(!bench.port.raw);
  CHECK(bench.port.track == 17 && bench.port.side == 0 && bench.port.sector == 3);

  Bench past;

  past.command(0x82, 80 * 18);
  CHECK(past.port.state == SectorPort::IDLE);
  CHECK(past.status() == (CoCoSDC::ST_FAILED | CoCoSDC::ST_INVALID));
}

static void testWrite()
{
  Bench bench;

  bench.command(0xA1, 700);
  CHECK(bench.port.state == SectorPort::IDLE);
  CHECK(bench.status() == (CoCoSDC::ST_BUSY | CoCoSDC::ST_READY));
  for (unsigned idx = 0; idx < CoCoSDC::SECTOR_SIZE; idx += 2) {
    bench.sdc.write(CoCoSDC::REG_DATA_A, Bench::pattern(idx));
    bench.sdc.write(CoCoSDC::REG_DATA_B, Bench::pattern(idx + 1));
  }
  CHECK(bench.port.state == SectorPort::REQUESTED);
  CHECK(bench.port.raw && bench.port.write);
  CHECK(bench.port.drive == 1 && bench.port.lsn == 700);
  for (unsigned idx = 0; idx < CoCoSDC::SECTOR_SIZE; idx++)
    CHECK(bench.port.data[idx] == Bench::pattern(idx));
  CHECK(bench.status() == CoCoSDC::ST_BUSY);
  bench.port.state = SectorPort::READY;
  CHECK(bench.status() == 0);
  CHECK(bench.port.state == SectorPort::IDLE);

  bench.command(0xA4, 3);
  for (unsigned idx = 0; idx < CoCoSDC::SECTOR_SIZE; idx++)
    bench.sdc.write(CoCoSDC::REG_DATA_B, Bench::pattern(idx));
  CHECK(bench.port.state == SectorPort::REQUESTED && bench.port.lsn == 3);
  bench.port.state = SectorPort::DENIED;
  CHECK(bench.status() == (CoCoSDC::ST_FAILED | CoCoSDC::ST_WRITE_PROTECT));
}

// A request the host still holds must finish before the next one starts.
static void testWaitsForPort()
{
  Bench bench;

  bench.port.state = SectorPort::REQUESTED;
  bench.command(0x80, 4);
  CHECK(bench.status() == CoCoSDC::ST_BUSY);
  CHECK(bench.port.lsn != 4);
  bench.port.state = SectorPort::READY;
  CHECK(bench.status() == CoCoSDC::ST_BUSY);
  CHECK(bench.port.state == SectorPort::REQUESTED && bench.port.lsn == 4);
}

static void testUnsupported()
{
  Bench bench;

  bench.command(0xC0, 0);
  CHECK(bench.status() == CoCoSDC::ST_FAILED);
  CHECK(bench.port.state == SectorPort::IDLE);
}

static void testQuerySize()
{
  Bench bench;

  bench.command(0xC1, CoCoSDC::QUERY_SIZE << 16);
  CHECK(bench.status() == CoCoSDC::ST_BUSY && !bench.sdc.replied());
  CHECK(bench.port.state == SectorPort::REQUESTED && bench.port.measure);
  CHECK(bench.port.drive == 1 && !bench.port.write);
  bench.port.lsn = 0x07FFEC;
  bench.port.state = SectorPort::READY;
  CHECK(bench.status() == 0 && bench.sdc.replied());
  CHECK(bench.sdc.peek(CoCoSDC::REG_PARAM1) == 0x07);
  CHECK(bench.sdc.reply(CoCoSDC::REG_DATA_A) == 0xFF);
  CHECK(bench.sdc.reply(CoCoSDC::REG_DATA_B) == 0xEC);

  bench.command(0x80, 5);
  CHECK(!bench.port.measure);

  Bench empty;
  empty.command(0xC0, CoCoSDC::QUERY_SIZE << 16);
  empty.port.state = SectorPort::FAILED;
  CHECK(empty.status() == (CoCoSDC::ST_FAILED | CoCoSDC::ST_INVALID));
  CHECK(!empty.sdc.replied());
}

static void testProbe()
{
  SDCProbe probe;

  CHECK(probe.dataWrite(SDCProbe::PROBE) == 0);
  uint8_t first = probe.controlRead();
  CHECK(probe.dataWrite(0) == SDCProbe::PADDING);
  CHECK((first ^ probe.controlRead()) == SDCProbe::ECHOED);
  CHECK(probe.dataWrite(0) == 0);

  // A DriveWire message that starts with the same byte is left alone.
  CHECK(probe.dataWrite(SDCProbe::PROBE) == 0);
  CHECK(probe.dataWrite(0) == 0);
  CHECK(probe.dataWrite(SDCProbe::PROBE) == 0);
  probe.controlRead();
  CHECK(probe.dataWrite(1) == 0);
}

int main()
{
  testRead();
  testReadByteWide();
  testReadFails();
  testSingleSided();
  testWrite();
  testWaitsForPort();
  testUnsupported();
  testQuerySize();
  testProbe();
  if (failures) {
    printf("%d failure(s)\n", failures);
    return EXIT_FAILURE;
  }
  printf("all checks passed\n");
  return EXIT_SUCCESS;
}
