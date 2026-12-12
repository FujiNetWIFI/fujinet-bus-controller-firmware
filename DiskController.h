#ifndef DISKCONTROLLER_H
#define DISKCONTROLLER_H

#include <cstdint>
#include <hardware/pio.h>

// What the bus loop asks of a disk controller. Include after board_defs.h.
//
// A board's controller is used by its own class, never through this one, so
// no call is indirect. Subclasses also share, by convention:
//  - afterRomRead(): an override is not inlined into the bus loop, which
//    would then call a copy in flash;
//  - run(), whose argument is the caller's test for a quiet bus;
//  - the members `probe` and `link`.
class DiskController {
public:
  virtual void init() = 0;
  // For a second read on the cycle after one the bus loop answered.
  virtual void setReadMachine(PIO pio, unsigned sm) = 0;

  virtual bool isSelected(BusSignals bus) const = 0;
  virtual bool isRegisterRead(BusSignals bus) const = 0;
  virtual bool romSelected() const = 0;

  // A read is answered with peek(); afterRead() follows the reply.
  virtual uint8_t peek(uint16_t addr) const = 0;
  virtual void afterRead(uint16_t addr) = 0;
  virtual void write(uint16_t addr, uint8_t value) = 0;

  // False while there is nothing for run() to do.
  virtual bool busy() const = 0;

protected:
  ~DiskController() = default;
};

#endif // DISKCONTROLLER_H
