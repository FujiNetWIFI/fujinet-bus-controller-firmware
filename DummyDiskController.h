#ifndef DUMMYDISKCONTROLLER_H
#define DUMMYDISKCONTROLLER_H

#include "DiskController.h"

// For boards without a disk controller. Include through BoardDiskController.h.
class DummyDiskController final : public DiskController {
public:
  void init() override {}
  void setReadMachine(PIO, unsigned) override {}
  inline bool isSelected(BusSignals) const override { return false; }
  inline bool isRegisterRead(BusSignals) const override { return false; }
  inline bool romSelected() const override { return true; }
  inline uint8_t peek(uint16_t) const override { return 0; }
  inline void afterRead(uint16_t) override {}
  inline void write(uint16_t, uint8_t) override {}
  inline bool busy() const override { return false; }
  inline void afterRomRead() {}
  template <typename BusQuiet> inline void run(BusQuiet) {}
  struct NoProbe {
    inline unsigned dataWrite(uint8_t) { return 0; }
  } probe;
  struct NoLink {
    static constexpr unsigned MAX_SEND = 1;
    inline bool active() const { return false; }
    inline void forget() {}
    inline unsigned poll(uint32_t, uint8_t *) { return 0; }
    inline unsigned receive(uint8_t, uint8_t *) { return 0; }
  } link;
};

#endif // DUMMYDISKCONTROLLER_H
