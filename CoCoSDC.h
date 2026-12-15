#ifndef COCOSDC_H
#define COCOSDC_H

#include "WD1773.h"
#include <cstdint>

// Kept out of line: poll() is in the caller's per-byte path.
#ifndef COCOSDC_SLOW
#define COCOSDC_SLOW [[gnu::noinline]]
#endif

// The CoCo SDC's Command Mode: sectors read and written by number through
// the disk controller's registers. Only the two logical sector commands and
// the image size query. No hardware access.
class CoCoSDC {
public:
  enum Register : uint8_t { REG_COMMAND = 0, REG_STATUS = 0, REG_PARAM1, REG_DATA_A, REG_DATA_B };

  enum Status : uint8_t {
    ST_BUSY          = 0x01,
    ST_READY         = 0x02,
    ST_INVALID       = 0x10,   // bad LSN or nothing mounted
    ST_WRITE_PROTECT = 0x40,
    ST_FAILED        = 0x80,
  };

  enum Command : uint8_t {
    CMD_GROUP        = 0xF0,
    CMD_READ         = 0x80,
    CMD_WRITE        = 0xA0,
    CMD_EXTENDED     = 0xC0,   // REG_PARAM1 says which
    CMD_DRIVE        = 0x01,
    CMD_SINGLE_SIDED = 0x02,   // the LSN counts one side per track
    CMD_BYTE_WIDE    = 0x04,   // data through REG_DATA_B alone
  };

  // The one extended command: the sector count comes back in the three
  // parameter registers, high byte first.
  static constexpr uint8_t QUERY_SIZE = 'Q';

  // The control latch value that selects Command Mode.
  static constexpr uint8_t LATCH_VALUE = 0x43;
  static constexpr unsigned SECTOR_SIZE = SectorPort::SECTOR_SIZE;

  explicit CoCoSDC(SectorPort &port) : _port(port) {}

  inline bool enabled() const { return _enabled; }

  void enable() {
    _enabled = true;
    _state = State::IDLE;
    _status = 0;
    _replied = false;
    _param[0] = _param[1] = _param[2] = 0;
  }

  // True once a command has left an answer in the parameter registers.
  inline bool replied() const { return _replied; }
  inline uint8_t reply(uint8_t reg) const { return _param[reg - REG_PARAM1]; }

  // A request still with the host is left for the port's next user.
  void disable() { _enabled = false; }

  // Call before peek(REG_STATUS): the host answers at any time.
  inline void poll() {
    if (_state >= State::START)
      advance();
  }

  COCOSDC_SLOW void advance() {
    // Read once: the host's side changes it at any time.
    SectorPort::State answer = _port.state;

    switch (_state) {
    case State::START:
      if (answer == SectorPort::REQUESTED)
        return;
      if ((_command & CMD_GROUP) == CMD_WRITE) {
        _port.state = SectorPort::IDLE;
        _index = 0;
        _status = ST_BUSY | ST_READY;
        _state = State::COLLECT;
      }
      else if ((_command & CMD_GROUP) == CMD_EXTENDED)
        measure();
      else
        request(false, State::FETCH);
      return;

    case State::FETCH:
      if (answer == SectorPort::READY) {
        _port.state = SectorPort::IDLE;
        _index = 0;
        _status = ST_BUSY | ST_READY;
        _state = State::SEND;
      }
      else if (answer != SectorPort::REQUESTED)
        fail(ST_INVALID);
      return;

    case State::STORE:
      if (answer == SectorPort::READY) {
        if (_port.measure)
          reply();
        finish(0);
      }
      else if (answer == SectorPort::DENIED)
        fail(ST_WRITE_PROTECT);
      else if (answer != SectorPort::REQUESTED)
        fail(ST_INVALID);
      return;

    default:
      return;
    }
  }

  uint8_t peek(uint8_t reg) const {
    if (reg == REG_STATUS)
      return _status;
    if (_state != State::SEND)
      return _param[reg - REG_PARAM1];
    if (reg == REG_DATA_B)
      return _port.data[_index + !byteWide()];
    return reg == REG_DATA_A ? _port.data[_index] : 0;
  }

  // True when a read of REG_DATA_A is the first half of a pair.
  inline bool sendsPairs() const { return _state == State::SEND && !byteWide(); }

  // A read of `reg` has been answered with peek(reg).
  void afterRead(uint8_t reg) {
    if (_state != State::SEND || reg != REG_DATA_B)
      return;
    _index += byteWide() ? 1 : 2;
    if (_index >= SECTOR_SIZE)
      finish(0);
  }

  void write(uint8_t reg, uint8_t value) {
    if (reg == REG_COMMAND) {
      uint8_t group = value & CMD_GROUP;

      _command = value;
      if (group != CMD_READ && group != CMD_WRITE
          && (group != CMD_EXTENDED || _param[0] != QUERY_SIZE)) {
        _state = State::IDLE;
        _status = ST_FAILED;
        return;
      }
      _status = ST_BUSY;
      _state = State::START;
      poll();
    }
    else if (_state != State::COLLECT)
      _param[reg - REG_PARAM1] = value;
    else if (reg == REG_DATA_A && !byteWide())
      _port.data[_index] = value;
    else if (reg == REG_DATA_B) {
      if (byteWide())
        _port.data[_index++] = value;
      else {
        _port.data[_index + 1] = value;
        _index += 2;
      }
      if (_index >= SECTOR_SIZE)
        request(true, State::STORE);
    }
  }

private:
  // From START on, the host's answer is awaited.
  enum class State : uint8_t { IDLE, SEND, COLLECT, START, FETCH, STORE };

  SectorPort &_port;
  bool _enabled = false, _replied = false;
  State _state = State::IDLE;
  uint8_t _status = 0, _command = 0;
  uint8_t _param[3] {};
  unsigned _index = 0;

  inline bool byteWide() const { return _command & CMD_BYTE_WIDE; }

  void finish(uint8_t status) {
    _port.state = SectorPort::IDLE;
    _status = status;
    _state = State::IDLE;
  }

  inline void fail(uint8_t reason) { finish(ST_FAILED | reason); }

  void request(bool write, State next) {
    uint32_t lsn = _param[0] << 16 | _param[1] << 8 | _param[2];

    _port.state = SectorPort::IDLE;
    _port.write = write;
    _port.measure = false;
    _port.drive = _command & CMD_DRIVE;
    _port.raw = !(_command & CMD_SINGLE_SIDED);
    _port.lsn = lsn;
    if (!_port.raw) {
      uint32_t track = lsn / SectorPort::SECTORS_PER_TRACK;

      if (track > WD1773::MAX_TRACK) {
        fail(ST_INVALID);
        return;
      }
      _port.kind = SectorPort::SECTOR;
      _port.track = track;
      _port.idTrack = track;
      _port.side = 0;
      _port.sector = lsn % SectorPort::SECTORS_PER_TRACK + 1;
    }
    _status = ST_BUSY;
    _state = next;
    _port.state = SectorPort::REQUESTED;
  }

  // Waits for its answer as a write does.
  void measure() {
    _port.state = SectorPort::IDLE;
    _port.write = false;
    _port.raw = true;
    _port.measure = true;
    _port.drive = _command & CMD_DRIVE;
    _state = State::STORE;
    _port.state = SectorPort::REQUESTED;
  }

  void reply() {
    _param[0] = _port.lsn >> 16;
    _param[1] = _port.lsn >> 8;
    _param[2] = _port.lsn;
    _replied = true;
  }
};

// Software looks for a CoCo SDC by writing PROBE and then 0 to its flash data
// register, reading the flash control register after each: the two readings
// must differ in exactly the ECHOED bits. On the cart the first register is
// the host's data port, where PROBE opens a DriveWire message (channel, a
// spare byte, count, data) that would swallow the next request. The 0
// becomes its channel; PADDING more zeros make it an empty message.
class SDCProbe {
public:
  static constexpr uint16_t FLASH_CONTROL = 0xFF43;
  static constexpr uint8_t PROBE = 0x64;
  static constexpr uint8_t ECHOED = 0x60;
  static constexpr unsigned PADDING = 2;

  // Returns the flash control register.
  inline uint8_t controlRead() {
    if (_step == Step::WRITTEN)
      _step = Step::READ;
    return _data & ECHOED;
  }

  // Returns how many zeros to send to the host after `value`.
  inline unsigned dataWrite(uint8_t value) {
    bool closes = _step == Step::READ && value == 0;

    _data = value;
    _step = value == PROBE ? Step::WRITTEN : Step::NONE;
    return closes ? PADDING : 0;
  }

private:
  enum class Step : uint8_t { NONE, WRITTEN, READ };
  Step _step = Step::NONE;
  uint8_t _data = 0;
};

#endif // COCOSDC_H
