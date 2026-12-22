#ifndef SECTORLINK_H
#define SECTORLINK_H

#include "DMKTrack.h"
#include "SectorCache.h"
#include "WD1773.h"
#include <cstddef>
#include <cstdint>
#include <cstring>

// Fills SectorPort requests as a DriveWire client (OP_READEX, OP_WRITE) on
// the link the CoCo's own DriveWire traffic uses. While active() the caller
// must hand every incoming byte to receive() and not to the CoCo.
// No hardware access: bytes to send are returned to the caller.
//
// A raw request is sent as it stands. For the rest, the host says nothing of
// an image's shape, so the number of sides is worked out before a drive is
// first used: from the DMK header or the OS-9 description in sector 0 if
// there is one, otherwise two sides only for an image of exactly 80
// double-sided tracks. Nor does it say when an image is changed, so the
// answer is dropped once a drive has gone unused for GEOMETRY_MS.
//
// A DMK is read a whole track at a time and kept until another is needed or
// the cache is dropped; its sectors are found by their IDs. A write changes the kept track, then
// sends back the image sectors it touched. Only 256-byte sectors are written.
//
// Raw reads are answered from a SectorCache where it holds the sector, and
// the link reads ahead for it while no request is waiting. The cache is
// dropped after GEOMETRY_MS without a raw read, and by forget().
//
// Nor does the host say how long an image is: a measure request finds the
// first sector it refuses, doubling and then halving. The answer is kept and
// dropped with the cache.
class SectorLink {
public:
  static constexpr uint8_t OP_READEX = 0xD2;
  static constexpr uint8_t OP_WRITE = 0x57;
  static constexpr uint8_t ERROR_WRITE_PROTECT = 0xF2;
  static constexpr unsigned SECTORS_PER_TRACK = SectorPort::SECTORS_PER_TRACK;
  static constexpr unsigned DRIVES = 4;
  static constexpr uint32_t DOUBLE_SIDED_SECTORS = 80 * 2 * SECTORS_PER_TRACK;
  static constexpr uint32_t MAX_LSN = 0xFFFFFF;
  static constexpr uint32_t GEOMETRY_MS = 2000;
  static constexpr uint32_t READ_TIMEOUT_MS = 3000;
  static constexpr uint32_t WRITE_TIMEOUT_MS = 3000;
  static constexpr uint32_t DRAIN_MS = 100;
  static constexpr size_t HEADER_SIZE = 5;
  static constexpr size_t MAX_SEND = HEADER_SIZE + SectorPort::SECTOR_SIZE + 2;

  explicit SectorLink(SectorPort &port) : _port(port) {}

  inline bool active() const { return _state != State::IDLE; }

  // Call when the CoCo has spoken to the host itself: it may have changed
  // an image.
  inline void forget() {
    _cache.forget();
    forgetSizes();
    _trackDrive = NO_DRIVE;
  }

  // Call regularly. Returns how many bytes of `out` to send.
  size_t poll(uint32_t nowMs, uint8_t out[MAX_SEND]) {
    switch (_state) {
    case State::IDLE:
      if (_port.state != SectorPort::REQUESTED)
        return readAhead(nowMs, out);
      _port.status = 0;
      if (_port.drive >= DRIVES) {
        _port.state = SectorPort::FAILED;
        return 0;
      }
      if (_port.write)
        _cache.forget(_port.drive);
      {
        // Only dmkRequest() may carry on a track load or write: Command Mode
        // can ask for something else after Force Interrupt abandons one.
        bool loading = _loading, storing = _storing;
        _loading = _storing = false;
        // A write left half sent leaves the kept track unlike the image.
        if (storing && (_port.raw || !_port.write || _port.drive != _trackDrive)) {
          storing = false;
          _trackDrive = NO_DRIVE;
        }
        uint8_t &known = _sides[_port.drive];
        uint32_t lsn;

        if (_port.measure) {
          _cacheUsed = nowMs;
          if (!_sizing && _size[_port.drive]) {
            _port.lsn = _size[_port.drive];
            _port.state = SectorPort::READY;
            return 0;
          }
          if (!_sizing) {
            _sizing = true;
            _low = _high = 0;
          }
          lsn = _lsn = _high ? (_low + _high) / 2 : 2 * _low;
        }
        else if (_port.raw) {
          lsn = _lsn = _port.lsn;
          if (_port.write && lsn >= _size[_port.drive])
            _size[_port.drive] = 0;
          if (!_port.write) {
            _cacheUsed = nowMs;
            if (_cache.read(_port.drive, lsn, _port.data)) {
              _port.state = SectorPort::READY;
              return 0;
            }
          }
        }
        else {
          if (known && nowMs - _used[_port.drive] >= GEOMETRY_MS)
            known = 0;
          if (!known) {
            if (_probe == Probe::NONE) {
              _probe = Probe::FIRST;
              _dmk[_port.drive] = DMKTrack::Geometry();
              if (_trackDrive == _port.drive)
                _trackDrive = NO_DRIVE;
            }
            lsn = _probe == Probe::FIRST ? 0
              : DOUBLE_SIDED_SECTORS - (_probe == Probe::LAST);
          }
          else {
            _used[_port.drive] = nowMs;
            if (_dmk[_port.drive].size)
              return dmkRequest(nowMs, out, loading, storing);

            // An image of plain sectors: IDs 1 to 18, numbered by track and
            // side, and one made up for Read Address.
            uint8_t sector = _port.kind == SectorPort::ADDRESS ? 1 : _port.sector;

            if (_port.side >= known || sector < 1 || sector > SECTORS_PER_TRACK
                || _port.kind == SectorPort::TRACK
                || (_port.kind == SectorPort::SECTOR && _port.idTrack != _port.track)) {
              _port.state = SectorPort::FAILED;
              return 0;
            }
            lsn = (_port.track * known + _port.side) * SECTORS_PER_TRACK + sector - 1;
          }
        }
        out[0] = _port.write && !_port.measure && (known || _port.raw)
          ? OP_WRITE : OP_READEX;
        out[1] = _port.drive;
        out[2] = lsn >> 16;
        out[3] = lsn >> 8;
        out[4] = lsn;
      }
      _count = 0;
      _sum = 0;
      _started = nowMs;
      if (out[0] == OP_READEX) {
        _timeout = READ_TIMEOUT_MS;
        _state = State::DATA;
        return HEADER_SIZE;
      }
      for (unsigned idx = 0; idx < SectorPort::SECTOR_SIZE; idx++) {
        out[HEADER_SIZE + idx] = _port.data[idx];
        _sum += _port.data[idx];
      }
      out[MAX_SEND - 2] = _sum >> 8;
      out[MAX_SEND - 1] = _sum;
      _timeout = WRITE_TIMEOUT_MS;
      _state = State::STATUS;
      return MAX_SEND;

    case State::DATA:
    case State::STATUS:
      if (nowMs - _started >= _timeout) {
        if (_ahead)
          _cache.fetched(false);
        else {
          if (_storing)
            _trackDrive = NO_DRIVE;
          _probe = Probe::NONE;
          _sizing = false;
          _loading = _storing = false;
          _port.state = SectorPort::FAILED;
        }
        _ahead = false;
        _started = nowMs;
        _state = State::DRAIN;
      }
      return 0;

    default:
      // Late bytes from an abandoned reply must not reach the CoCo, so the
      // link stays closed until the host has been silent for DRAIN_MS.
      if (_drained) {
        _drained = false;
        _started = nowMs;
      }
      else if (nowMs - _started >= DRAIN_MS)
        _state = State::IDLE;
      return 0;
    }
  }

  // Returns how many bytes of `out` to send.
  size_t receive(uint8_t byte, uint8_t out[MAX_SEND]) {
    switch (_state) {
    case State::DATA:
      // A probe must leave a sector waiting to be written alone.
      if (_ahead)
        _cache.slot()[_count] = byte;
      else if (_sizing) {
      }
      else if (_loading) {
        uint32_t at = (_lsn - _loadStart / SectorPort::SECTOR_SIZE) * SectorPort::SECTOR_SIZE
          + _count;

        if (at < sizeof(_blocks))
          _blocks[at] = byte;
      }
      else if (_probe == Probe::NONE)
        _port.data[_count] = byte;
      else if (_count < sizeof(_lsn0))
        _lsn0[_count] = byte;
      _count++;
      _sum += byte;
      if (_count < SectorPort::SECTOR_SIZE)
        return 0;
      out[0] = _sum >> 8;
      out[1] = _sum;
      _state = State::STATUS;
      return 2;

    case State::STATUS:
      if (_ahead)
        _cache.fetched(byte == 0);
      else if (_sizing)
        sized(byte == 0);
      else if (_probe != Probe::NONE)
        probed(byte == 0);
      else if (_loading)
        loaded(byte == 0);
      else if (_storing)
        stored(byte);
      else {
        if (byte == 0 && _port.raw && !_port.write)
          _cache.store(_port.drive, _lsn, _port.data);
        if (!_port.raw) {
          _port.reply = _port.data;
          _port.length = SectorPort::SECTOR_SIZE;
          if (_port.kind == SectorPort::ADDRESS)
            makeId();
        }
        _port.state = byte == 0 ? SectorPort::READY
          : byte == ERROR_WRITE_PROTECT ? SectorPort::DENIED : SectorPort::FAILED;
      }
      _ahead = false;
      _state = State::IDLE;
      return 0;

    default:
      _drained = true;
      return 0;
    }
  }

private:
  enum class State : uint8_t { IDLE, DATA, STATUS, DRAIN };
  // Sector 0, then the last sector of an 80-track double-sided image, then
  // the one past it.
  enum class Probe : uint8_t { NONE, FIRST, LAST, PAST };
  // Offsets in an OS-9 sector 0.
  enum : uint8_t { DD_TOT = 0, DD_TKS = 3, DD_FMT = 0x10, DD_SPT = 0x11, LSN0_USED = 0x13 };

  SectorPort &_port;
  State _state = State::IDLE;
  unsigned _count = 0;
  uint16_t _sum = 0;
  uint32_t _started = 0, _timeout = 0;
  bool _drained = false;
  Probe _probe = Probe::NONE;
  uint8_t _sides[DRIVES] {};   // 0: not known
  uint32_t _used[DRIVES] {};
  uint8_t _lsn0[LSN0_USED] {};
  static_assert(LSN0_USED >= DMKTrack::HEADER_SIZE + 2);
  SectorCache _cache;
  bool _ahead = false;         // the exchange under way is for the cache
  uint32_t _lsn = 0, _cacheUsed = 0;
  bool _sizing = false;        // the exchange under way is for a measure
  // Sectors below _low are there; _high is not, or is 0 while unknown.
  uint32_t _low = 0, _high = 0;
  uint32_t _size[DRIVES] {};   // 0: not known

  static constexpr uint8_t NO_DRIVE = 0xFF;
  static constexpr uint8_t ID_MARK = 0xFE;
  DMKTrack::Geometry _dmk[DRIVES];   // size 0: not a DMK
  uint8_t _lastId[DRIVES] {};       // sector of the last made-up ID
  // The track held in _track, by drive and by its place in the image.
  uint8_t _trackDrive = NO_DRIVE, _loadDrive = 0;
  uint16_t _trackIndex = 0, _loadIndex = 0;
  bool _loading = false;       // the exchange under way fills _blocks
  uint32_t _loadStart = 0;     // where the track starts in the image
  // The image sectors the track lies in, whole, so that a write can send
  // them back with the neighboring tracks' bytes intact.
  uint8_t _blocks[DMKTrack::MAX_SIZE + 2 * SectorPort::SECTOR_SIZE];
  uint8_t *_track = _blocks;
  bool _storing = false;       // the exchange under way writes _blocks back
  uint8_t _storeSector = 0;
  uint16_t _storeBlock = 0, _storeLast = 0;

  // Reads the track a DMK request needs, a sector at a time, then answers
  // or writes it.
  size_t dmkRequest(uint32_t nowMs, uint8_t out[MAX_SEND], bool loading, bool storing) {
    const DMKTrack::Geometry &image = _dmk[_port.drive];

    if (_port.write && image.writeProtected) {
      _port.state = SectorPort::DENIED;
      return 0;
    }
    if (_port.track >= image.tracks || _port.side >= image.sides) {
      _port.state = SectorPort::FAILED;
      return 0;
    }

    uint16_t index = _port.track * image.sides + _port.side;

    if (storing) {
      if (_trackIndex == index && _storeSector == _port.sector)
        return storeNext(nowMs, out);
      _trackDrive = NO_DRIVE;
    }
    _loading = loading && _loadDrive == _port.drive && _loadIndex == index;
    if (!_loading) {
      if (_trackDrive == _port.drive && _trackIndex == index) {
        if (_port.write)
          return writeDMK(nowMs, out);
        answerDMK();
        return 0;
      }
      _trackDrive = NO_DRIVE;
      _loading = true;
      _loadDrive = _port.drive;
      _loadIndex = index;
      _loadStart = DMKTrack::HEADER_SIZE + (uint32_t) index * image.size;
      _lsn = _loadStart / SectorPort::SECTOR_SIZE;
      _track = _blocks + _loadStart % SectorPort::SECTOR_SIZE;
    }
    out[0] = OP_READEX;
    out[1] = _port.drive;
    out[2] = _lsn >> 16;
    out[3] = _lsn >> 8;
    out[4] = _lsn;
    _count = 0;
    _sum = 0;
    _started = nowMs;
    _timeout = READ_TIMEOUT_MS;
    _state = State::DATA;
    return HEADER_SIZE;
  }

  // The request stays pending until the whole track is in.
  void loaded(bool readable) {
    uint16_t size = _dmk[_loadDrive].size;
    uint32_t done = (_lsn + 1) * SectorPort::SECTOR_SIZE - _loadStart;

    if (!readable) {
      uint32_t from = _lsn * SectorPort::SECTOR_SIZE;

      if (from <= _loadStart) {
        _loading = false;
        _port.state = SectorPort::FAILED;
        return;
      }
      // The host leaves off a final part sector: those bytes read as 0.
      memset(_track + (from - _loadStart), 0, size - (from - _loadStart));
      done = size;
    }
    if (done < size) {
      _lsn++;
      return;
    }
    _loading = false;
    _trackDrive = _loadDrive;
    _trackIndex = _loadIndex;
    // A write is carried out by the next poll.
    if (!_port.write)
      answerDMK();
  }

  size_t writeDMK(uint32_t nowMs, uint8_t out[MAX_SEND]) {
    uint16_t size = _dmk[_trackDrive].size;
    DMKTrack::Field field;

    if (!DMKTrack(_track, size).sector(_port.idTrack, _port.sector, _port.position, field)
        || field.length != SectorPort::SECTOR_SIZE
        || field.offset + field.length + 2 > size) {
      _port.state = SectorPort::FAILED;
      return 0;
    }
    DMKTrack::store(_track, field, _port.data);

    // From the data mark to the end of the CRC.
    unsigned first = _track - _blocks + field.offset - 1;
    unsigned last = _track - _blocks + field.offset + field.length + 1;

    _storeSector = _port.sector;
    _storeBlock = first / SectorPort::SECTOR_SIZE;
    _storeLast = last / SectorPort::SECTOR_SIZE;
    return storeNext(nowMs, out);
  }

  size_t storeNext(uint32_t nowMs, uint8_t out[MAX_SEND]) {
    const uint8_t *block = _blocks + _storeBlock * SectorPort::SECTOR_SIZE;

    _lsn = _loadStart / SectorPort::SECTOR_SIZE + _storeBlock;
    out[0] = OP_WRITE;
    out[1] = _trackDrive;
    out[2] = _lsn >> 16;
    out[3] = _lsn >> 8;
    out[4] = _lsn;
    _sum = 0;
    for (unsigned idx = 0; idx < SectorPort::SECTOR_SIZE; idx++) {
      out[HEADER_SIZE + idx] = block[idx];
      _sum += block[idx];
    }
    out[MAX_SEND - 2] = _sum >> 8;
    out[MAX_SEND - 1] = _sum;
    _storing = true;
    _count = 0;
    _started = nowMs;
    _timeout = WRITE_TIMEOUT_MS;
    _state = State::STATUS;
    return MAX_SEND;
  }

  // The request stays pending until every sector is back.
  void stored(uint8_t result) {
    if (result != 0) {
      _storing = false;
      _trackDrive = NO_DRIVE;
      _port.state = result == ERROR_WRITE_PROTECT ? SectorPort::DENIED : SectorPort::FAILED;
      return;
    }
    if (_storeBlock < _storeLast) {
      _storeBlock++;
      return;
    }
    _storing = false;
    _port.state = SectorPort::READY;
  }

  void answerDMK() {
    DMKTrack track(_track, _dmk[_trackDrive].size);
    DMKTrack::Field field;
    bool found = true;

    switch (_port.kind) {
    case SectorPort::ADDRESS:
      found = track.address(_port.position, field);
      break;
    case SectorPort::TRACK:
      field = track.raw();
      break;
    default:
      found = track.sector(_port.idTrack, _port.sector, _port.position, field);
      break;
    }
    _port.reply = _track + field.offset;
    _port.length = field.length;
    _port.status = (field.crcError ? WD1773::ST_CRC_ERROR : 0)
      | (field.deleted ? WD1773::ST_RECORD_TYPE : 0);
    // Command Mode reads `data`.
    if (found && _port.kind == SectorPort::SECTOR && field.length <= SectorPort::SECTOR_SIZE) {
      memcpy(_port.data, _port.reply, field.length);
      _port.reply = _port.data;
    }
    _port.state = found ? SectorPort::READY : SectorPort::FAILED;
  }

  // An ID for an image that has none: the sector after the last one, as
  // back-to-back Read Address commands see. Karateka learns the interleave so.
  void makeId() {
    static constexpr uint8_t SIZE_CODE_256 = 1;
    uint8_t *field = _port.data;
    uint16_t crc = crc16(CRC16_AFTER_SYNC, ID_MARK);

    field[0] = _port.track;
    field[1] = _port.side;
    field[2] = _lastId[_port.drive] % SECTORS_PER_TRACK + 1;
    _lastId[_port.drive] = field[2];
    field[3] = SIZE_CODE_256;
    for (unsigned idx = 0; idx < DMKTrack::ID_SIZE - 2; idx++)
      crc = crc16(crc, field[idx]);
    field[4] = crc >> 8;
    field[5] = crc;
    _port.length = DMKTrack::ID_SIZE;
  }

  inline void forgetSizes() {
    for (uint32_t &size : _size)
      size = 0;
  }

  // The request stays pending until the two bounds meet.
  void sized(bool readable) {
    if (readable)
      _low = _lsn + 1;
    else if (_lsn)
      _high = _lsn;
    else {
      _sizing = false;
      _port.state = SectorPort::FAILED;
      return;
    }
    if (!_high && 2 * _low > MAX_LSN)
      _high = MAX_LSN + 1;
    if (!_high || _low < _high)
      return;
    _sizing = false;
    _size[_port.drive] = _port.lsn = _low;
    _port.state = SectorPort::READY;
  }

  size_t readAhead(uint32_t nowMs, uint8_t out[MAX_SEND]) {
    uint8_t drive;
    uint32_t lsn;

    if (nowMs - _cacheUsed >= GEOMETRY_MS) {
      forget();
      return 0;
    }
    if (!_cache.wants(drive, lsn))
      return 0;
    out[0] = OP_READEX;
    out[1] = drive;
    out[2] = lsn >> 16;
    out[3] = lsn >> 8;
    out[4] = lsn;
    _ahead = true;
    _count = 0;
    _sum = 0;
    _started = nowMs;
    _timeout = READ_TIMEOUT_MS;
    _state = State::DATA;
    return HEADER_SIZE;
  }

  void learned(uint8_t sideCount) {
    _sides[_port.drive] = sideCount;
    _used[_port.drive] = _started;
    _probe = Probe::NONE;
  }

  // The request that set the probe off stays pending and is sent next.
  void probed(bool readable) {
    switch (_probe) {
    case Probe::FIRST:
      if (!readable) {
        _probe = Probe::NONE;
        _port.state = SectorPort::FAILED;
      }
      else if (DMKTrack::readHeader(_lsn0, _dmk[_port.drive]))
        learned(_dmk[_port.drive].sides);
      else if (_lsn0[DD_TKS] == SECTORS_PER_TRACK && _lsn0[DD_SPT] == 0
               && _lsn0[DD_SPT + 1] == SECTORS_PER_TRACK
               && (_lsn0[DD_TOT] | _lsn0[DD_TOT + 1] | _lsn0[DD_TOT + 2]))
        learned((_lsn0[DD_FMT] & 1) + 1);
      else
        _probe = Probe::LAST;
      break;
    case Probe::LAST:
      if (readable)
        _probe = Probe::PAST;
      else
        learned(1);
      break;
    default:
      learned(readable ? 1 : 2);
      break;
    }
  }
};

#endif // SECTORLINK_H
