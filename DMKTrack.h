#ifndef DMKTRACK_H
#define DMKTRACK_H

#include "CRC16.h"
#include <cstdint>

// One track of a DMK image as stored: a table of pointers to its ID address
// marks, then the bytes of the track from the index pulse on. Only
// double-density fields are recognized. No hardware access.
class DMKTrack {
public:
  static constexpr unsigned HEADER_SIZE = 16;
  static constexpr unsigned TABLE_SIZE = 128;
  static constexpr uint16_t MAX_SIZE = 0x2940;
  // An ID's fields after the mark: track, side, sector, size code, CRC.
  static constexpr unsigned ID_SIZE = 6;

  struct Geometry {
    uint8_t tracks = 0, sides = 0;
    uint16_t size = 0;   // of each track, its table included
    bool writeProtected = false;
  };

  // Recognizes a DMK by its header and the first entry of track 0's table.
  static bool readHeader(const uint8_t *bytes, Geometry &geometry) {
    uint16_t size = bytes[HDR_SIZE] | bytes[HDR_SIZE + 1] << 8;
    uint16_t first = (bytes[HEADER_SIZE] | bytes[HEADER_SIZE + 1] << 8) & OFFSET_MASK;

    if ((bytes[HDR_PROTECT] != 0 && bytes[HDR_PROTECT] != 0xFF)
        || bytes[HDR_TRACKS] == 0 || bytes[HDR_TRACKS] > MAX_TRACKS
        || size <= TABLE_SIZE || size > MAX_SIZE
        || (bytes[HDR_OPTIONS] & ~(OPT_SINGLE_SIDED | OPT_SINGLE_DENSITY | OPT_ANY_DENSITY)))
      return false;
    for (unsigned idx = HDR_OPTIONS + 1; idx < HEADER_SIZE; idx++)
      if (bytes[idx])
        return false;
    if (first && (first < TABLE_SIZE || first >= size))
      return false;
    geometry.tracks = bytes[HDR_TRACKS];
    geometry.sides = (bytes[HDR_OPTIONS] & OPT_SINGLE_SIDED) ? 1 : 2;
    geometry.size = size;
    geometry.writeProtected = bytes[HDR_PROTECT] == 0xFF;
    return true;
  }

  // Where a field is in the track, and what a WD1773 would say of it.
  struct Field {
    uint16_t offset = 0, length = 0;
    bool crcError = false, deleted = false;
  };

  DMKTrack(const uint8_t *track, uint16_t size) : _track(track), _size(size) {}

  // The data of the first sector with this ID to pass the head after
  // `position`, in bytes since the index pulse. IDs with a CRC error are
  // passed over, as by the chip, and noted in `field` if nothing else is.
  bool sector(uint8_t idTrack, uint8_t sector, uint16_t position, Field &field) const {
    uint16_t found = 0, nearest = 0xFFFF;

    field = Field();
    for (unsigned idx = 0; idx < MAX_IDS; idx++) {
      uint16_t id = idAt(idx);

      if (id == END)
        break;
      if (!id || _track[id + 1] != idTrack || _track[id + 3] != sector)
        continue;
      if (!idCrcGood(id)) {
        field.crcError = true;
        continue;
      }
      uint16_t distance = ahead(id, position);
      if (distance < nearest) {
        nearest = distance;
        found = id;
      }
    }
    if (!found)
      return false;
    field.crcError = false;

    // The data mark must follow the ID within 43 bytes.
    uint16_t mark = 0;
    for (unsigned idx = found + ID_SIZE + 1; idx <= found + ID_SIZE + DATA_MARK_WINDOW
           && idx < _size; idx++)
      if (_track[idx] >= MARK_DELETED && _track[idx] <= MARK_DATA && _track[idx - 1] == SYNC) {
        mark = idx;
        break;
      }
    if (!mark)
      return false;

    unsigned length = MIN_SECTOR << (_track[found + 4] & SIZE_CODE_MASK);
    uint16_t crc = crc16(CRC16_AFTER_SYNC, _track[mark]);

    field.offset = mark + 1;
    field.deleted = _track[mark] == MARK_DELETED;
    if (field.offset + length + 2 > _size) {
      field.length = _size - field.offset;
      field.crcError = true;
      return true;
    }
    field.length = length;
    for (unsigned idx = 0; idx < length; idx++)
      crc = crc16(crc, _track[field.offset + idx]);
    field.crcError = crc != (_track[field.offset + length] << 8 | _track[field.offset + length + 1]);
    return true;
  }

  // The next ID to pass the head, CRC error or not.
  bool address(uint16_t position, Field &field) const {
    uint16_t found = 0, nearest = 0xFFFF;

    field = Field();
    for (unsigned idx = 0; idx < MAX_IDS; idx++) {
      uint16_t id = idAt(idx);

      if (id == END)
        break;
      if (!id)
        continue;
      uint16_t distance = ahead(id, position);
      if (distance < nearest) {
        nearest = distance;
        found = id;
      }
    }
    if (!found)
      return false;
    field.offset = found + 1;
    field.length = ID_SIZE;
    field.crcError = !idCrcGood(found);
    return true;
  }

  // Writes a sector that sector() found whole: a data mark, the data and its CRC.
  static void store(uint8_t *track, const Field &field, const uint8_t *data) {
    uint16_t crc = crc16(CRC16_AFTER_SYNC, MARK_DATA);

    track[field.offset - 1] = MARK_DATA;
    for (unsigned idx = 0; idx < field.length; idx++) {
      track[field.offset + idx] = data[idx];
      crc = crc16(crc, data[idx]);
    }
    track[field.offset + field.length] = crc >> 8;
    track[field.offset + field.length + 1] = crc;
  }

  // Read Track: everything from the index pulse on.
  Field raw() const {
    Field field;
    field.offset = TABLE_SIZE;
    field.length = _size - TABLE_SIZE;
    return field;
  }

private:
  enum : uint8_t { HDR_PROTECT = 0, HDR_TRACKS = 1, HDR_SIZE = 2, HDR_OPTIONS = 4 };
  enum : uint8_t { OPT_SINGLE_SIDED = 0x10, OPT_SINGLE_DENSITY = 0x40, OPT_ANY_DENSITY = 0x80 };
  enum : uint8_t {
    SYNC = 0xA1, MARK_ID = 0xFE, MARK_DELETED = 0xF8, MARK_DATA = 0xFB,
  };
  static constexpr uint8_t MAX_TRACKS = 96;
  static constexpr unsigned MAX_IDS = TABLE_SIZE / 2;
  static constexpr uint16_t DOUBLE_DENSITY = 0x8000, OFFSET_MASK = 0x3FFF;
  static constexpr uint16_t END = 0xFFFF;
  static constexpr unsigned DATA_MARK_WINDOW = 43;
  static constexpr unsigned MIN_SECTOR = 128;
  static constexpr uint8_t SIZE_CODE_MASK = 3;

  const uint8_t *_track;
  uint16_t _size;

  // The offset of a double-density ID mark, 0 for an entry that is not one,
  // or END past the last entry.
  uint16_t idAt(unsigned idx) const {
    uint16_t entry = _track[2 * idx] | _track[2 * idx + 1] << 8;
    uint16_t id = entry & OFFSET_MASK;

    if (!entry)
      return END;
    if (!(entry & DOUBLE_DENSITY) || id < TABLE_SIZE || id + ID_SIZE + 1 > _size
        || _track[id] != MARK_ID)
      return 0;
    return id;
  }

  bool idCrcGood(uint16_t id) const {
    uint16_t crc = CRC16_AFTER_SYNC;

    for (unsigned idx = 0; idx < ID_SIZE - 2 + 1; idx++)
      crc = crc16(crc, _track[id + idx]);
    return crc == (_track[id + ID_SIZE - 1] << 8 | _track[id + ID_SIZE]);
  }

  // Bytes from `position` until the head reaches `offset`.
  uint16_t ahead(uint16_t offset, uint16_t position) const {
    unsigned bytes = _size - TABLE_SIZE;

    return (offset - TABLE_SIZE + bytes - position % bytes) % bytes;
  }
};

#endif // DMKTRACK_H
