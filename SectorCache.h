#ifndef SECTORCACHE_H
#define SECTORCACHE_H

#include <cstdint>
#include <cstring>

// Sectors read ahead of raw requests, in a few runs of consecutive sectors,
// so that software reading several parts of an image in turn does not make
// the host seek each time. Every change of run is a seek, so reading ahead
// stays with the run last fetched for until it is full. No hardware access.
class SectorCache {
public:
  static constexpr unsigned SECTOR_SIZE = 256;
  static constexpr unsigned RUNS = 4;
  static constexpr unsigned RUN_SECTORS = 32;
  // A run is topped up once it holds no more than this many sectors.
  static constexpr unsigned LOW_WATER = 8;

  void forget() {
    for (Run &run : _runs)
      run.count = 0;
    _filling = nullptr;
  }

  void forget(uint8_t drive) {
    for (Run &run : _runs)
      if (run.drive == drive)
        run.count = 0;
    _filling = nullptr;
  }

  // Copies the sector to `out` if it is held, and drops those before it.
  bool read(uint8_t drive, uint32_t lsn, uint8_t out[SECTOR_SIZE]) {
    for (Run &run : _runs) {
      uint32_t offset = lsn - run.base;

      if (!run.count || run.drive != drive || offset >= run.count)
        continue;
      run.first = (run.first + offset) % RUN_SECTORS;
      run.base = lsn;
      run.count -= offset;
      run.used = ++_clock;
      memcpy(out, run.data[run.first], SECTOR_SIZE);
      return true;
    }
    return false;
  }

  // Takes a sector that had to be fetched. It extends the run it follows,
  // or else starts a new one in place of the run least recently read.
  void store(uint8_t drive, uint32_t lsn, const uint8_t data[SECTOR_SIZE]) {
    Run *run = nullptr;

    for (Run &each : _runs)
      if (each.count && each.drive == drive && each.base + each.count == lsn)
        run = &each;
    if (!run) {
      run = &_runs[0];
      for (Run &each : _runs)
        if (!each.count || (run->count && each.used < run->used))
          run = &each;
      run->drive = drive;
      run->base = lsn;
      run->first = 0;
      run->count = 0;
    }
    else if (run->count == RUN_SECTORS) {
      run->first = (run->first + 1) % RUN_SECTORS;
      run->base++;
      run->count--;
    }
    _filling = run;
    run->ended = false;
    run->used = ++_clock;
    memcpy(run->data[(run->first + run->count++) % RUN_SECTORS], data, SECTOR_SIZE);
  }

  // The next sector to read ahead, if any. It goes to slot(), and
  // fetched() must follow before any other call.
  bool wants(uint8_t &drive, uint32_t &lsn) {
    if (_filling && (_filling->count == RUN_SECTORS || _filling->ended))
      _filling = nullptr;
    if (!_filling)
      for (Run &run : _runs)
        if (run.count && run.count <= LOW_WATER && !run.ended
            && (!_filling || run.used > _filling->used))
          _filling = &run;
    if (!_filling)
      return false;
    drive = _filling->drive;
    lsn = _filling->base + _filling->count;
    return true;
  }

  uint8_t *slot() {
    return _filling->data[(_filling->first + _filling->count) % RUN_SECTORS];
  }

  void fetched(bool readable) {
    if (readable)
      _filling->count++;
    else
      _filling->ended = true;
  }

private:
  struct Run {
    uint8_t drive = 0;
    bool ended = false;   // the host refused the sector after the last
    uint32_t base = 0;
    unsigned first = 0, count = 0;
    uint32_t used = 0;
    uint8_t data[RUN_SECTORS][SECTOR_SIZE];
  };

  Run _runs[RUNS];
  Run *_filling = nullptr;
  uint32_t _clock = 0;
};

#endif // SECTORCACHE_H
