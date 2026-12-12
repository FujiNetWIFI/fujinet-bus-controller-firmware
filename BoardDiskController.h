#ifndef BOARDDISKCONTROLLER_H
#define BOARDDISKCONTROLLER_H

// Include once, from main.cpp, after board_defs.h. A board gets the disk
// controller by defining HALT_PIN, NMI_PIN, DISK_LATCH and FDC_BASE in its
// .pio file and building WD1773.cpp (see CMakeLists.txt).

#ifdef HALT_PIN
#include "CoCoDiskController.h"
#define HAS_DISK_CONTROLLER
using BoardDiskController = CoCoDiskController;
#else
#include "DummyDiskController.h"
using BoardDiskController = DummyDiskController;
#endif

#endif // BOARDDISKCONTROLLER_H
