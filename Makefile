BOARD ?= picorom_msx

ifeq ($(BOARD),coco_proto_260402)
  # FujiDOS 1.3 release, RichStephens/fujidos-coco
  ROM_IMAGE = fujidos.rom
else ifeq ($(BOARD),isa_proto_260402)
  # The option ROM: FujiNetWIFI/fujinet-msdos option-rom/
  ROM_IMAGE = fujiisa.rom
else ifeq ($(BOARD),picorom_coco)
  ROM_IMAGE = hdbdw3bc3.rom
else
  ROM_IMAGE = config-msx.rom
endif

BUILD_DIR = build/$(BOARD)
BUILD_MAKE = $(BUILD_DIR)/Makefile
FIRMWARE = fujiversal_$(BOARD).uf2

MSX_DIR = msxio
ROM_CFILES = $(addprefix $(MSX_DIR)/src/,main.c)
ROM_AFILES = $(addprefix $(MSX_DIR)/src/,portio.s timeout.s)
ROM_H = $(BUILD_DIR)/rom.h
UF2_BINARY = $(BUILD_DIR)/fujiversal_$(BOARD).uf2

SRC = main.cpp board_defs.h setup_sm.cpp setup_sm.h FujiBusPacket.cpp	\
      FujiBusPacket.h UserROM.h UserROM.cpp RingBuffer.h Mapper.h Subslot.h BoardDiskController.h	\
      DiskController.h CoCoDiskController.h DummyDiskController.h		\
      WD1773.h WD1773.cpp SectorLink.h SectorCache.h CoCoSDC.h DMKTrack.h CRC16.h		\
      fujiDeviceID.h fujiCommandID.h							\
      ISACard.h ISACard.cpp ISAROM.h							\
      diag_uart.cpp diag_uart.h $(ROM_H)

$(BUILD_DIR)/$(FIRMWARE): $(SRC) $(BUILD_MAKE)
	defoogi make -C $(BUILD_DIR)

$(BUILD_MAKE): CMakeLists.txt boards/$(BOARD).pio
	defoogi cmake -B $(BUILD_DIR) -DBOARD=$(BOARD)

upload: $(BUILD_DIR)/$(FIRMWARE)
	defoogi sudo picotool load -v -x $(UF2_BINARY) -f

picorom_msx picorom_coco msxrp2350 msx_proto_260402 coco_proto_260402 isa_proto_260402:
	$(MAKE) BOARD=$@

all: $(BOARD)

clean:
	rm -rf build

TEST_DIR = build/tests

.PHONY: tests
tests:
	mkdir -p $(TEST_DIR)
	$(CXX) -std=c++20 -Wall -Wextra -O2 -o $(TEST_DIR)/wd1773_test tests/wd1773_test.cpp WD1773.cpp
	$(CXX) -std=c++20 -Wall -Wextra -O2 -o $(TEST_DIR)/sectorlink_test tests/sectorlink_test.cpp
	$(CXX) -std=c++20 -Wall -Wextra -O2 -o $(TEST_DIR)/cocosdc_test tests/cocosdc_test.cpp
	$(CXX) -std=c++20 -Wall -Wextra -O2 -o $(TEST_DIR)/ringbuffer_test tests/ringbuffer_test.cpp
	$(CXX) -std=c++20 -Wall -Wextra -O2 -o $(TEST_DIR)/isarom_test tests/isarom_test.cpp
	$(TEST_DIR)/wd1773_test
	$(TEST_DIR)/sectorlink_test
	$(TEST_DIR)/cocosdc_test
	$(TEST_DIR)/ringbuffer_test
	$(TEST_DIR)/isarom_test

# Don't leave a truncated target behind when a recipe fails
.DELETE_ON_ERROR:

$(ROM_H): $(ROM_IMAGE) | $(BUILD_DIR)
	defoogi xxd -i -n disk_rom $< > $@

$(ROM_IMAGE): $(ROM_CFILES) $(ROM_AFILES)
	defoogi make -C $(MSX_DIR)

$(BUILD_DIR):
	mkdir -p $@
