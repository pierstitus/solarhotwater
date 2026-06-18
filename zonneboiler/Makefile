# FQBN for your board (overriden by sketch.yaml if present)
FQBN := m5stack:esp32:m5stack_tab5

# Board options
BOARD_OPTIONS_DEBUG :=   "CPUFreq=360,FlashMode=qio,FlashFreq=80,FlashSize=16M,PartitionScheme=default,DebugLevel=debug,CDCOnBoot=cdc,USBMode=hwcdc,PSRAM=enabled"
BOARD_OPTIONS_RELEASE := "CPUFreq=360,FlashMode=qio,FlashFreq=80,FlashSize=16M,PartitionScheme=default,DebugLevel=none,CDCOnBoot=cdc,USBMode=hwcdc,PSRAM=enabled"

# Serial port (change if needed)
PORT := /dev/ttyACM0

# Build dirs
BUILD_DEBUG := build/debug
BUILD_RELEASE := build/release

# Arduino CLI executable
ARDUINO_CLI := arduino-cli

# LittleFS tools
# mklittlefs is installed alongside the m5stack core — version numbers resolved dynamically
MKLITTLEFS := $(firstword $(wildcard $(HOME)/.arduino15/packages/m5stack/tools/mklittlefs/*/mklittlefs))
ESPTOOL    := $(firstword $(wildcard $(HOME)/.arduino15/packages/m5stack/tools/esptool_py/*/esptool.py))

# Filesystem source folder (the 'data' dir next to your .ino)
DATA_DIR   := data
FS_IMAGE   := build/littlefs.bin

# LittleFS partition settings — must match your partition scheme
# offset and size can be read from the partition CSV
# For 16MB flash with 'default_16MB' scheme:
FS_OFFSET  := 0xc90000
FS_SIZE    := 0x360000   # 3.5MB — adjust to match your partition table
BLOCK_SIZE := 4096
PAGE_SIZE  := 256

# Default build release
all: release

debug:
	$(ARDUINO_CLI) compile \
		--fqbn $(FQBN) \
		--build-path $(BUILD_DEBUG) \
		--board-options $(BOARD_OPTIONS_DEBUG) \
		--optimize-for-debug \
		--verbose

release:
	$(ARDUINO_CLI) compile \
		--fqbn $(FQBN) \
		--build-path $(BUILD_RELEASE) \
		--board-options $(BOARD_OPTIONS_RELEASE) \
		--verbose

upload-debug: debug
	$(ARDUINO_CLI) upload \
		-p $(PORT) \
		--fqbn $(FQBN) \
		--input-dir $(BUILD_DEBUG)

upload-release: release
	$(ARDUINO_CLI) upload \
		-p $(PORT) \
		--fqbn $(FQBN) \
		--input-dir $(BUILD_RELEASE)

monitor:
	$(ARDUINO_CLI) monitor -p $(PORT) -c baudrate=115200,dtr=off,rts=off

clean:
	rm -rf build

# --- LittleFS filesystem targets ---

# Build the LittleFS image from the data/ folder
littlefs: $(FS_IMAGE)

$(FS_IMAGE): $(DATA_DIR)
	mkdir -p build
	$(MKLITTLEFS) \
		--create $(DATA_DIR) \
		--size $(FS_SIZE) \
		--block $(BLOCK_SIZE) \
		--page $(PAGE_SIZE) \
		$(FS_IMAGE)
	@echo "LittleFS image built: $(FS_IMAGE)"

# Upload the LittleFS image to the board
upload-littlefs: $(FS_IMAGE)
	python3 $(ESPTOOL) \
		--chip esp32p4 \
		--port $(PORT) \
		--baud 921600 \
		write_flash \
		$(FS_OFFSET) $(FS_IMAGE)
	@echo "LittleFS image uploaded at offset $(FS_OFFSET)"


.PHONY: all debug release upload-debug upload-release clean monitor \
        littlefs upload-littlefs
