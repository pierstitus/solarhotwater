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


.PHONY: all debug release upload-debug upload-release clean monitor
