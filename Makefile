SHELL := /usr/bin/bash
.ONESHELL:
.SHELLFLAGS := -e -o pipefail -c

# Override these on the command line when using another ESP-IDF installation,
# build directory, serial device, or baud rate:
#
#   make flash PORT=/dev/ttyUSB1
#   make monitor BAUD=115200
IDF_ACTIVATE ?= $(HOME)/.espressif/tools/activate_idf_v6.0.1.sh

# PROFILE=bench (default) builds the bench network, esp32_wifi, from the
# project sdkconfig. PROFILE=field builds the field network, AgroLine-GNSS
# (sdkconfig.field), in its own build directory with its own sdkconfig, so
# the two never share configuration:
#
#   make build PROFILE=field
PROFILE ?= bench
ifeq ($(PROFILE),field)
BUILD_DIR ?= build-field
CMAKE_PROFILE_ARGS = -DSDKCONFIG="$(abspath $(BUILD_DIR))/sdkconfig" -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.field"
TEST_WIFI_SSID ?= AgroLine-GNSS
TEST_WIFI_PASSWORD ?= agroline123
else ifeq ($(PROFILE),bench)
CMAKE_PROFILE_ARGS =
else
$(error PROFILE must be bench or field)
endif

BUILD_DIR ?= build
TEST_BUILD_ROOT ?= $(BUILD_DIR)/hardware-tests
TEST_BASE_URL ?= http://192.168.4.1
TEST_WIFI_SSID ?= esp32_wifi
TEST_WIFI_PASSWORD ?= esp32stream
TEST_WIFI_IFACE ?= wlan0
TEST_PROGRESS ?= auto
TEST_EXTRA_ARGS ?=
PORT ?= /dev/ttyUSB0
BAUD ?=

ifneq ($(strip $(BAUD)),)
SERIAL_ENV := ESPPORT="$(PORT)" ESPBAUD="$(BAUD)"
else
SERIAL_ENV := ESPPORT="$(PORT)"
endif

ifeq ($(origin PORT), file)
TEST_PORT_ARG :=
else
TEST_PORT_ARG := --port "$(PORT)"
endif

ifneq ($(strip $(BAUD)),)
TEST_BAUD_ARG := --baud "$(BAUD)"
else
TEST_BAUD_ARG :=
endif

TEST_ENV := ESP_TEST_BASE_URL="$(TEST_BASE_URL)" ESP_TEST_WIFI_SSID="$(TEST_WIFI_SSID)" ESP_TEST_WIFI_PASSWORD="$(TEST_WIFI_PASSWORD)" ESP_TEST_WIFI_IFACE="$(TEST_WIFI_IFACE)" ESP_TEST_PROGRESS="$(TEST_PROGRESS)"

.PHONY: help configure build flash monitor flash-monitor factory-reset menuconfig size clean merge-bin flash-merged test-hardware-builds test-hardware-boot test-hardware-no-wifi test-hardware-wifi test-hardware-manual-wifi test-hardware test-hardware-batch test-harware

help:
	@printf '%s\n' \
		'make build                  Configure when needed and compile firmware' \
		'make flash                  Build and flash using PORT=/dev/ttyUSB0' \
		'make monitor                Open the interactive serial monitor' \
		'make flash-monitor          Flash, then open the serial monitor' \
		'make factory-reset          Erase OTA selection data and boot factory firmware' \
		'make clean                  Remove the build directory' \
		'make merge-bin              Combine bootloader, partition table, otadata, and app into one image' \
		'make flash-merged           Build the merged image and flash it in a single write' \
		'make test-hardware-builds   Build factory-test and OTA test firmware variants only' \
		'make test-hardware-boot     Flash factory-test and verify first UART boot only' \
		'make test-hardware-no-wifi  Flash and verify tasks only, skip all Wi-Fi steps' \
		'make test-hardware-wifi     Flash, connect Wi-Fi, verify NMEA over Wi-Fi, no OTA' \
		'make test-hardware-manual-wifi Full test, but assume host Wi-Fi is already connected' \
		'make test-hardware          Flash over UART, verify logs, OTA, and GNSS paths' \
		'make test-hardware-batch    Flash and test each ESP until Ctrl+C, then print summary' \
		'make menuconfig             Open ESP-IDF configuration UI' \
		'make size                   Print firmware size information' \
		'make build PROFILE=field    Field network AgroLine-GNSS, built in build-field/' \
		'' \
		'Overrides:' \
		'  make flash PORT=/dev/ttyUSB1' \
		'  make monitor BAUD=115200' \
		'  make test-hardware PORT=/dev/ttyUSB1 TEST_BASE_URL=http://192.168.4.1'

configure: $(BUILD_DIR)/build.ninja

$(BUILD_DIR)/build.ninja: CMakeLists.txt main/CMakeLists.txt main/Kconfig.projbuild
	source "$(IDF_ACTIVATE)"
	cmake -S . -B "$(BUILD_DIR)" -G Ninja $(CMAKE_PROFILE_ARGS)

build: configure
	source "$(IDF_ACTIVATE)"
	ninja -C "$(BUILD_DIR)"

flash: configure
	source "$(IDF_ACTIVATE)"
	$(SERIAL_ENV) ninja -C "$(BUILD_DIR)" flash

monitor: configure
	source "$(IDF_ACTIVATE)"
	$(SERIAL_ENV) ninja -C "$(BUILD_DIR)" serial-monitor

flash-monitor: flash
	source "$(IDF_ACTIVATE)"
	$(SERIAL_ENV) ninja -C "$(BUILD_DIR)" serial-monitor

# This keeps the factory application intact and only clears ESP-IDF's OTA
# selection state. Use it over USB when a remotely uploaded image misbehaves.
factory-reset: configure
	source "$(IDF_ACTIVATE)"
	$(SERIAL_ENV) ninja -C "$(BUILD_DIR)" erase-otadata

menuconfig: configure
	source "$(IDF_ACTIVATE)"
	ninja -C "$(BUILD_DIR)" menuconfig

size: configure
	source "$(IDF_ACTIVATE)"
	ninja -C "$(BUILD_DIR)" size

clean:
	rm -rf "$(BUILD_DIR)"

# The normal `flash` target already writes the bootloader, partition table,
# OTA selection data, and app image in one esptool session, but as four
# separate offset/file writes. merge-bin flattens those four pieces into one
# image (build/merged-binary.bin) for tools that want a single artifact.
merge-bin: build
	source "$(IDF_ACTIVATE)"
	ninja -C "$(BUILD_DIR)" merge-bin

flash-merged: merge-bin
	source "$(IDF_ACTIVATE)"
	python -m esptool --chip esp32 -p "$(PORT)" $(if $(strip $(BAUD)),-b "$(BAUD)",) write-flash 0x0 "$(BUILD_DIR)/merged-binary.bin"

test-hardware-builds:
	@mkdir -p "$(TEST_BUILD_ROOT)/logs"
	source "$(IDF_ACTIVATE)" > "$(TEST_BUILD_ROOT)/logs/idf-activate.log" 2>&1
	$(TEST_ENV) python3 tools/hardware_ota_test.py --build-root "$(TEST_BUILD_ROOT)" $(TEST_EXTRA_ARGS) --build-only

test-hardware-boot:
	@mkdir -p "$(TEST_BUILD_ROOT)/logs"
	source "$(IDF_ACTIVATE)" > "$(TEST_BUILD_ROOT)/logs/idf-activate.log" 2>&1
	$(TEST_ENV) python3 tools/hardware_ota_test.py --build-root "$(TEST_BUILD_ROOT)" $(TEST_EXTRA_ARGS) --skip-ota --skip-wifi $(TEST_PORT_ARG) $(TEST_BAUD_ARG)

test-hardware-no-wifi:
	@mkdir -p "$(TEST_BUILD_ROOT)/logs"
	source "$(IDF_ACTIVATE)" > "$(TEST_BUILD_ROOT)/logs/idf-activate.log" 2>&1
	$(TEST_ENV) python3 tools/hardware_ota_test.py --build-root "$(TEST_BUILD_ROOT)" $(TEST_EXTRA_ARGS) --skip-wifi $(TEST_PORT_ARG) $(TEST_BAUD_ARG)

test-hardware-wifi:
	@mkdir -p "$(TEST_BUILD_ROOT)/logs"
	source "$(IDF_ACTIVATE)" > "$(TEST_BUILD_ROOT)/logs/idf-activate.log" 2>&1
	$(TEST_ENV) python3 tools/hardware_ota_test.py --build-root "$(TEST_BUILD_ROOT)" $(TEST_EXTRA_ARGS) --skip-ota $(TEST_PORT_ARG) $(TEST_BAUD_ARG)

test-hardware-manual-wifi:
	@mkdir -p "$(TEST_BUILD_ROOT)/logs"
	source "$(IDF_ACTIVATE)" > "$(TEST_BUILD_ROOT)/logs/idf-activate.log" 2>&1
	$(TEST_ENV) python3 tools/hardware_ota_test.py --build-root "$(TEST_BUILD_ROOT)" $(TEST_EXTRA_ARGS) --no-manage-wifi $(TEST_PORT_ARG) $(TEST_BAUD_ARG)

test-hardware:
	@mkdir -p "$(TEST_BUILD_ROOT)/logs"
	source "$(IDF_ACTIVATE)" > "$(TEST_BUILD_ROOT)/logs/idf-activate.log" 2>&1
	$(TEST_ENV) python3 tools/hardware_ota_test.py --build-root "$(TEST_BUILD_ROOT)" $(TEST_EXTRA_ARGS) $(TEST_PORT_ARG) $(TEST_BAUD_ARG)

test-hardware-batch:
	@mkdir -p "$(TEST_BUILD_ROOT)/logs"
	source "$(IDF_ACTIVATE)" > "$(TEST_BUILD_ROOT)/logs/idf-activate.log" 2>&1
	$(TEST_ENV) python3 tools/hardware_ota_test.py --build-root "$(TEST_BUILD_ROOT)" $(TEST_EXTRA_ARGS) --batch $(TEST_PORT_ARG) $(TEST_BAUD_ARG)

test-harware: test-hardware
