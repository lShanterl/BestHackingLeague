.PHONY: all upload upload-lora-test format format-check tidy check install-hooks test

TARGET := bhl
UF2 := build/$(TARGET).uf2
PICOTOOL := $(shell command -v picotool 2>/dev/null || echo $(HOME)/.pico-sdk/picotool/2.3.1/picotool/picotool)

SRCS := $(shell find src -type f \( -name '*.c' -o -name '*.cpp' -o -name '*.cc' \))
HDRS := $(shell find src -type f \( -name '*.h' -o -name '*.hpp' \))
ALL_FILES := $(SRCS) $(HDRS)
TIDY_SYS_INCS := $(shell arm-none-eabi-g++ -E -Wp,-v -x c++ /dev/null 2>&1 | awk '/include <\.\.\.> search starts here:/{f=1;next}/End of search list/{f=0}f{print "--extra-arg=-isystem" $$1}')

all:
	cmake -B build -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
	cmake --build build

upload: all
	@if [ -x "$(PICOTOOL)" ] && "$(PICOTOOL)" help load >/dev/null 2>&1 && "$(PICOTOOL)" load -fx "$(UF2)" 2>/dev/null; then \
		exit 0; \
	fi; \
	RPI_MOUNT=$$(find /run/media /media /mnt -maxdepth 3 -type d -name "RPI-RP2" 2>/dev/null | head -n 1); \
	if [ -z "$$RPI_MOUNT" ] && [ -e /dev/disk/by-label/RPI-RP2 ] && command -v udisksctl >/dev/null 2>&1; then \
		udisksctl mount -b /dev/disk/by-label/RPI-RP2 >/dev/null 2>&1 || true; \
		RPI_MOUNT=$$(find /run/media /media /mnt -maxdepth 3 -type d -name "RPI-RP2" 2>/dev/null | head -n 1); \
	fi; \
	if [ -n "$$RPI_MOUNT" ]; then \
		echo "Copying $(UF2) to $$RPI_MOUNT..."; \
		cp "$(UF2)" "$$RPI_MOUNT/"; \
	else \
		echo "Error: picotool failed (check USB permissions/udev rules) and no RPI-RP2 drive could be mounted." >&2; \
		echo "Hold BOOTSEL while plugging in the Pico, or add a udev rule for RP2040 USB (2e8a:0003)." >&2; \
		exit 1; \
	fi

upload-lora-test: all
	$(MAKE) upload UF2=build/lora_test.uf2

format:
ifneq ($(strip $(ALL_FILES)),)
	clang-format -i $(ALL_FILES)
endif

format-check:
ifneq ($(strip $(ALL_FILES)),)
	clang-format --dry-run --Werror $(ALL_FILES)
endif

tidy:
	@if [ ! -f build/compile_commands.json ]; then \
		cmake -B build -DCMAKE_EXPORT_COMPILE_COMMANDS=ON; \
	fi
ifneq ($(strip $(SRCS)),)
	clang-tidy -p build --header-filter='^.*/src/.*' --extra-arg=--target=arm-none-eabi --extra-arg=-w $(TIDY_SYS_INCS) $(SRCS)
endif

check: format-check tidy

test:
	@mkdir -p build
	g++ -std=c++17 -O2 -Wall -Wextra -Wconversion -Wshadow -Werror -Isrc/include tests/display_driver_test.cpp -o build/display_driver_test
	./build/display_driver_test
	g++ -std=c++17 -O2 -Wall -Wextra -Wconversion -Wshadow -Werror -Isrc/include tests/mpu6050_driver_test.cpp -o build/mpu6050_driver_test
	./build/mpu6050_driver_test
	g++ -std=c++17 -O2 -Wall -Wextra -Wconversion -Wshadow -Werror -Isrc/include tests/lora_driver_test.cpp -o build/lora_driver_test
	./build/lora_driver_test

install-hooks:
	chmod +x .githooks/pre-commit
	git config core.hooksPath .githooks
	@echo "Git pre-commit hook installed."
