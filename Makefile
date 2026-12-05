.PHONY: all upload format format-check tidy check install-hooks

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
	@if [ -x "$(PICOTOOL)" ] && "$(PICOTOOL)" help load >/dev/null 2>&1; then \
		"$(PICOTOOL)" load -fx "$(UF2)"; \
	else \
		RPI_MOUNT=$$(find /run/media /media /mnt -maxdepth 2 -type d -name "RPI-RP2" 2>/dev/null | head -n 1); \
		if [ -n "$$RPI_MOUNT" ]; then \
			echo "Copying $(UF2) to $$RPI_MOUNT..."; \
			cp "$(UF2)" "$$RPI_MOUNT/"; \
		else \
			echo "Error: picotool (with USB support) not found and no RPI-RP2 drive mounted." >&2; \
			echo "Hold BOOTSEL while plugging in the Pico, or install picotool." >&2; \
			exit 1; \
		fi; \
	fi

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

install-hooks:
	chmod +x .githooks/pre-commit
	git config core.hooksPath .githooks
	@echo "Git pre-commit hook installed."
