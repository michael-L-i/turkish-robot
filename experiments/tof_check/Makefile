# Sensor-only check firmware for the NUCLEO-L4R5ZI-P.  `make` builds, `make flash` programs.
# Reuses the CMSIS headers, startup code and linker script in firmware/vendor (read-only).

PLUGINS ?= /Applications/STM32CubeIDE.app/Contents/Eclipse/plugins
GCC_BIN ?= $(firstword $(wildcard $(PLUGINS)/*gnu-tools-for-stm32*/tools/bin))
PROGRAMMER ?= $(firstword $(wildcard $(PLUGINS)/*cubeprogrammer*/tools/bin/STM32_Programmer_CLI))
CC := $(GCC_BIN)/arm-none-eabi-gcc
SIZE := $(GCC_BIN)/arm-none-eabi-size

VENDOR := ../../firmware/vendor
BUILD := build
ELF := $(BUILD)/tof_check.elf

SOURCES := firmware/main.c $(VENDOR)/startup/system_stm32l4xx.c \
           $(VENDOR)/startup/startup_stm32l4r5zitxp.s
CFLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
          -std=c11 -Os -g -Wall -Wextra -ffunction-sections -fdata-sections \
          -DSTM32L4R5xx -I$(VENDOR)/cmsis
LDFLAGS := -T$(VENDOR)/startup/STM32L4R5ZITXP_FLASH.ld --specs=nano.specs --specs=nosys.specs \
           -Wl,--gc-sections -Wl,--no-warn-rwx-segments

$(ELF): $(SOURCES) Makefile
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(SOURCES) $(LDFLAGS) -o $@
	$(SIZE) $@

flash: $(ELF)
	$(PROGRAMMER) -c port=SWD mode=UR -w $(ELF) -v -rst

clean:
	rm -rf $(BUILD)

.PHONY: flash clean
