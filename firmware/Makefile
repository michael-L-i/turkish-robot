# Nucleo firmware for the NUCLEO-L4R5ZI-P. The programs share common/:
#
#   make                     build the wired ice-cream game (APP=ice_cream, the default)
#   make APP=ice_cream_wireless KILL=bench   the ice-cream game for the wireless sensor on the hand
#   make APP=tap_test        build the earlier tap test
#   make APP=proximity_retract KILL=bench   retract when the wireless sensor sees something close;
#                            KILL=bench reads a normally-open button as the kill switch (bench only; make clean when changing it)
#   make flash               program the Nucleo over its ST-Link USB port
#   make test                run the programs' hardware-independent checks on this computer
#
# The compiler and programmer are the ones bundled with STM32CubeIDE.

APP ?= ice_cream

CUBEIDE ?= /Applications/STM32CubeIDE.app/Contents/Eclipse/plugins
GCC_BIN ?= $(firstword $(wildcard $(CUBEIDE)/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin))
PROGRAMMER ?= $(firstword $(wildcard $(CUBEIDE)/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.*/tools/bin/STM32_Programmer_CLI))
CC := $(GCC_BIN)/arm-none-eabi-gcc
SIZE := $(GCC_BIN)/arm-none-eabi-size

BUILD := build/$(APP)

# These reuse the wired ice-cream game's motion smoothing.
ifneq ($(filter $(APP),proximity_retract wave ice_cream_wireless),)
EXTRA_SOURCES := ice_cream/slew.c
EXTRA_INC := -Iice_cream
endif
KILL_FLAG := $(if $(filter bench,$(KILL)),-DKILL_BENCH_NO=1)
TARGET := $(BUILD)/$(APP).elf

SOURCES := $(wildcard $(APP)/*.c) $(wildcard common/*.c) $(EXTRA_SOURCES)
VENDOR := $(wildcard vendor/hal/Src/*.c) vendor/startup/system_stm32l4xx.c \
          vendor/startup/syscalls.c vendor/startup/sysmem.c vendor/startup/startup_stm32l4r5zitxp.s
OBJECTS := $(patsubst %,$(BUILD)/%.o,$(SOURCES) $(VENDOR))
HEADERS := $(wildcard $(APP)/*.h) $(wildcard common/*.h)

ARCH := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS := $(ARCH) -std=gnu11 -Os -g -ffunction-sections -fdata-sections \
          -DSTM32L4R5xx -DUSE_HAL_DRIVER -I$(APP) -Icommon $(EXTRA_INC) $(KILL_FLAG) -Ivendor/cmsis -Ivendor/hal/Inc -Ivendor/hal/Inc/Legacy
LDFLAGS := $(ARCH) -Tvendor/startup/STM32L4R5ZITXP_FLASH.ld --specs=nano.specs --specs=nosys.specs \
           -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(APP).map

all: $(TARGET)

$(TARGET): $(OBJECTS)
	$(CC) $(LDFLAGS) $^ -lm -o $@
	$(SIZE) $@

$(BUILD)/vendor/%.o: vendor/%
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.c.o: %.c $(HEADERS)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -Wall -Wextra -c $< -o $@

# The parts with no hardware access are compiled natively and checked.
HOST := cc -std=c11 -Wall -Wextra -Icommon
test:
	@mkdir -p build
	$(HOST) -Iice_cream tests/test_ice_cream.c ice_cream/evade.c ice_cream/slew.c -lm -o build/test_ice_cream
	build/test_ice_cream
	$(HOST) -Iice_cream_wireless -Iice_cream -Itap_test tests/test_ice_cream_wireless.c ice_cream_wireless/tease.c ice_cream/slew.c tap_test/kinematics.c -lm -o build/test_ice_cream_wireless
	build/test_ice_cream_wireless
	$(HOST) -Itap_test tests/test_tap_test.c tap_test/kinematics.c tap_test/hand.c common/feetech.c -lm -o build/test_tap_test
	build/test_tap_test

flash: $(TARGET)
	"$(PROGRAMMER)" -c port=SWD -w $(TARGET) -v -rst

clean:
	rm -rf build

.PHONY: all test flash clean
