# Standalone Makefile for USB-I2S_Bridge (STM32F411CEU6)
# Coexists with STM32CubeIDE (.cproject / Debug/) by building into build/.

TARGET       := USB-I2S_Bridge
BUILD_DIR    := build
TOOLCHAIN    ?= arm-none-eabi-
CC           := $(TOOLCHAIN)gcc
CXX          := $(TOOLCHAIN)g++
AS           := $(TOOLCHAIN)gcc
SIZE         := $(TOOLCHAIN)size
NM           := $(TOOLCHAIN)nm
OBJCOPY      := $(TOOLCHAIN)objcopy

HOST_CXX     ?= g++
HOST_CXXFLAGS ?= -std=c++14 -O2 -g -Wall -Wextra -Werror

# Portable shell helpers (Linux / macOS / MSYS2 / native Windows cmd.exe)
ifeq ($(OS),Windows_NT)
  ifdef MSYSTEM
    MKDIR_P = mkdir -p $(1)
    RM_RF   = rm -rf $(1)
  else
    MKDIR_P = cmd /c "mkdir $(subst /,\,$(patsubst %/,%,$(1))) 2>nul || ver >nul"
    RM_RF   = cmd /c "if exist $(subst /,\,$(patsubst %/,%,$(1))) rmdir /s /q $(subst /,\,$(patsubst %/,%,$(1)))"
  endif
else
  MKDIR_P = mkdir -p $(1)
  RM_RF   = rm -rf $(1)
endif

# MCU / FPU / ABI flags (matching STM32CubeIDE Debug configuration)
MCU_FLAGS := -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb
OPT_FLAGS ?= -O0 -g3

DEFS := \
	-DDEBUG \
	-DUSE_HAL_DRIVER \
	-DSTM32F411xE

INCLUDES := \
	-ICore/Inc \
	-isystem Drivers/STM32F4xx_HAL_Driver/Inc \
	-isystem Drivers/STM32F4xx_HAL_Driver/Inc/Legacy \
	-isystem Drivers/CMSIS/Device/ST/STM32F4xx/Include \
	-isystem Drivers/CMSIS/Include \
	-isystem Middlewares/Third_Party/tinyusb/src

COMMON_FLAGS := $(MCU_FLAGS) $(OPT_FLAGS) $(DEFS) $(INCLUDES) \
	-ffunction-sections -fdata-sections --specs=nano.specs

# Auto-discover sources so new Core/Src files require no Makefile edits
CORE_CPP_SRCS := $(sort $(wildcard Core/Src/*.cpp))
CORE_C_SRCS   := $(sort $(wildcard Core/Src/*.c))
ASM_SRCS      := Core/Startup/startup_stm32f411ceux.s

HAL_C_SRCS    := $(sort $(wildcard Drivers/STM32F4xx_HAL_Driver/Src/*.c))
TUSB_C_SRCS   := \
	Middlewares/Third_Party/tinyusb/src/tusb.c \
	Middlewares/Third_Party/tinyusb/src/common/tusb_fifo.c \
	Middlewares/Third_Party/tinyusb/src/device/usbd.c \
	Middlewares/Third_Party/tinyusb/src/class/audio/audio_device.c \
	Middlewares/Third_Party/tinyusb/src/portable/synopsys/dwc2/dcd_dwc2.c \
	Middlewares/Third_Party/tinyusb/src/portable/synopsys/dwc2/dwc2_common.c

THIRD_PARTY_C_SRCS := $(HAL_C_SRCS) $(TUSB_C_SRCS)

OBJS := \
	$(patsubst %.cpp,$(BUILD_DIR)/%.o,$(CORE_CPP_SRCS)) \
	$(patsubst %.c,$(BUILD_DIR)/%.o,$(CORE_C_SRCS)) \
	$(patsubst %.c,$(BUILD_DIR)/%.o,$(THIRD_PARTY_C_SRCS)) \
	$(patsubst %.s,$(BUILD_DIR)/%.o,$(ASM_SRCS))

DEPS := $(OBJS:.o=.d)

# Strict warnings on user C++ sources; standard warnings on HAL / TinyUSB
CORE_CXXFLAGS := $(COMMON_FLAGS) -std=gnu++14 -fno-exceptions -fno-rtti \
	-fno-use-cxa-atexit -Wall -Wextra -Werror -Wno-missing-field-initializers
CORE_CFLAGS   := $(COMMON_FLAGS) -std=gnu11 -Wall
VENDOR_CFLAGS := $(COMMON_FLAGS) -std=gnu11 -Wall
ASFLAGS       := $(MCU_FLAGS) -g3 -x assembler-with-cpp

LDSCRIPT := STM32F411CEUX_FLASH.ld
LDFLAGS  := $(MCU_FLAGS) -T$(LDSCRIPT) --specs=nosys.specs --specs=nano.specs \
	-Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref \
	-Wl,--gc-sections -Wl,--print-memory-usage -static
LDLIBS   := -Wl,--start-group -lc -lm -lstdc++ -lsupc++ -Wl,--end-group

ELF := $(BUILD_DIR)/$(TARGET).elf
BIN := $(BUILD_DIR)/$(TARGET).bin
HEX := $(BUILD_DIR)/$(TARGET).hex

.PHONY: all firmware check-symbols test clean

all: firmware

firmware: $(ELF) $(BIN) $(HEX)
	$(SIZE) $(ELF)

$(ELF): $(OBJS) $(LDSCRIPT)
	@$(call MKDIR_P,$(dir $@))
	$(CXX) -o $@ $(OBJS) $(LDFLAGS) $(LDLIBS)

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

$(HEX): $(ELF)
	$(OBJCOPY) -O ihex $< $@

$(BUILD_DIR)/Core/Src/%.o: Core/Src/%.cpp
	@$(call MKDIR_P,$(dir $@))
	$(CXX) $(CORE_CXXFLAGS) -MMD -MP -MF $(@:.o=.d) -c $< -o $@

$(BUILD_DIR)/Core/Src/%.o: Core/Src/%.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) $(CORE_CFLAGS) -MMD -MP -MF $(@:.o=.d) -c $< -o $@

$(BUILD_DIR)/%.o: %.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) $(VENDOR_CFLAGS) -MMD -MP -MF $(@:.o=.d) -c $< -o $@

$(BUILD_DIR)/%.o: %.s
	@$(call MKDIR_P,$(dir $@))
	$(AS) $(ASFLAGS) -c $< -o $@

# Verify audio_resampler.o pulls in no soft-float double (__aeabi_d*) or libm calls
check-symbols: $(BUILD_DIR)/Core/Src/audio_resampler.o
	@echo "Checking undefined symbols in $< ..."
	@sh -c 'syms=$$($(NM) -u "$<" | grep -E "(__aeabi_d|(^|[^a-zA-Z0-9_])(sin|cos|tan|pow|log|exp|sqrt)f?$$)" || true); \
	if [ -n "$$syms" ]; then \
		echo "ERROR: Forbidden soft-double or libm symbols found in $<:"; \
		echo "$$syms"; \
		exit 1; \
	fi; \
	echo "OK: No soft-double or libm symbols in $<."'

# Host C++ unit tests (runs on Linux/macOS/MSYS2 g++ without hardware)
HOST_TEST_BIN := $(BUILD_DIR)/host_tests
HOST_TEST_SRCS := \
	tests/test_main.cpp \
	tests/test_audio_ring_buffer.cpp \
	tests/test_audio_resampler.cpp \
	tests/test_link_sync_and_volume.cpp \
	Core/Src/audio_resampler.cpp \
	Core/Src/link_sync.cpp \
	Core/Src/volume_curve.cpp

test:
	@$(call MKDIR_P,$(BUILD_DIR))
	$(HOST_CXX) $(HOST_CXXFLAGS) -Itests -ICore/Inc $(HOST_TEST_SRCS) -o $(HOST_TEST_BIN) -lm
	./$(HOST_TEST_BIN)

clean:
	@$(call RM_RF,$(BUILD_DIR))

-include $(DEPS)
