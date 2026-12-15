# STM32F103C8T6 Firmware Makefile (SPL + arm-none-eabi-gcc)

TARGET      := stm32-virtual-scope
BUILD_DIR   := build

# Toolchain prefix (override with TOOLCHAIN_BIN=/path/to/bin/ if not on PATH)
TOOLCHAIN_BIN ?=
CC      := $(TOOLCHAIN_BIN)arm-none-eabi-gcc
AS      := $(TOOLCHAIN_BIN)arm-none-eabi-gcc -x assembler-with-cpp
OBJCOPY := $(TOOLCHAIN_BIN)arm-none-eabi-objcopy
SIZE    := $(TOOLCHAIN_BIN)arm-none-eabi-size

# Flasher (pyOCD via Python launcher on Windows; override with PYOCD=pyocd on Linux/macOS)
PYOCD        ?= py -3.12 -m pyocd
PYOCD_TARGET ?= stm32f103c8
PYOCD_PACK   ?= C:/Keil_v5/ARM/Pack/.Download/Keil.STM32F1xx_DFP.2.2.0.pack
PYOCD_FLAGS  := $(if $(wildcard $(PYOCD_PACK)),--pack $(PYOCD_PACK),)

# MCU & Defines
CPU     := -mcpu=cortex-m3 -mthumb
DEFS    := -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER -DHSE_VALUE=8000000

# Include directories
INCLUDES := \
	-Iinc \
	-Ilib/CMSIS/CoreSupport \
	-Ilib/CMSIS/DeviceSupport \
	-Ilib/STM32F10x_StdPeriph_Driver/inc \
	-Ilib/FreeRTOS/include \
	-Ilib/FreeRTOS/portable/GCC/ARM_CM3

# Source files (add more SPL drivers here as needed)
C_SOURCES := \
	src/main.c \
	src/stm32f10x_it.c \
	src/syscalls.c \
	src/scope_protocol.c \
	src/scope_capture.c \
	src/scope_logic.c \
	src/oled_i2c.c \
	src/w25q64_spi.c \
	src/usb_cdc.c \
	lib/FreeRTOS/tasks.c \
	lib/FreeRTOS/queue.c \
	lib/FreeRTOS/list.c \
	lib/FreeRTOS/portable/GCC/ARM_CM3/port.c \
	lib/FreeRTOS/portable/MemMang/heap_4.c \
	lib/CMSIS/CoreSupport/core_cm3.c \
	lib/CMSIS/DeviceSupport/system_stm32f10x.c \
	lib/STM32F10x_StdPeriph_Driver/src/misc.c \
	lib/STM32F10x_StdPeriph_Driver/src/stm32f10x_adc.c \
	lib/STM32F10x_StdPeriph_Driver/src/stm32f10x_dma.c \
	lib/STM32F10x_StdPeriph_Driver/src/stm32f10x_exti.c \
	lib/STM32F10x_StdPeriph_Driver/src/stm32f10x_gpio.c \
	lib/STM32F10x_StdPeriph_Driver/src/stm32f10x_rcc.c \
	lib/STM32F10x_StdPeriph_Driver/src/stm32f10x_spi.c \
	lib/STM32F10x_StdPeriph_Driver/src/stm32f10x_tim.c \
	lib/STM32F10x_StdPeriph_Driver/src/stm32f10x_usart.c

ASM_SOURCES := \
	lib/CMSIS/DeviceSupport/startup/startup_stm32f10x_md.s

# Compiler & Linker flags
CFLAGS := $(CPU) $(DEFS) $(INCLUDES) -Og -g3 -Wall -Wextra -fdata-sections -ffunction-sections -std=c11
ASFLAGS := $(CPU) -g3 -fdata-sections -ffunction-sections

LDSCRIPT := linker/STM32F103C8Tx_FLASH.ld
LDFLAGS  := $(CPU) -specs=nano.specs -specs=nosys.specs -T$(LDSCRIPT) \
            -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments

# Object files
OBJECTS := $(addprefix $(BUILD_DIR)/,$(C_SOURCES:.c=.o))
OBJECTS += $(addprefix $(BUILD_DIR)/,$(ASM_SOURCES:.s=.o))

.PHONY: all clean flash size

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin size

$(BUILD_DIR)/%.o: %.c Makefile
	@mkdir -p $(dir $@)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/%.o: %.s Makefile
	@mkdir -p $(dir $@)
	$(AS) -c $(ASFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) $(LDSCRIPT)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@

$(BUILD_DIR)/$(TARGET).hex: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O binary -S $< $@

size: $(BUILD_DIR)/$(TARGET).elf
	$(SIZE) $<

flash: $(BUILD_DIR)/$(TARGET).hex
	$(PYOCD) flash $(PYOCD_FLAGS) -t $(PYOCD_TARGET) $<

clean:
	rm -rf $(BUILD_DIR)
