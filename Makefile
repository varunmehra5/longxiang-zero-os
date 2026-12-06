# Clean-room bare-metal Makefile for Longxiang V1.8 Board B (MM32SPIN05PF)
# Builds build/longxiang_zero.elf, .bin, .hex on disk only (never touches SWD).

TOOLCHAIN ?= $(shell if command -v arm-none-eabi-gcc >/dev/null 2>&1; then echo arm-none-eabi-; else echo /opt/homebrew/bin/arm-none-eabi-; fi)
CC        := $(TOOLCHAIN)gcc
OBJCOPY   := $(TOOLCHAIN)objcopy
OBJDUMP   := $(TOOLCHAIN)objdump
SIZE      := $(TOOLCHAIN)size
NM        := $(TOOLCHAIN)nm

TARGET    := longxiang_zero
BUILD_DIR := build

SRCS := \
	src/startup.c \
	src/hal_clock_pwm_adc.c \
	src/hal_imu_uart.c \
	src/main.c \
	src/foc_q15.c \
	src/flux_observer.c \
	src/imu_ahrs_q15.c \
	src/modes_delusional.c

OBJS := $(patsubst src/%.c,$(BUILD_DIR)/%.o,$(SRCS))

CFLAGS := \
	-std=c11 \
	-ffreestanding \
	-mcpu=cortex-m0 \
	-mthumb \
	-Os \
	-Wall \
	-Wextra \
	-Werror \
	-ffunction-sections \
	-fdata-sections \
	-fno-common \
	-fno-builtin \
	-Iinclude

LDFLAGS := \
	-T linker.ld \
	-mcpu=cortex-m0 \
	-mthumb \
	-nostdlib \
	-nostartfiles \
	-Wl,--gc-sections \
	-Wl,-Map=$(BUILD_DIR)/$(TARGET).map \
	-lgcc

ELF := $(BUILD_DIR)/$(TARGET).elf
BIN := $(BUILD_DIR)/$(TARGET).bin
HEX := $(BUILD_DIR)/$(TARGET).hex

.PHONY: all clean size

all: $(ELF) $(BIN) $(HEX) size

$(BUILD_DIR):
	@mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: src/%.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(ELF): $(OBJS) linker.ld
	$(CC) $(OBJS) $(LDFLAGS) -o $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

$(HEX): $(ELF)
	$(OBJCOPY) -O ihex $< $@

size: $(ELF)
	$(SIZE) --format=berkeley $(ELF)

clean:
	rm -rf $(BUILD_DIR)
