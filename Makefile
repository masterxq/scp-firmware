# SPDX-License-Identifier: BSD-3-Clause
CC      ?= clang
LD      := $(shell command -v ld.lld 2>/dev/null || command -v ld.lld-22)
OBJCOPY := $(shell command -v llvm-objcopy 2>/dev/null || echo /usr/lib/llvm-21/bin/llvm-objcopy)
OUT     ?= build

CFLAGS := --target=thumbv7em-none-eabi -mcpu=cortex-m4 -mthumb -mfloat-abi=soft \
	  -Os -ffreestanding -fno-builtin -nostdlib -Wall -Wextra -Werror \
	  -ffunction-sections -fdata-sections -Wno-main-return-type

all: $(OUT)/scpfw.bin

$(OUT)/%.o: fw/%.c fw/regs.h fw/proto.h
	@mkdir -p $(OUT)
	$(CC) $(CFLAGS) -c $< -o $@

$(OUT)/scpfw.elf: $(OUT)/main.o fw/scp.ld
	$(LD) -T fw/scp.ld --gc-sections -o $@ $(OUT)/main.o

$(OUT)/scpfw.bin: $(OUT)/scpfw.elf
	$(OBJCOPY) -O binary $< $@

clean:
	rm -rf $(OUT)

.PHONY: all clean
