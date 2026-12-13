# SPDX-License-Identifier: GPL-3.0-or-later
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

# sensor hub firmware (hub/): build/scp-hub.bin, linked at SRAM 0x800
HUB_SRC := $(wildcard hub/*.c)
HUB_OBJ := $(patsubst hub/%.c,$(OUT)/hub/%.o,$(HUB_SRC))
HUB_CFLAGS := --target=thumbv7em-none-eabihf -mcpu=cortex-m4 -mthumb -mfloat-abi=hard \
	      -mfpu=fpv4-sp-d16 -O2 -ffreestanding -fno-builtin -nostdlib -Wall -Wextra \
	      -Werror -Wdouble-promotion -ffunction-sections -fdata-sections \
	      -fno-strict-aliasing $(HUB_DEFS)

hub: $(OUT)/scp-hub.bin

$(OUT)/hub/%.o: hub/%.c $(wildcard hub/*.h)
	@mkdir -p $(OUT)/hub
	$(CC) $(HUB_CFLAGS) -c $< -o $@

$(OUT)/scp-hub.elf: $(HUB_OBJ) hub/scp.ld
	$(LD) -T hub/scp.ld --gc-sections -o $@ $(HUB_OBJ)

$(OUT)/scp-hub.bin: $(OUT)/scp-hub.elf
	$(OBJCOPY) -O binary $< $@

.PHONY: hub
