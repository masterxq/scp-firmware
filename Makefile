# SPDX-License-Identifier: GPL-3.0-or-later
#
#   make [BOARD=lisbon]	sensor hub firmware of a board: build/<board>/scp-hub.bin
#   make testfw		minimal test firmware (fw/): build/scpfw.bin
#   make test		PC test bench of the gesture detection: build/gesture-bench
#
# Cross build for the Cortex-M4F of the SCP with clang, ld.lld and llvm-objcopy.

VERSION := 0.1.0

ifeq ($(origin CC),default)
CC := clang
endif
HOSTCC  ?= $(CC)
LLD     ?= $(firstword $(foreach t,ld.lld ld.lld-21 ld.lld-22,$(shell command -v $(t) 2>/dev/null)))
OBJCOPY ?= $(firstword $(shell command -v llvm-objcopy 2>/dev/null) $(lastword $(sort $(wildcard /usr/lib/llvm-*/bin/llvm-objcopy))))
OUT     ?= build
BOARD   ?= lisbon

include board/$(BOARD)/board.mk

all: hub

.PHONY: all hub testfw test clean version

version:
	@echo $(VERSION)

clean:
	rm -rf $(OUT)

# ---- sensor hub firmware: chip part chip/$(CHIP), board part board/$(BOARD) ----
HUB_DIR := $(OUT)/$(BOARD)
HUB_SRC := $(wildcard chip/$(CHIP)/*.c) $(wildcard board/$(BOARD)/*.c)
HUB_HDR := $(wildcard chip/$(CHIP)/*.h) $(wildcard board/$(BOARD)/*.h)
# one object directory: the image links its objects in the order of their names
HUB_NAMES := $(notdir $(HUB_SRC))
ifneq ($(words $(HUB_NAMES)),$(words $(sort $(HUB_NAMES))))
$(error chip/$(CHIP) and board/$(BOARD) have source files of the same name)
endif
HUB_OBJ := $(addprefix $(HUB_DIR)/obj/,$(sort $(HUB_NAMES:.c=.o)))
HUB_CFLAGS := --target=thumbv7em-none-eabihf -mcpu=cortex-m4 -mthumb -mfloat-abi=hard \
	      -mfpu=fpv4-sp-d16 -O2 -ffreestanding -fno-builtin -nostdlib -Wall -Wextra \
	      -Werror -Wdouble-promotion -ffunction-sections -fdata-sections \
	      -fno-strict-aliasing -Ichip/$(CHIP) -Iboard/$(BOARD) $(HUB_DEFS)

hub: $(HUB_DIR)/scp-hub.bin

$(HUB_DIR)/obj/%.o: chip/$(CHIP)/%.c $(HUB_HDR)
	@mkdir -p $(@D)
	$(CC) $(HUB_CFLAGS) -c $< -o $@

$(HUB_DIR)/obj/%.o: board/$(BOARD)/%.c $(HUB_HDR)
	@mkdir -p $(@D)
	$(CC) $(HUB_CFLAGS) -c $< -o $@

$(HUB_DIR)/scp-hub.elf: $(HUB_OBJ) chip/$(CHIP)/scp.ld
	$(LLD) -T chip/$(CHIP)/scp.ld --gc-sections -o $@ $(HUB_OBJ)

$(HUB_DIR)/scp-hub.bin: $(HUB_DIR)/scp-hub.elf
	$(OBJCOPY) -O binary $< $@

# ---- PC test bench of the gesture detection (tests/gestures) ----
test: $(OUT)/gesture-bench

$(OUT)/gesture-bench: tests/gestures/bench.c board/lisbon/gesture.c $(HUB_HDR)
	@mkdir -p $(@D)
	$(HOSTCC) -O1 -Wall -Wextra -Wno-unused-function -Ichip/mt6785 -Iboard/lisbon -o $@ $< -lm

# ---- minimal test firmware (fw/), loaded by the test module in host/ ----
TESTFW_CFLAGS := --target=thumbv7em-none-eabi -mcpu=cortex-m4 -mthumb -mfloat-abi=soft \
		 -Os -ffreestanding -fno-builtin -nostdlib -Wall -Wextra -Werror \
		 -ffunction-sections -fdata-sections -Wno-main-return-type

testfw: $(OUT)/scpfw.bin

$(OUT)/main.o: fw/main.c fw/regs.h fw/proto.h
	@mkdir -p $(OUT)
	$(CC) $(TESTFW_CFLAGS) -c $< -o $@

$(OUT)/scpfw.elf: $(OUT)/main.o fw/scp.ld
	$(LLD) -T fw/scp.ld --gc-sections -o $@ $(OUT)/main.o

$(OUT)/scpfw.bin: $(OUT)/scpfw.elf
	$(OBJCOPY) -O binary $< $@
