/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Image at SRAM 0x800 (below it the boot vector and the IPI share objects),
 * code and data in SRAM; the stack at the end of the used part.
 */
ENTRY(reset_entry)

MEMORY
{
	sram (rwx) : ORIGIN = 0x800, LENGTH = 0xc0000 - 0x800
}

SECTIONS
{
	.vectors 0x800 : { KEEP(*(.vectors)) } > sram
	.text : { *(.text .text.*) *(.rodata .rodata.*) } > sram
	.data : { *(.data .data.*) } > sram
	__image_end = .;
	.bss (NOLOAD) : ALIGN(4) {
		__bss_start = .;
		*(.bss .bss.* COMMON)
		. = ALIGN(4);
		__bss_end = .;
	} > sram
	.stack (NOLOAD) : ALIGN(8) {
		__stack_bottom = .;
		/* measured use below 0.7 KiB (stat line "stack"), three times that */
		. += 0x800;
		__stack_top = .;
	} > sram
	/DISCARD/ : { *(.ARM.exidx*) *(.comment) }
}
