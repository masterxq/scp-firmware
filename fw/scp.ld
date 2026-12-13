/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Image at SRAM 0x800, below it the loader stub and the IPI share objects. */
ENTRY(reset_entry)

MEMORY
{
	sram (rwx) : ORIGIN = 0x800, LENGTH = 0x8000
}

SECTIONS
{
	.vectors 0x800 : { KEEP(*(.vectors)) } > sram
	.status 0xa00 : { KEEP(*(.status)) } > sram
	.text : { *(.text .text.*) *(.rodata .rodata.*) } > sram
	.data : { *(.data .data.*) } > sram
	.bss (NOLOAD) : ALIGN(4) {
		__bss_start = .;
		*(.bss .bss.* COMMON)
		. = ALIGN(4);
		__bss_end = .;
	} > sram
	.stack (NOLOAD) : ALIGN(8) {
		. += 0x1000;
		__stack_top = .;
	} > sram
	/DISCARD/ : { *(.ARM.exidx*) *(.comment) }
}
