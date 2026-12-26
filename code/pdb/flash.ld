#include "../protocol/layout.h"
ENTRY(reset)
MEMORY {
#ifdef BOOT
    FLASH (rx) : ORIGIN = PDB_FLASH, LENGTH = PDB_APP-PDB_FLASH
#else
    FLASH (rx) : ORIGIN = PDB_APP, LENGTH = PDB_INFO-PDB_APP
#endif
    RAM (rwx) : ORIGIN = PDB_SRAM, LENGTH = PDB_STACK-PDB_SRAM
    MAIL (rw) : ORIGIN = PDB_STACK, LENGTH = 16
}
_stack = PDB_STACK;
_mail = PDB_STACK;
SECTIONS {
    .text : {
        KEEP(*(.vectors))
#ifndef BOOT
        . = PDB_TAG_OFFSET;
        LONG(PDB_MARK)
        LONG(PDB_APP)
        LONG(BUILD_ID)
#endif
        *(.text*) *(.rodata*)
        . = ALIGN(4);
    } > FLASH
    .data : {
        _data = .;
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT> FLASH
    _load = LOADADDR(.data);
    .bss (NOLOAD) : {
        _bss = .;
        *(.bss*) *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM
    .noinit PDB_STACK (NOLOAD) : { . += 16; } > MAIL
    ASSERT(_ebss + 1024 <= _stack, "stack space < 1 KiB")
    ASSERT(_load + SIZEOF(.data) <= ORIGIN(FLASH)+LENGTH(FLASH), "partition overflow")
    ASSERT(PDB_INFO + PDB_PAGE == PDB_FLASH + 65536, "invalid info page")
    ASSERT((PDB_APP % PDB_PAGE) == 0, "invalid APP alignment")
}
