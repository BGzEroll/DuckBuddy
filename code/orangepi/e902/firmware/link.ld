ENTRY(_start)
MEMORY { SRAM (rwx) : ORIGIN = 0x40020000, LENGTH = 24K }
SECTIONS {
    .text : { KEEP(*(.entry)) *(.text*) *(.rodata*) } > SRAM
    .data : { *(.data*) *(.sdata*) } > SRAM
    .bss : { *(.bss*) *(.sbss*) } > SRAM
    _top = ORIGIN(SRAM) + LENGTH(SRAM);
    ASSERT(. < _top - 2048, "stack space")
}
