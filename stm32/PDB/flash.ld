ENTRY(reset)
MEMORY {
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 64K
    RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 8K
}
_stack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
    .text : {
        KEEP(*(.vectors))
        KEEP(*(.control_api))
        *(.text*) *(.rodata*)
        . = ALIGN(4);
    } > FLASH
    .data : {
        _data = .;
        KEEP(*(.rtt))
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
    ASSERT(_ebss + 1024 <= _stack, "stack space < 1 KiB")
}
