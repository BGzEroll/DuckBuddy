ENTRY(reset)
MEMORY { RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 0x1f00 }
_stack = 0x20001f00;
SECTIONS {
 .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) *(.data*) } > RAM
 .bss (NOLOAD) : { *(.bss*) *(COMMON) } > RAM
 ASSERT(. + 1024 <= _stack, "rescue stack overflow")
}
