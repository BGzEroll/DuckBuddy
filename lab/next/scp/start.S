.section .text
.globl _start
_start:
    call simulate
    li a7,93
    ecall
