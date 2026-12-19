.section .entry,"ax"
.global _start
_start:
    csrci mstatus, 8
    la sp, _top
    la t0, fault
    csrw mtvec,t0
    call run
.balign 64
fault:
    li t0,0x40026000
    csrr t1,mcause
    sw t1,4(t0)
    csrr t1,mepc
    sw t1,8(t0)
1:  wfi
    j 1b
