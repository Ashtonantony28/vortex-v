# S-mode boot capstone (ADR 0018): the PRIV=1 hart doing what a small OS does.
#
#   M mode   boots: trap vectors, delegation (U ecall and page faults, STI to S), builds
#            its own Sv39 tables (root, L1, L0 in the compared test pages), prints, mret.
#   S mode   (paging on) installs stvec, asks M for a timer through an SBI-like ecall,
#            and takes three S timer interrupts: M takes the machine timer interrupt,
#            disarms it and forwards it by setting mip.STIP; S re-arms through ecall,
#            which clears STIP. Then sret into U mode.
#   U mode   (VA 0: its own 4 KiB code page and a data page, A/D clear so the walker
#            sets them) makes system calls into S: putc, getpid, exit. One load from a
#            supervisor page faults; the fault is delegated to S, which skips it.
#   exit     S checks the tick count, the fault, the user's store and the D bit the
#            hardware set in the user data PTE, prints, and asks M to shut down
#            (M writes the code to tohost).
#
# Output goes to the harness console (CONSOLE_ADDR): test_priv.py compares it with
# CONSOLE_EXPECT["boot"] on the ISS and on the RTL. Register use: the M handler saves
# t0, t1 (and swaps t6 with mscratch); the S handler saves t0-t2, a0, a7 (t6 swaps with
# sscratch), so the interrupted code keeps all of its registers.
#include "priv_test.h"

#define CONSOLE      0x80001018
#define TICKS        3
#define TICK_DELAY   200
#define SBI_SET_TIMER 0
#define SBI_SHUTDOWN  8
#define SYS_PUTC     64
#define SYS_EXIT     93
#define SYS_GETPID   172
#define PID          42
#define PT0          PG_PA                  // root
#define PT1          (PG_PA + 0x1000)       // level 1
#define PT2          (PG_PA + 0x2000)       // level 0
#define UDATA_PA     (PG_PA + 0x3000)
#define UDATA_VA     0x1000
#define KDATA_VA     0x80002000             // a supervisor-only address (identity gigapage)
#define CAUSE_UECALL 8
#define CAUSE_SECALL 9
#define CAUSE_LPF    13
#define IRQ_STI      ((1 << 63) | 5)
#define IRQ_MTI      ((1 << 63) | 7)
#define PTE_V 0x1
#define PTE_R 0x2
#define PTE_W 0x4
#define PTE_X 0x8
#define PTE_U 0x10
#define PTE_A 0x40
#define PTE_D 0x80

#define PUTC(c)  li t0, CONSOLE; li t1, c; sb t1, 0(t0)
#define FAIL(n)  li TESTNUM, n; j die
// t0 = pte for the physical address in t0 with flags f
#define MKPTE(f) srli t0, t0, 12; slli t0, t0, 10; ori t0, t0, f

  .section .text.init
  .globl _start
_start:
  la t0, mtrap
  csrw mtvec, t0
  la t0, msave
  csrw mscratch, t0
  li TESTNUM, 0
  PUTC('M'); PUTC('\n')

  # delegation: U ecall and page faults to S; the supervisor timer interrupt to S
  li t0, (1 << CAUSE_UECALL) | (1 << 12) | (1 << CAUSE_LPF) | (1 << 15)
  csrw medeleg, t0
  li t0, 0x20
  csrw mideleg, t0
  li t0, MTIMECMP                       # timer disarmed, MTIE on (M owns the timer)
  li t1, -1
  sd t1, 0(t0)
  li t0, 0x80
  csrw mie, t0

  # Sv39 tables: root[2] identity gigapage (S RWX), root[0] -> L1 -> L0, L0[0] the user
  # code page (U RX), L0[1] the user data page (U RW); the user PTEs have A = D = 0.
  li t2, PT0
  li t0, 0x80000000
  MKPTE(PTE_V | PTE_R | PTE_W | PTE_X | PTE_A | PTE_D)
  sd t0, 16(t2)
  li t0, PT1
  MKPTE(PTE_V)
  sd t0, 0(t2)
  li t2, PT1
  li t0, PT2
  MKPTE(PTE_V)
  sd t0, 0(t2)
  li t2, PT2
  la t0, user_code
  MKPTE(PTE_V | PTE_R | PTE_X | PTE_U)
  sd t0, 0(t2)
  li t0, UDATA_PA
  MKPTE(PTE_V | PTE_R | PTE_W | PTE_U)
  sd t0, 8(t2)
  li t0, (8 << 60) | (PT0 >> 12)
  csrw satp, t0
  sfence.vma

  # to S at s_entry (identity-mapped)
  li t0, MSTATUS_MPP
  csrc mstatus, t0
  li t0, 0x800
  csrs mstatus, t0
  la t0, s_entry
  csrw mepc, t0
  mret

# ---- M-mode trap handler: the machine timer and the S-mode "SBI" ---------------------
  .align 2
mtrap:
  csrrw t6, mscratch, t6
  sd t0, 0(t6)
  sd t1, 8(t6)
  csrr t0, mcause
  bgez t0, m_exc
  li t1, IRQ_MTI
  bne t0, t1, m_bad
  li t0, MTIMECMP                       # forward: disarm, set STIP
  li t1, -1
  sd t1, 0(t0)
  li t0, 0x20
  csrs mip, t0
  j m_ret
m_exc:
  li t1, CAUSE_SECALL
  bne t0, t1, m_bad
  csrr t0, mepc
  addi t0, t0, 4
  csrw mepc, t0
  li t1, SBI_SET_TIMER
  bne a7, t1, 1f
  li t0, 0x20                           # set_timer(delay or -1): clears STIP
  csrc mip, t0
  li t1, -1
  beq a0, t1, 2f
  csrr t1, mcycle
  add t1, t1, a0
2:
  li t0, MTIMECMP
  sd t1, 0(t0)
  li a0, 0
  j m_ret
1:
  li t1, SBI_SHUTDOWN
  bne a7, t1, m_bad
  li t0, TOHOST                         # shutdown(code): the code goes to tohost
  sd a0, 0(t0)
3:
  j 3b
m_ret:
  ld t0, 0(t6)
  ld t1, 8(t6)
  csrrw t6, mscratch, t6
  mret
m_bad:
  FAIL(20)
fail:
die:
  slli TESTNUM, TESTNUM, 1
  ori TESTNUM, TESTNUM, 1
  li t6, TOHOST
  sd TESTNUM, 0(t6)
4:
  j 4b

  .section .tohost, "aw", @progbits
  .align 3
  .globl tohost
tohost: .dword 0

  .text
# ---- S mode: the kernel -----------------------------------------------------------
s_entry:
  la t0, strap
  csrw stvec, t0
  la t0, ssave
  csrw sscratch, t0
  PUTC('S'); PUTC('\n')
  li t0, 0x20
  csrs sie, t0                          # STIE
  csrsi sstatus, MSTATUS_SIE
  li a0, TICK_DELAY
  li a7, SBI_SET_TIMER
  ecall
  CHECK(1, a0, 0)
  la s0, ssave
  li s2, TICKS
1:
  ld s1, 24(s0)                         # ticks, counted by strap
  blt s1, s2, 1b
  csrci sstatus, MSTATUS_SIE
  li t0, MSTATUS_SPP                    # sret to U at VA 0
  csrc sstatus, t0
  csrw sepc, zero
  sret

# ---- S-mode trap handler: timer ticks, system calls, user page faults ---------------
  .align 2
strap:
  csrrw t6, sscratch, t6
  sd t0, 0(t6)
  sd t1, 8(t6)
  sd t2, 16(t6)
  sd a0, 32(t6)
  sd a7, 40(t6)
  csrr t0, scause
  bgez t0, s_exc
  li t1, IRQ_STI
  bne t0, t1, s_bad
  ld t0, 24(t6)                         # tick
  addi t0, t0, 1
  sd t0, 24(t6)
  li t1, CONSOLE
  li t2, 't'
  sb t2, 0(t1)
  li a0, TICK_DELAY                     # re-arm, or stop after the last tick
  li t1, TICKS
  blt t0, t1, 1f
  li a0, -1
  li t2, '\n'
  li t1, CONSOLE
  sb t2, 0(t1)
1:
  li a7, SBI_SET_TIMER
  ecall
  csrr t0, sip                          # STIP is clear again
  andi t0, t0, 0x20
  bnez t0, s_bad
  j s_ret
s_exc:
  li t1, CAUSE_LPF
  beq t0, t1, s_pf
  li t1, CAUSE_UECALL
  bne t0, t1, s_bad
  csrr t0, sepc
  addi t0, t0, 4
  csrw sepc, t0
  ld a0, 32(t6)
  ld a7, 40(t6)
  li t1, SYS_PUTC
  bne a7, t1, 1f
  li t1, CONSOLE
  sb a0, 0(t1)
  j s_ret
1:
  li t1, SYS_GETPID
  bne a7, t1, 2f
  li a0, PID
  sd a0, 32(t6)
  j s_ret
2:
  li t1, SYS_EXIT
  bne a7, t1, s_bad
  # exit(status): status 0, three ticks, one user page fault, the user's store landed
  # and the hardware set A and D in the user data PTE
  li TESTNUM, 10
  bnez a0, die
  li TESTNUM, 11
  ld t0, 24(t6)
  li t1, TICKS
  bne t0, t1, die
  li TESTNUM, 12
  ld t0, 48(t6)
  li t1, 1
  bne t0, t1, die
  li TESTNUM, 13
  li t2, UDATA_PA
  ld t0, 0(t2)
  li t1, PID
  bne t0, t1, die
  li TESTNUM, 14
  li t2, PT2
  ld t0, 8(t2)
  andi t0, t0, PTE_A | PTE_D
  li t1, PTE_A | PTE_D
  bne t0, t1, die
  li TESTNUM, 15
  ld t0, 0(t2)                          # code page: A set (fetched), D clear
  andi t0, t0, PTE_A | PTE_D
  li t1, PTE_A
  bne t0, t1, die
  PUTC('o'); PUTC('k'); PUTC('\n')
  li a0, 1
  li a7, SBI_SHUTDOWN
  ecall
  j s_bad
s_pf:
  li TESTNUM, 16                        # the user's load of a supervisor address
  csrr t0, stval
  li t1, KDATA_VA
  bne t0, t1, die
  ld t0, 48(t6)
  addi t0, t0, 1
  sd t0, 48(t6)
  csrr t0, sepc
  addi t0, t0, 4                        # the faulting load is 4 bytes (norvc)
  csrw sepc, t0
s_ret:
  ld t0, 0(t6)
  ld t1, 8(t6)
  ld t2, 16(t6)
  ld a0, 32(t6)
  ld a7, 40(t6)
  csrrw t6, sscratch, t6
  sret
s_bad:
  FAIL(21)

# ---- U mode: one page of user code at VA 0 (position-independent) -------------------
  .balign 4096
user_code:
  li s0, UDATA_VA
  li a7, SYS_PUTC
  li a0, 'h'
  ecall
  li a0, 'i'
  ecall
  li a0, '\n'
  ecall
  li a7, SYS_GETPID
  ecall
  sd a0, 0(s0)                          # first store: the walker sets A and D
  ld s1, 0(s0)
  li a1, KDATA_VA
  .option push
  .option norvc
  ld a2, 0(a1)                          # supervisor page: load page fault, to S
  .option pop
  addi a0, s1, -PID
  li a7, SYS_EXIT
  ecall
5:
  j 5b
  .balign 4096

  .data
  .align 3
msave: .dword 0, 0
ssave: .dword 0, 0, 0, 0, 0, 0, 0       # t0 t1 t2 ticks a0 a7 faults
