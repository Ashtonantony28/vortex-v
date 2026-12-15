# Interrupts on the PRIV=1 hart (ADR 0018): MTIP (timer), MSIP, MEIP and SEIP pins
# (harness EXTIRQ bits 3, 1, 2; bit 0 = the M1 irq_ext port), STIP/SSIP software
# bits, delegation, global enables per mode, priority, vectored mtvec, wfi.
#include "priv_test.h"

#define MCAUSE_IRQ(c) ((1 << 63) | (c))
#define WAIT_COUNT(n)  li t1, n; 77: addi t1, t1, -1; bnez t1, 77b
#define ARM_TIMER_NOW  li t0, MTIMECMP; sd zero, 0(t0)
#define PINS(v)        li t0, EXTIRQ; li t1, v; sd t1, 0(t0)
#define WAIT_IRQ(old)  78: beq s6, old, 78b

TEST_BEGIN
  la t0, mirq
  csrw mtvec, t0
  la t0, sirq
  csrw stvec, t0
  li s6, 0                              # interrupts taken
  li t0, MTIMECMP                       # timer disarmed
  li t1, -1
  sd t1, 0(t0)

  # 1. MTIP pending, mie.MTIE set, mstatus.MIE = 0 in M: not taken
  mv s5, s6
  li t0, 0x80
  csrs mie, t0
  ARM_TIMER_NOW
  WAIT_COUNT(20)
  CHECKR(1, s6, s5)
  csrr t0, mip
  andi t0, t0, 0x80
  CHECK(2, t0, 0x80)
  csrsi mstatus, MSTATUS_MIE            # now taken
  WAIT_IRQ(s5)
  CHECK(4, s10, MCAUSE_IRQ(7))
  csrci mstatus, MSTATUS_MIE

  # 2. an M interrupt preempts S mode even with mstatus.MIE = 0
  GOTO_S(s_timer)
s_timer:
  mv s5, s6
  ARM_TIMER_NOW
  WAIT_IRQ(s5)
  CHECK(5, s10, MCAUSE_IRQ(7))
  li t0, MSTATUS_MPP
  and t0, s7, t0
  CHECK(6, t0, 0x800)                   # interrupted S
  GOTO_M(m2)
m2:
  li t0, 0x80
  csrc mie, t0

  # 3. STIP delegated: never taken in M, not in S with SIE = 0, taken with SIE = 1
  mv s5, s6
  li t0, 0x20
  csrw mideleg, t0
  csrs mie, t0
  csrs mip, t0
  WAIT_COUNT(10)
  csrsi mstatus, MSTATUS_MIE
  WAIT_COUNT(10)
  csrci mstatus, MSTATUS_MIE
  CHECKR(7, s6, s5)
  GOTO_S(s_stip)
s_stip:
  csrr t0, sip
  CHECK(8, t0, 0x20)
  WAIT_COUNT(10)
  CHECKR(9, s6, s5)
  csrsi sstatus, MSTATUS_SIE
  WAIT_IRQ(s5)
  csrci sstatus, MSTATUS_SIE
  CHECK(10, s10, MCAUSE_IRQ(5))
  GOTO_M(m3)
m3:
  # 4. a delegated interrupt is taken in U whatever sstatus.SIE says
  li t0, 0x20
  csrs mie, t0
  mv s5, s6
  GOTO_U(u_stip)
u_stip:
  WAIT_IRQ(s5)
  CHECK(12, s10, MCAUSE_IRQ(5))
  li t0, MSTATUS_SPP
  and t0, s7, t0
  CHECK(11, t0, 0)                      # interrupted U
  GOTO_M(m4)
m4:
  li t0, 0x20
  csrc mip, t0

  # 5. SSIP set by S through sip, delegated, taken in S
  li t0, 0x2
  csrw mideleg, t0
  csrs mie, t0
  GOTO_S(s_ssip)
s_ssip:
  csrsi sstatus, MSTATUS_SIE
  mv s5, s6
  csrsi sip, 2
  WAIT_IRQ(s5)
  csrci sstatus, MSTATUS_SIE
  CHECK(13, s10, MCAUSE_IRQ(1))
  csrr t0, sip
  CHECK(14, t0, 0)
  GOTO_M(m5)
m5:
  csrw mideleg, zero
  csrw mie, zero

  # 6. MSIP, MEIP and the M1 irq_ext port, in M with MIE = 1
  li t0, 0x808
  csrs mie, t0
  csrsi mstatus, MSTATUS_MIE
  mv s5, s6
  PINS(8)
  WAIT_IRQ(s5)
  CHECK(15, s10, MCAUSE_IRQ(3))
  mv s5, s6
  PINS(2)
  WAIT_IRQ(s5)
  CHECK(16, s10, MCAUSE_IRQ(11))
  mv s5, s6
  PINS(1)
  WAIT_IRQ(s5)
  CHECK(17, s10, MCAUSE_IRQ(11))
  csrci mstatus, MSTATUS_MIE
  csrw mie, zero

  # 7. SEIP pin: reads in mip, taken in M when not delegated, in S when delegated
  PINS(4)
  WAIT_COUNT(4)
  csrr t0, mip
  CHECK(18, t0, 0x200)
  li t0, 0x200
  csrs mie, t0
  mv s5, s6
  csrsi mstatus, MSTATUS_MIE
  WAIT_IRQ(s5)
  csrci mstatus, MSTATUS_MIE
  CHECK(19, s10, MCAUSE_IRQ(9))
  li t0, 0x200
  csrw mideleg, t0
  csrs mie, t0
  PINS(4)
  GOTO_S(s_seip)
s_seip:
  mv s5, s6
  csrsi sstatus, MSTATUS_SIE
  WAIT_IRQ(s5)
  csrci sstatus, MSTATUS_SIE
  CHECK(20, s10, MCAUSE_IRQ(9))
  GOTO_M(m7)
m7:
  csrci mstatus, MSTATUS_MIE            # mret from GOTO_M restored MIE from MPIE
  PINS(0)
  csrw mideleg, zero
  csrw mie, zero
  WAIT_COUNT(4)
  # software SEIP: reads as the OR with the pin
  li t0, 0x200
  csrs mip, t0
  csrr t1, mip
  CHECK(21, t1, 0x200)
  csrc mip, t0

  # 8. priority: MEI > MSI > MTI > SEI; the handler clears every source
  li t0, 0xa88
  csrs mie, t0
  PINS(0xa)
  ARM_TIMER_NOW
  li t0, 0x200
  csrs mip, t0
  WAIT_COUNT(10)
  mv s5, s6
  csrsi mstatus, MSTATUS_MIE
  WAIT_IRQ(s5)
  csrci mstatus, MSTATUS_MIE
  CHECK(22, s10, MCAUSE_IRQ(11))
  addi t0, s5, 1
  CHECKR(23, s6, t0)
  PINS(8)
  ARM_TIMER_NOW
  li t0, 0x200
  csrs mip, t0
  WAIT_COUNT(10)
  mv s5, s6
  csrsi mstatus, MSTATUS_MIE
  WAIT_IRQ(s5)
  csrci mstatus, MSTATUS_MIE
  CHECK(24, s10, MCAUSE_IRQ(3))
  ARM_TIMER_NOW
  li t0, 0x200
  csrs mip, t0
  WAIT_COUNT(10)
  mv s5, s6
  csrsi mstatus, MSTATUS_MIE
  WAIT_IRQ(s5)
  csrci mstatus, MSTATUS_MIE
  CHECK(25, s10, MCAUSE_IRQ(7))
  csrw mie, zero

  # 9. vectored mtvec: interrupts go to base + 4 * cause, exceptions to base
  la t0, vtable
  ori t0, t0, 1
  csrw mtvec, t0
  li t0, 0x80
  csrs mie, t0
  li s4, 0
  mv s5, s6
  ARM_TIMER_NOW
  csrsi mstatus, MSTATUS_MIE
  WAIT_IRQ(s5)
  csrci mstatus, MSTATUS_MIE
  CHECK(26, s4, 7)
  TRAP(27, 11, ecall)                   # through vtable entry 0
  CHECK(28, s4, 0)
  la t0, mirq
  csrw mtvec, t0

  # 10. wfi: sleeps until the timer; the interrupt is taken after it
  mv s5, s6
  csrr t0, mcycle
  addi t0, t0, 60
  li t1, MTIMECMP
  sd t0, 0(t1)
  csrsi mstatus, MSTATUS_MIE
  wfi
after_wfi:
  csrci mstatus, MSTATUS_MIE
  addi t0, s5, 1
  CHECKR(29, s6, t0)
  la t0, after_wfi
  CHECKR(30, s8, t0)
  # wfi with MIE = 0: wakes on the pending interrupt and continues without taking it
  mv s5, s6
  csrr t0, mcycle
  addi t0, t0, 40
  li t1, MTIMECMP
  sd t0, 0(t1)
  wfi
  csrr t0, mip
  andi t0, t0, 0x80
  CHECK(31, t0, 0x80)
  CHECKR(32, s6, s5)
  li t0, MTIMECMP
  li t1, -1
  sd t1, 0(t0)
  csrw mie, zero
  la t0, mtrap
  csrw mtvec, t0
  la t0, strap
  csrw stvec, t0
  j pass

  # M interrupt handler: count, record, clear every source, wait for the pins to drop.
  .align 2
mirq:
  csrr s10, mcause
  csrr s8, mepc
  csrr s7, mstatus
  bgez s10, mexc
  addi s6, s6, 1
  li t6, MTIMECMP
  li t3, -1
  sd t3, 0(t6)
  li t6, EXTIRQ
  sd zero, 0(t6)
  li t3, 0x222
  csrc mip, t3
1:
  csrr t3, mip
  li t6, 0xa88
  and t3, t3, t6
  bnez t3, 1b
  mret
mexc:
  j mtrap

  # S interrupt handler: count, record, mask the source in sie (S cannot clear STIP or SEIP).
  .align 2
sirq:
  csrr s10, scause
  csrr s8, sepc
  csrr s7, sstatus
  bgez s10, sexc
  addi s6, s6, 1
  csrci sip, 2
  li t3, 0x220
  csrc sie, t3
  sret
sexc:
  j strap

  # Vectored table: entry 0 for exceptions, entry 7 for the timer.
  .option push
  .option norvc
  .align 6
vtable:
  j vt_exc
  .rept 6
  j fail
  .endr
  j vt_timer
  .rept 4
  j fail
  .endr
  .option pop
vt_exc:
  li s4, 0
  j mtrap
vt_timer:
  li s4, 7
  j mirq
TEST_END
