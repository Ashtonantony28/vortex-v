# Access faults on the PRIV=1 hart (ADR 0018, docs/M2-INTERFACE.md): imem_err and
# dmem_err from the harness bus-error region become causes 1, 5 and 7 with the
# faulting address in xtval; nothing is written and rd is unchanged; misaligned
# beats access fault; the faults delegate to S like any exception; a page-table walk
# that reads a PTE from the region faults with the cause of the original access.
#include "priv_test.h"

TEST_BEGIN
  li a0, BUSERR_PA
  TRAP_TVAL(1, 5, BUSERR_PA, lb t0, 0(a0))
  TRAP_TVAL(2, 5, BUSERR_PA + 8, ld t0, 8(a0))
  li t0, 0x77
  TRAP_TVAL(3, 5, BUSERR_PA + 4, lw t0, 4(a0))
  CHECK(4, t0, 0x77)                    # rd keeps its value
  TRAP_TVAL(5, 7, BUSERR_PA + 2, sh t0, 2(a0))
  TRAP_TVAL(6, 7, BUSERR_PA, sd t0, 0(a0))
  li a1, BUSERR_PA + 0x0ffffff8         # the last doubleword of the region
  TRAP(7, 5, ld t0, 0(a1))
  TRAP(8, 7, sb t0, 7(a1))
  # fetch: mepc = mtval = the target
  TRAP_TVAL(9, 1, BUSERR_PA + 0x100, jr 0x100(a0))
  CHECKR(10, s8, s11)
  li ra, 0
  TRAP_TVAL(11, 1, BUSERR_PA + 0x202, jalr 0x202(a0))   # the jump itself retires: ra is the link
  beqz ra, fail_far
  # misaligned is reported before the bus is asked
  TRAP_TVAL(12, 4, BUSERR_PA + 1, lw t0, 1(a0))
  TRAP_TVAL(13, 6, BUSERR_PA + 3, sd t0, 3(a0))

  # delegated to S
  li t0, (1 << 1) | (1 << 5) | (1 << 7)
  csrw medeleg, t0
  GOTO_S(s_af)
s_af:
  TRAP_TVAL(14, 5, BUSERR_PA, lbu t0, 0(a0))
  TRAP_TVAL(15, 7, BUSERR_PA + 16, sb t0, 16(a0))
  TRAP_TVAL(16, 1, BUSERR_PA + 0x40, jr 0x40(a0))
  GOTO_M(m_af)
m_af:
  csrr t0, scause
  CHECK(17, t0, 1)
  csrr t0, stval
  CHECK(18, t0, BUSERR_PA + 0x40)
  csrr t0, mcause
  CHECK(19, t0, 9)                      # the last M trap was the ecall from S
  csrw medeleg, zero

  # a page-table walk through the region, for a fetch
  li t0, SATP_SV39
  csrw satp, t0
  sfence.vma
  GOTO_S(s_walk)
s_walk:
  li a0, VA_PT_BUSERR
  TRAP_TVAL(20, 1, VA_PT_BUSERR, jr a0)
  GOTO_M(m_walk)
m_walk:
  csrw satp, zero
  sfence.vma
  j pass
fail_far:
  j fail
TEST_END
