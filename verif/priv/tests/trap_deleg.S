# Privilege modes, trap delegation, xRET, CSR access rules (ADR 0018).
#include "priv_test.h"

TEST_BEGIN
  # --- identification and fixed CSRs ---
  csrr t0, misa
  andi t0, t0, ~0x28                    # F and D are there with FPU=1 (fp.S checks them)
  li t1, (2 << 62) | (1 << 0) | (1 << 2) | (1 << 8) | (1 << 12) | (1 << 18) | (1 << 20) | (1 << 23)
  CHECKR(1, t0, t1)
  csrr t0, mhartid
  CHECK(2, t0, 0)
  csrr t0, mstatus
  srli t0, t0, 32
  CHECK(3, t0, 0xa)                     # UXL = SXL = 2
  csrr t0, menvcfg
  CHECK(4, t0, 0)
  li t0, -1
  csrw pmpaddr0, t0                     # no PMP: writes ignored
  csrr t0, pmpaddr0
  CHECK(5, t0, 0)
  csrw pmpcfg0, t0
  csrr t0, pmpcfg0
  CHECK(6, t0, 0)
  csrr t0, mhpmcounter3
  CHECK(7, t0, 0)
  csrr t0, mcountinhibit
  CHECK(8, t0, 0)
  # MPP is WARL: 2 reads back as U
  li t0, MSTATUS_MPP
  csrc mstatus, t0
  li t0, 0x1000
  csrs mstatus, t0
  csrr t0, mstatus
  li t1, MSTATUS_MPP
  and t0, t0, t1
  CHECK(9, t0, 0)
  # medeleg: bit 11 (ecall from M) is read-only zero; mideleg: S interrupts only
  li t0, -1
  csrw medeleg, t0
  csrr t1, medeleg
  CHECK(10, t1, 0xb3ff)
  csrw mideleg, t0
  csrr t1, mideleg
  CHECK(11, t1, 0x222)
  csrw medeleg, zero
  csrw mideleg, zero
  # mtvec keeps modes 0 and 1 only
  li t0, 0x80000003
  csrw mtvec, t0
  csrr t1, mtvec
  CHECK(12, t1, 0x80000001)
  la t0, mtrap
  csrw mtvec, t0
  # satp: Sv39 or Bare; other modes leave it unchanged; ASID reads zero
  li t0, (8 << 60) | (0xffff << 44) | 0x123
  csrw satp, t0
  csrr t1, satp
  CHECK(13, t1, (8 << 60) | 0x123)
  li t0, (9 << 60) | 0x55
  csrw satp, t0
  csrr t1, satp
  CHECK(14, t1, (8 << 60) | 0x123)
  csrw satp, zero
  # unknown CSR, writing a read-only CSR, ecall/ebreak from M
  TRAP(15, 2, csrr t0, 0x7b0)                # dcsr: no debug mode (tselect-tdata3 read zero)
  TRAP(16, 2, csrw mhartid, zero)
  TRAP(17, 11, ecall)
  TRAP(18, 3, ebreak_here: ebreak)
  la t5, ebreak_here
  bne s11, t5, fail
  # illegal instruction: tval is the instruction
  TRAP_TVAL(19, 2, 0x0000707f, .word 0x0000707f)

  # --- M -> S -> M, U -> M ---
  li a0, 0
  GOTO_S(in_s1)
in_s1:
  li a0, 1
  TRAP(20, 9, ecall)                    # ecall from S, not delegated
  li t0, MSTATUS_MPP
  and t0, s7, t0
  CHECK(21, t0, 0x0800)                 # MPP = S
  TRAP(22, 2, csrr t0, mstatus)         # M CSR from S
  TRAP(23, 2, mret)                     # mret in S
  csrr t0, sstatus                      # S CSRs are fine
  GOTO_M(back_m1)
back_m1:
  CHECK(24, s10, 9)
  csrr t0, mstatus
  li t1, MSTATUS_MPP
  and t0, t0, t1
  CHECK(25, t0, 0)                      # mret leaves MPP = U
  # the csrr cycle above: illegal from S while mcounteren.CY = 0
  GOTO_S(in_s2)
in_s2:
  TRAP(26, 2, csrr t0, cycle)
  GOTO_M(back_m2)
back_m2:
  li t0, 7
  csrw mcounteren, t0
  GOTO_S(in_s3)
in_s3:
  csrr t0, cycle
  csrr t0, time
  csrr t0, instret
  TRAP(27, 2, csrr t0, hpmcounter3)
  GOTO_M(back_m3)
back_m3:
  GOTO_U(in_u1)
in_u1:
  TRAP(28, 8, ecall)
  TRAP(29, 2, csrr t0, sstatus)
  TRAP(30, 2, sret)
  TRAP(31, 2, wfi)
  TRAP(32, 2, sfence.vma)
  TRAP(33, 2, csrr t0, cycle)           # scounteren = 0
  GOTO_M(back_m4)
back_m4:
  csrr t0, mstatus
  li t1, MSTATUS_MPP
  and t0, t0, t1
  CHECK(34, t0, 0)

  # --- delegation: U ecall and illegal instruction to S ---
  li t0, (1 << 8) | (1 << 2)
  csrw medeleg, t0
  GOTO_U(in_u2)
in_u2:
  TRAP(35, 8, ecall)                    # handled by strap
  li t0, MSTATUS_SPP
  and t0, s7, t0
  CHECK(36, t0, 0)                      # SPP = U
  TRAP_TVAL(37, 2, 0xffffffff, .word 0xffffffff)
  # ecall from U is delegated: GOTO_M reaches strap, which ecalls from S to M
  GOTO_M(back_m5)
back_m5:
  CHECK(38, s10, 9)
  csrr t0, scause
  CHECK(138, t0, 8)
  csrw medeleg, zero
  # delegated traps from S stay in S; ecall from M is never delegated
  li t0, (1 << 2)
  csrw medeleg, t0
  TRAP(39, 2, .word 0xffffffff)         # in M: not delegated
  csrr t0, mcause
  CHECK(40, t0, 2)
  GOTO_S(in_s4)
in_s4:
  csrr t0, scause
  TRAP(41, 2, .word 0xffffffff)         # in S: delegated, scause
  csrr t0, scause
  CHECK(42, t0, 2)
  # sret returns to U with SPP = U; SPIE -> SIE
  li t0, MSTATUS_SPP
  csrc sstatus, t0
  li t0, MSTATUS_SPIE
  csrs sstatus, t0
  la t0, in_u3
  csrw sepc, t0
  sret
in_u3:
  GOTO_M(back_m6)
back_m6:
  csrr t0, mstatus
  andi t1, t0, MSTATUS_SIE
  CHECK(44, t1, MSTATUS_SIE)            # SIE = old SPIE
  andi t1, t0, MSTATUS_SPIE
  CHECK(45, t1, MSTATUS_SPIE)           # SPIE = 1
  csrw medeleg, zero
  csrci mstatus, MSTATUS_SIE

  # --- TSR, TW, TVM ---
  li t0, MSTATUS_TSR | MSTATUS_TW | MSTATUS_TVM
  csrs mstatus, t0
  GOTO_S(in_s5)
in_s5:
  TRAP(46, 2, sret)
  TRAP(47, 2, wfi)
  TRAP(48, 2, sfence.vma)
  TRAP(49, 2, csrr t0, satp)
  GOTO_M(back_m7)
back_m7:
  li t0, MSTATUS_TSR | MSTATUS_TW | MSTATUS_TVM
  csrc mstatus, t0
  # wfi in S (TW = 0) is legal; it sleeps until mip & mie != 0. Make SSIP pending,
  # enabled in mie and delegated, with sstatus.SIE = 0: it wakes wfi, is not taken.
  li t0, 2
  csrw mideleg, t0
  csrs mie, t0
  csrs mip, t0
  GOTO_S(in_s6)
in_s6:
  wfi
  sfence.vma
  csrr t0, satp
  GOTO_M(back_m8)
back_m8:
  li t0, 2
  csrc mip, t0
  csrc mie, t0
  csrw mideleg, zero
  # mret to M keeps MPRV; mret to S clears it
  li t0, MSTATUS_MPRV
  csrs mstatus, t0
  GOTO_S(in_s7)
in_s7:
  GOTO_M(back_m9)
back_m9:
  csrr t0, mstatus
  li t1, MSTATUS_MPRV
  and t0, t0, t1
  CHECK(50, t0, 0)
  # sstatus shows only its fields; sie/sip are masked by mideleg
  li t0, -1
  csrw sie, t0
  csrr t1, mie
  CHECK(51, t1, 0)
  li t0, 0x222
  csrw mideleg, t0
  li t0, -1
  csrw sie, t0
  csrr t1, mie
  CHECK(52, t1, 0x222)
  csrw mie, zero
  csrw mideleg, zero
  csrr t0, sstatus
  li t1, ~((3 << 32) | 0x2 | 0x20 | 0x100 | 0x40000 | 0x80000)
  and t0, t0, t1
  CHECK(53, t0, 0)
TEST_END
