// priv_test.h — environment for the PRIV=1 directed tests (ADR 0018).
//
// A test includes this file, writes `TEST_BEGIN`, its body (starting in M mode at
// `test_main`), then `TEST_END`. Results: a store of 1 to tohost passes; a store of
// (TESTNUM << 1) | 1 fails at check TESTNUM. Every test also runs in lockstep with
// the golden ISS, so the self-checks guard against misreadings both share.
//
// Trap convention: before an instruction that may trap, the test puts the resume
// address in s9. Both handlers (mtrap in M, strap in S) record cause -> s10,
// tval -> s11, epc -> s8, status -> s7, then return to s9 in the trapping mode and
// set s9 = fail again, so an unexpected trap fails the test. An ecall with
// a7 = 'M' asks mtrap to resume at s9 in M mode (GOTO_M). Handlers clobber t6.
// Addresses of the shared memory map come in as -D defines (privenv.DEFINES).
#ifndef PRIV_TEST_H
#define PRIV_TEST_H

#define TESTNUM gp
#define REQ_M 0x4d

#define MSTATUS_SIE  0x2
#define MSTATUS_MIE  0x8
#define MSTATUS_SPIE 0x20
#define MSTATUS_MPIE 0x80
#define MSTATUS_SPP  0x100
#define MSTATUS_MPP  0x1800
#define MSTATUS_MPRV 0x20000
#define MSTATUS_SUM  0x40000
#define MSTATUS_MXR  0x80000
#define MSTATUS_TVM  0x100000
#define MSTATUS_TW   0x200000
#define MSTATUS_TSR  0x400000

#define TOHOST       0x80001000
#define MTIMECMP     0x80001008
#define EXTIRQ       0x80001010

// Check helpers. CHECK compares a register with an immediate.
#define CHECK(n, reg, val)  li TESTNUM, n; li t5, val; bne reg, t5, fail
#define CHECKR(n, reg, reg2) li TESTNUM, n; bne reg, reg2, fail

// TRAP(n, cause, insn): insn must trap with `cause`; execution continues after it.
#define TRAP(n, cause, insn...)      \
  li TESTNUM, n;                     \
  la s9, 99f;                        \
  li s10, -1;                        \
  insn;                              \
  j fail;                            \
99:                                  \
  li t5, cause;                      \
  bne s10, t5, fail

// Expect also a given tval
#define TRAP_TVAL(n, cause, tval, insn...) \
  TRAP(n, cause, insn);                    \
  li t5, tval;                             \
  bne s11, t5, fail

// Mode switches. From M: GOTO_S / GOTO_U (mret). From S or U: GOTO_M (ecall).
#define GOTO_MODE(mpp, label)        \
  li t0, MSTATUS_MPP;                \
  csrc mstatus, t0;                  \
  li t0, ((mpp) << 11);              \
  csrs mstatus, t0;                  \
  la t0, label;                      \
  csrw mepc, t0;                     \
  mret
#define GOTO_S(label) GOTO_MODE(1, label)
#define GOTO_U(label) GOTO_MODE(0, label)
// To user mode at the U alias of `label` (paging on: VA = PA - U_ALIAS_OFF)
#define GOTO_U_ALIAS(label)          \
  li t0, MSTATUS_MPP;                \
  csrc mstatus, t0;                  \
  la t0, label;                      \
  li t1, U_ALIAS_OFF;                \
  sub t0, t0, t1;                    \
  csrw mepc, t0;                     \
  mret
#define GOTO_M(label)                \
  la s9, label;                      \
  li a7, REQ_M;                      \
  ecall

// From user code running at the U alias: resume at the physical address in M
#define GOTO_M_FROM_ALIAS(label)     \
  la s9, label;                      \
  li t1, U_ALIAS_OFF;                \
  add s9, s9, t1;                    \
  li a7, REQ_M;                      \
  ecall

#define TEST_BEGIN                   \
  .section .text.init;               \
  .globl _start;                     \
_start:                              \
  la t0, mtrap;                      \
  csrw mtvec, t0;                    \
  la t0, strap;                      \
  csrw stvec, t0;                    \
  la s9, fail;                       \
  li a7, 0;                          \
  li TESTNUM, 0;                     \
  j test_main;                       \
  .align 2;                          \
mtrap:                               \
  csrr s10, mcause;                  \
  csrr s11, mtval;                   \
  csrr s8, mepc;                     \
  csrr s7, mstatus;                  \
  la t6, fail;                       \
  beq s9, t6, 2f;                    \
  li t6, REQ_M;                      \
  bne a7, t6, 1f;                    \
2:                                   \
  li t6, MSTATUS_MPP;                \
  csrs mstatus, t6;                  \
  li a7, 0;                          \
1:                                   \
  csrw mepc, s9;                     \
  la s9, fail;                       \
  mret;                              \
  .align 2;                          \
strap:                               \
  csrr s10, scause;                  \
  csrr s11, stval;                   \
  csrr s8, sepc;                     \
  csrr s7, sstatus;                  \
  la t6, fail;                       \
  beq s9, t6, fail;                  \
  li t6, REQ_M;                      \
  beq a7, t6, 3f;                    \
  csrw sepc, s9;                     \
  la s9, fail;                       \
  sret;                              \
3:                                   \
  ecall;                             \
fail:                                \
  slli TESTNUM, TESTNUM, 1;          \
  ori TESTNUM, TESTNUM, 1;           \
  li t6, TOHOST;                     \
  sw TESTNUM, 0(t6);                 \
4:                                   \
  j 4b;                              \
pass:                                \
  li t6, 1;                          \
  li t5, TOHOST;                     \
  sw t6, 0(t5);                      \
5:                                   \
  j 5b;                              \
  .text;                             \
test_main:

#define TEST_END                     \
  j pass;                            \
  .section .tohost, "aw", @progbits; \
  .align 3;                          \
  .globl tohost;                     \
tohost: .dword 0;                    \
  .text

#define PASS j pass

#endif
