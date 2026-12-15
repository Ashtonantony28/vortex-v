# The A extension on the PRIV=1 hart (ADR 0018): every AMO in W and D form, the LR/SC
# rules (one reservation, cleared by any SC and by any trap), misaligned and access
# faults (AMOs and SC report store causes), and AMOs through Sv39 (store permission,
# D-bit update). Old values come back sign-extended for the W forms.
#include "priv_test.h"

#define PG(i)   (VA_PG + (i) * 4096)
#define L0E(i)  (PT_L0 + (i) * 8)

# AMO(n, insn, init, src, old, new): mem <- init; rd <- insn(mem, src); check rd, mem
#define AMO(n, insn, init, src, old, new) \
  li t0, init; sd t0, 0(a0);              \
  li a1, src;                             \
  insn a2, a1, (a0);                      \
  CHECK(n, a2, old);                      \
  ld a3, 0(a0);                           \
  CHECK(n, a3, new)

TEST_BEGIN
  la a0, cell

  # --- AMO*.W: operate on the low word, leave the high word alone ---
  AMO(1,  amoswap.w, 0x1111111180000001, 0x2222222200000005, 0xffffffff80000001, 0x1111111100000005)
  AMO(2,  amoadd.w,  0x00000000ffffffff, 0x2,                0xffffffffffffffff, 0x0000000000000001)
  AMO(3,  amoxor.w,  0x5555555500ff00ff, 0x0f0f0f0f,         0x0000000000ff00ff, 0x555555550ff00ff0)
  AMO(4,  amoand.w,  0x55555555f0f0f0f0, 0xff00ff00,         0xfffffffff0f0f0f0, 0x55555555f000f000)
  AMO(5,  amoor.w,   0x5555555500f000f0, 0x80000001,         0x0000000000f000f0, 0x5555555580f000f1)
  AMO(6,  amomin.w,  0x0000000080000000, 0x1,                0xffffffff80000000, 0x0000000080000000)
  AMO(7,  amomin.w,  0x0000000000000005, 0xfffffffffffffffe, 0x0000000000000005, 0x00000000fffffffe)
  AMO(8,  amomax.w,  0x0000000080000000, 0x1,                0xffffffff80000000, 0x0000000000000001)
  AMO(9,  amomax.w,  0x000000007fffffff, 0xffffffff80000000, 0x000000007fffffff, 0x000000007fffffff)
  AMO(10, amominu.w, 0x0000000080000000, 0x1,                0xffffffff80000000, 0x0000000000000001)
  AMO(11, amominu.w, 0x0000000000000003, 0xffffffffffffffff, 0x0000000000000003, 0x0000000000000003)
  AMO(12, amomaxu.w, 0x0000000080000000, 0x1,                0xffffffff80000000, 0x0000000080000000)
  AMO(13, amomaxu.w, 0x0000000000000003, 0xffffffffffffffff, 0x0000000000000003, 0x00000000ffffffff)

  # --- AMO*.D ---
  AMO(14, amoswap.d, 0x1111111180000001, 0x2222222200000005, 0x1111111180000001, 0x2222222200000005)
  AMO(15, amoadd.d,  0x00000000ffffffff, 0x2,                0x00000000ffffffff, 0x0000000100000001)
  AMO(16, amoadd.d,  0xffffffffffffffff, 0x1,                0xffffffffffffffff, 0x0)
  AMO(17, amoxor.d,  0x5555555500ff00ff, 0xffffffff0f0f0f0f, 0x5555555500ff00ff, 0xaaaaaaaa0ff00ff0)
  AMO(18, amoand.d,  0x55555555f0f0f0f0, 0x0f0f0f0fff00ff00, 0x55555555f0f0f0f0, 0x05050505f000f000)
  AMO(19, amoor.d,   0x5555555500f000f0, 0x8000000080000001, 0x5555555500f000f0, 0xd555555580f000f1)
  AMO(20, amomin.d,  0x8000000000000000, 0x1,                0x8000000000000000, 0x8000000000000000)
  AMO(21, amomin.d,  0x0000000000000005, 0xfffffffffffffffe, 0x0000000000000005, 0xfffffffffffffffe)
  AMO(22, amomax.d,  0x8000000000000000, 0x1,                0x8000000000000000, 0x0000000000000001)
  AMO(23, amomax.d,  0x7fffffffffffffff, 0x8000000000000000, 0x7fffffffffffffff, 0x7fffffffffffffff)
  AMO(24, amominu.d, 0x8000000000000000, 0x1,                0x8000000000000000, 0x0000000000000001)
  AMO(25, amominu.d, 0x0000000000000003, 0xffffffffffffffff, 0x0000000000000003, 0x0000000000000003)
  AMO(26, amomaxu.d, 0x8000000000000000, 0x1,                0x8000000000000000, 0x8000000000000000)
  AMO(27, amomaxu.d, 0x0000000000000003, 0xffffffffffffffff, 0x0000000000000003, 0xffffffffffffffff)

  # register aliasing: rd = rs2, rd = rs1, rd = x0
  li t0, 100
  sd t0, 0(a0)
  li a1, 7
  amoadd.d a1, a1, (a0)                 # mem = 107, a1 = 100
  CHECK(28, a1, 100)
  mv a2, a0
  amoadd.d a2, a1, (a2)                 # mem = 207, a2 = 107
  CHECK(29, a2, 107)
  amoadd.d zero, a1, (a0)               # mem = 307
  ld a3, 0(a0)
  CHECK(30, a3, 307)

  # --- LR/SC ---
  li t0, 0xffffffff80000000
  sd t0, 0(a0)
  lr.w a2, (a0)
  CHECK(31, a2, 0xffffffff80000000)     # sign-extended
  li a1, 0x1234
  sc.w a3, a1, (a0)
  CHECK(32, a3, 0)
  ld a3, 0(a0)
  CHECK(33, a3, 0xffffffff00001234)
  sc.w a3, a1, (a0)                     # the reservation was used up
  CHECK(34, a3, 1)
  lr.d a2, (a0)
  li a1, -1
  addi a4, a0, 8
  sc.d a3, a1, (a4)                     # another address: fails, writes nothing
  CHECK(35, a3, 1)
  ld a3, 8(a0)
  CHECK(36, a3, 0)
  sc.d a3, a1, (a0)                     # and that SC cleared the reservation
  CHECK(37, a3, 1)
  lr.d a2, (a0)
  sd a1, 16(a0)                         # an ordinary store keeps it
  ld a3, 16(a0)
  sc.d a3, a1, (a0)
  CHECK(38, a3, 0)
  ld a3, 0(a0)
  CHECK(39, a3, -1)
  lr.d a2, (a0)
  TRAP(40, 11, ecall)                   # a trap clears the reservation
  sc.d a3, zero, (a0)
  CHECK(41, a3, 1)
  lr.w a2, (a0)                         # lr.w then sc.d at the same address succeeds
  sc.d a3, zero, (a0)
  CHECK(42, a3, 0)
  li a5, 5                              # the usual retry loop: atomic add
1:
  lr.d a2, (a0)
  addi a2, a2, 3
  sc.d a3, a2, (a0)
  bnez a3, 1b
  addi a5, a5, -1
  bnez a5, 1b
  ld a3, 0(a0)
  CHECK(43, a3, 15)

  # --- misaligned: LR reports load (4), SC and AMOs report store (6) ---
  addi a4, a0, 2
  TRAP(44, 4, lr.w a2, (a4))
  CHECKR(45, s11, a4)
  TRAP(46, 6, sc.w a2, a1, (a4))
  addi a4, a0, 4
  TRAP(47, 4, lr.d a2, (a4))
  TRAP(48, 6, amoadd.d a2, a1, (a4))
  CHECKR(49, s11, a4)
  addi a4, a0, 1
  TRAP(50, 6, amoswap.w a2, a1, (a4))
  ld a3, 0(a0)
  CHECK(51, a3, 15)                     # nothing was written
  # --- illegal encodings ---
  TRAP(52, 2, .4byte 0x1005a52f | (1 << 20))   # lr.w with rs2 != 0
  TRAP(53, 2, .4byte 0x00b5852f)               # amoadd with funct3 = 0 (byte)
  TRAP(54, 2, .4byte 0x28b5a52f)               # funct5 = 00101: not an AMO
  # --- access faults ---
  li a4, BUSERR_PA
  TRAP_TVAL(55, 5, BUSERR_PA, lr.d a2, (a4))
  TRAP_TVAL(56, 7, BUSERR_PA, amoor.w a2, a1, (a4))
  sc.d a3, a1, (a4)                     # no reservation: fails before any access
  CHECK(57, a3, 1)

  # --- through Sv39, in S mode ---
  li t0, SATP_SV39
  csrw satp, t0
  sfence.vma
  GOTO_S(s_amo)
s_amo:
  li a4, PG(0)                          # S RW, A = D = 0
  li a1, 9
  amoadd.d a2, a1, (a4)                 # sets A and D, adds
  CHECK(58, a2, 0)
  ld a3, 0(a4)
  CHECK(59, a3, 9)
  li a4, PG(7)                          # A = 1, D = 0: lr leaves D clear, sc sets it
  lr.w a2, (a4)
  sc.w a3, a1, (a4)
  CHECK(60, a3, 0)
  li a4, PG(1)                          # read-only: lr works, sc and AMOs page-fault as stores
  lr.d a2, (a4)
  TRAP_TVAL(61, 15, PG(1), sc.d a3, a1, (a4))
  TRAP_TVAL(62, 15, PG(1), amoswap.d a3, a1, (a4))
  li a4, PG(4)
  TRAP_TVAL(63, 13, PG(4), lr.w a2, (a4))
  li a4, PG(12)                         # maps the bus-error region
  TRAP(64, 7, amoadd.w a2, a1, (a4))
  GOTO_M(m_amo)
m_amo:
  li t0, L0E(0)
  ld t1, 0(t0)
  andi t1, t1, 0xc0
  CHECK(65, t1, 0xc0)
  li t0, L0E(7)
  ld t1, 0(t0)
  andi t1, t1, 0xc0
  CHECK(66, t1, 0xc0)
  csrw satp, zero
  sfence.vma
  j pass

  .data
  .align 3
cell: .dword 0, 0, 0, 0
TEST_END
