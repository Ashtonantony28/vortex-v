# The C extension on the PRIV=1 hart (ADR 0018): every RV64C integer instruction by
# its explicit c.* mnemonic, HINTs, the reserved and FP-without-FPU encodings (illegal
# instruction with the 16-bit word in mtval), 32-bit instructions at pc[1] = 1, IALIGN
# = 16 (mepc bit 1, jalr clears bit 0 only), and instructions that straddle a page
# boundary under Sv39 (both pages translated; a fault on the second half reports the
# second page in stval and the instruction's own pc in sepc).
#include "priv_test.h"

#define PG(i)   (VA_PG + (i) * 4096)
#define PPA(i)  (PG_PA + (i) * 4096)
#define ILL16(n, word) TRAP_TVAL(n, 2, word, .2byte word)

TEST_BEGIN
  .option rvc
  la a0, cdata
  la sp, cstack
  # --- quadrant 0 ---
  c.addi4spn a1, sp, 16
  la t0, cstack + 16
  CHECKR(1, a1, t0)
  c.li a2, -17
  CHECK(2, a2, -17)
  c.sd a2, 8(a0)
  c.ld a3, 8(a0)
  CHECK(3, a3, -17)
  c.sw a2, 16(a0)
  c.lw a3, 16(a0)
  CHECK(4, a3, -17)
  ld a3, 16(a0)
  CHECK(5, a3, 0xffffffef)              # c.sw wrote 4 bytes
  c.lw a3, 124(a0)                      # largest offsets
  CHECK(6, a3, 0x600dbeef)
  c.ld a3, 248(a0)
  CHECK(7, a3, 0x0123456789abcdef)
  # --- quadrant 1 ---
  c.nop
  li a1, 10
  c.addi a1, -11
  CHECK(8, a1, -1)
  li a1, 0x7fffffff
  c.addiw a1, 1
  CHECK(9, a1, 0xffffffff80000000)
  c.addi16sp sp, -512
  la t0, cstack - 512
  CHECKR(10, sp, t0)
  c.addi16sp sp, 496
  c.addi16sp sp, 16
  c.lui a1, 0x1f
  CHECK(11, a1, 0x1f000)
  c.lui a1, 0xfffe1
  CHECK(12, a1, 0xfffffffffffe1000)
  li a1, -256
  c.srli a1, 60
  CHECK(13, a1, 0xf)
  li a1, -256
  c.srai a1, 36
  CHECK(14, a1, -1)
  li a1, 0x1ff
  c.andi a1, -16
  CHECK(15, a1, 0x1f0)
  li a1, 100
  li a2, 58
  c.sub a1, a2
  CHECK(16, a1, 42)
  li a1, 0xff
  li a2, 0x0f
  c.xor a1, a2
  CHECK(17, a1, 0xf0)
  c.or a1, a2
  CHECK(18, a1, 0xff)
  c.and a1, a2
  CHECK(19, a1, 0x0f)
  li a1, 0x80000000
  li a2, 1
  c.subw a1, a2
  CHECK(20, a1, 0x7fffffff)
  c.addw a1, a2
  CHECK(21, a1, 0xffffffff80000000)
  li TESTNUM, 22
  c.j 1f
  j fail
1:
  li a1, 0
  c.bnez a1, 9f
  c.beqz a1, 2f
9:
  j fail
2:
  li a1, 1
  c.beqz a1, 9b
  c.bnez a1, 3f
  j fail
3:
  li a1, 3                              # backward branches
4:
  c.addi a1, -1
  c.bnez a1, 4b
  li a2, 2
5:
  c.addi a2, -1
  c.beqz a2, 6f
  c.j 5b
6:
  # --- quadrant 2 ---
  li a1, 1
  c.slli a1, 63
  CHECK(23, a1, 0x8000000000000000)
  li a1, 0x123456789abcdef0
  c.sdsp a1, 24(sp)
  c.ldsp a2, 24(sp)
  CHECKR(24, a2, a1)
  c.swsp a1, 40(sp)
  c.lwsp a2, 40(sp)
  CHECK(25, a2, 0xffffffff9abcdef0)
  c.sdsp a1, 504(sp)                    # largest offsets
  c.ldsp a2, 504(sp)
  CHECKR(26, a2, a1)
  c.swsp a1, 252(sp)
  c.lwsp a2, 252(sp)
  CHECK(27, a2, 0xffffffff9abcdef0)
  c.mv a3, a1
  CHECKR(28, a3, a1)
  li a3, 1
  c.add a3, a1
  li t0, 0x123456789abcdef1
  CHECKR(29, a3, t0)
  li TESTNUM, 30
  la a1, 7f
  c.jr a1
  j fail
7:
  la a1, 8f
  c.jalr a1
after_jalr:
  j fail
8:
  la t0, after_jalr
  CHECKR(31, ra, t0)                    # link = pc + 2
  TRAP(32, 3, c.ebreak)
  CHECKR(33, s8, s11)                   # mtval = the pc of the ebreak
  # --- HINTs execute as no-ops (an unexpected trap fails the test) ---
  li a1, 5
  .2byte 0x0005                         # c.addi x0, 1
  .2byte 0x4015                         # c.li x0, 5
  .2byte 0x802e                         # c.mv x0, a1
  .2byte 0x902e                         # c.add x0, a1
  .2byte 0x0016                         # c.slli x0, 5
  CHECK(34, a1, 5)
  # --- a 32-bit instruction at pc[1] = 1 ---
  .balign 4
  c.nop
  .option push
  .option norvc
  lui a1, 0x12345
  addi a1, a1, 0x678
  .option pop
  c.nop
  CHECK(35, a1, 0x12345678)
  # --- reserved encodings, and the FP forms without an enabled FPU (FS = Off) ---
  ILL16(36, 0x0000)                     # the defined illegal instruction
  ILL16(37, 0x2005)                     # c.addiw x0
  ILL16(38, 0x6101)                     # c.addi16sp 0
  ILL16(39, 0x6081)                     # c.lui x1, 0
  ILL16(40, 0x4002)                     # c.lwsp x0
  ILL16(41, 0x6002)                     # c.ldsp x0
  ILL16(42, 0x8002)                     # c.jr x0
  ILL16(43, 0x9c41)                     # reserved (c.subw slot 2)
  ILL16(44, 0x9c61)                     # reserved (c.subw slot 3)
  ILL16(45, 0x8000)                     # quadrant 0, funct3 100
  ILL16(46, 0x2000)                     # c.fld
  ILL16(47, 0xa000)                     # c.fsd
  ILL16(48, 0x2002)                     # c.fldsp
  ILL16(49, 0xa002)                     # c.fsdsp
  .balign 4
  c.nop
  TRAP_TVAL(50, 2, 0xffffffff, .4byte 0xffffffff)
  # --- IALIGN = 16 ---
  li t0, 0x80002003
  csrw mepc, t0
  csrr t1, mepc
  CHECK(51, t1, 0x80002002)
  li TESTNUM, 52
  la a1, odd_target
  ori a1, a1, 1
  jalr a1                               # bit 0 is cleared; no misaligned-fetch trap exists
  j fail
  .balign 4
  c.nop
odd_target:                             # pc[1] = 1
  # --- across a page boundary (pages 13, 14 are S RWX; 15 is invalid) ---
  la a1, blob
  li a2, PPA(13) + 0xffe                # addi a2, a2, 0x55 over the 13/14 boundary; c.jr ra
  ld t0, 0(a1)
  sh t0, 0(a2)
  srli t0, t0, 16
  sw t0, 2(a2)
  li a2, PPA(14) + 0xffa                # c.jr ra | c.nop ; first half of an addi at 0xffe
  li t0, 0x8082
  sh t0, 0(a2)
  li t0, 0x0001
  sh t0, 2(a2)
  ld t0, 0(a1)
  sh t0, 4(a2)
  fence.i
  li t0, SATP_SV39
  csrw satp, t0
  sfence.vma
  GOTO_S(s_page)
s_page:
  li a2, 0
  li a0, PG(13) + 0xffe
  jalr a0
  CHECK(53, a2, 0x55)
  li a0, PG(14) + 0xffa                 # a 16-bit instruction near the end of the page
  jalr a0
  li a0, PG(14) + 0xffc                 # c.nop, then the straddling addi faults on page 15
  TRAP_TVAL(54, 12, PG(15), jalr a0)
  li t0, PG(14) + 0xffe
  CHECKR(55, s8, t0)                    # epc = the instruction, tval = its second half
  li a0, PG(15)
  TRAP_TVAL(56, 12, PG(15), jalr a0)
  GOTO_M(m_done)
m_done:
  csrw satp, zero
  sfence.vma
  j pass

  .balign 8
blob:
  .option push
  .option norvc
  addi a2, a2, 0x55
  .option pop
  c.jr ra
  .2byte 0

  .data
  .balign 16
cdata:
  .fill 124, 1, 0
  .4byte 0x600dbeef
  .fill 120, 1, 0
  .dword 0x0123456789abcdef
  .fill 512, 1, 0
cstack:
  .fill 512, 1, 0
TEST_END
