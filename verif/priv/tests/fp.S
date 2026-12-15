# F and D on the PRIV=1 FPU=1 hart (ADR 0019): mstatus.FS/SD and the illegal-when-Off
# rule, fcsr/frm/fflags, rounding-mode legality, FLW/FLD/FSW/FSD with NaN-boxing, the
# compressed FP loads/stores, a smoke test of every class of F/D operation against
# well-known bit patterns, FP memory faults, FS from S mode, and an interrupt that
# arrives while the multi-cycle FPU is busy. (Bit-exactness of every operation is the
# job of verif/fpu and the random co-sim; here the point is the integration.)
#include "priv_test.h"

#define FS_MASK    0x6000
#define FS_INITIAL 0x2000
#define FS_CLEAN   0x4000
#define FS_DIRTY   0x6000
#define PG(i)      (VA_PG + (i) * 4096)
#define SET_FS(v)  li t0, FS_MASK; csrc mstatus, t0; li t0, v; csrs mstatus, t0
#define CHECK_FS(n, v) csrr t0, mstatus; li t1, FS_MASK; and t0, t0, t1; CHECK(n, t0, v)
# CHECKD(n, freg, label): the raw 64 bits of freg equal the dword at label
#define CHECKD(n, freg, label) fmv.x.d t0, freg; ld t1, label; CHECKR(n, t0, t1)

TEST_BEGIN
  la a0, fdata
  csrr t0, misa
  andi t0, t0, 0x28
  CHECK(1, t0, 0x28)                    # F and D
  # --- FS = Off after reset: everything F/D is illegal ---
  CHECK_FS(2, 0)
  TRAP(3, 2, fadd.s f1, f2, f3)
  TRAP(4, 2, fld f1, 0(a0))
  TRAP(5, 2, fsw f1, 0(a0))
  TRAP(6, 2, csrr t0, fcsr)
  TRAP(7, 2, csrw frm, zero)
  TRAP(8, 2, fmv.x.d t0, f0)
  TRAP_TVAL(9, 2, 0x2100, .2byte 0x2100)       # c.fld f8, 0(a0)
  # --- FS = Initial: usable; reads do not dirty, the first f write does ---
  SET_FS(FS_INITIAL)
  csrr t0, fcsr
  CHECK(10, t0, 0)
  fmv.x.d t0, f5
  CHECK(11, t0, 0)                      # f registers reset to zero
  CHECK_FS(12, FS_INITIAL)
  csrr t0, mstatus
  srli t0, t0, 63
  CHECK(13, t0, 0)                      # SD clear
  fld f1, 0(a0)                         # 1.5
  CHECK_FS(14, FS_DIRTY)
  csrr t0, mstatus
  srli t0, t0, 63
  CHECK(15, t0, 1)                      # SD = (FS == Dirty)
  csrr t0, sstatus
  li t1, FS_MASK | (1 << 63)
  and t0, t0, t1
  CHECKR(16, t0, t1)                    # sstatus shows FS and SD
  # --- FS = Clean: stores, compares and moves to x leave it; flags and fcsr writes dirty it ---
  SET_FS(FS_CLEAN)
  fsd f1, 64(a0)
  feq.d t0, f1, f1
  CHECK(17, t0, 1)
  fmv.x.d t0, f1
  fclass.d t0, f1
  CHECK(18, t0, 0x40)                   # positive normal
  CHECK_FS(19, FS_CLEAN)
  fcvt.w.d t0, f1                       # 1.5 -> 2, inexact: fflags.NX, an x destination
  CHECK(20, t0, 2)
  CHECK_FS(21, FS_DIRTY)
  csrr t0, fflags
  CHECK(22, t0, 1)
  SET_FS(FS_CLEAN)
  csrw fflags, zero
  CHECK_FS(23, FS_DIRTY)
  SET_FS(FS_CLEAN)
  csrr t0, frm                          # a CSR read does not write
  csrrs t0, fcsr, zero
  CHECK_FS(24, FS_CLEAN)
  # --- fcsr = frm << 5 | fflags, 8 bits ---
  li t0, -1
  csrw fcsr, t0
  csrr t1, fcsr
  CHECK(25, t1, 0xff)
  csrr t1, frm
  CHECK(26, t1, 7)
  csrr t1, fflags
  CHECK(27, t1, 0x1f)
  csrwi frm, 2
  csrwi fflags, 5
  csrr t1, fcsr
  CHECK(28, t1, 0x45)
  # --- rounding modes: dynamic with frm = 5..7 and static 5, 6 are illegal for ops that round ---
  csrwi frm, 5
  TRAP(29, 2, fadd.d f2, f1, f1)
  TRAP(30, 2, fcvt.w.s t0, f1)
  TRAP(31, 2, fsqrt.s f2, f1)
  fsgnj.d f2, f1, f1                    # no rounding: legal
  feq.d t0, f1, f1
  fld f2, 0(a0)
  fadd.d f2, f1, f1, rtz                # a static mode does not look at frm
  csrwi frm, 7
  TRAP(32, 2, fmul.s f2, f1, f1)
  csrwi frm, 0
  TRAP(33, 2, .4byte 0x0210d153)        # fadd.d f2, f1, f1 with rm = 101
  TRAP(34, 2, .4byte 0x0210e153)        # rm = 110
  TRAP(35, 2, .4byte 0x0410f153)        # fmt = 10 (half): not implemented
  TRAP(36, 2, .4byte 0x0610f153)        # fmt = 11 (quad)
  TRAP(37, 2, .4byte 0x5810f153 | (1 << 20))   # fsqrt with rs2 != 0
  csrw fcsr, zero
  # --- loads and stores; NaN-boxing ---
  flw f3, 16(a0)                        # 2.5f
  fmv.x.d t0, f3
  CHECK(38, t0, 0xffffffff40200000)     # boxed
  fmv.x.w t0, f3
  CHECK(39, t0, 0x40200000)
  li t0, -1
  sd t0, 72(a0)
  fsw f1, 72(a0)                        # FSW of a double: its low word, no box check
  ld t0, 72(a0)
  CHECK(40, t0, 0xffffffff00000000)
  fadd.s f4, f1, f3                     # f1 holds a double: as a single it is the canonical NaN
  fmv.x.d t0, f4
  CHECK(41, t0, 0xffffffff7fc00000)
  csrr t0, fflags
  CHECK(42, t0, 0)                      # a quiet NaN: no flag
  fsd f1, 80(a0)
  ld t0, 80(a0)
  CHECK(43, t0, 0x3ff8000000000000)
  li t0, 0x4004000000000000
  fmv.d.x f6, t0
  fmv.x.d t1, f6
  CHECKR(44, t0, t1)
  li t0, 0x12345678c0a00000             # fmv.w.x takes the low word and boxes it
  fmv.w.x f6, t0
  fmv.x.d t1, f6
  CHECK(45, t1, 0xffffffffc0a00000)
  # compressed forms
  mv s0, a0
  c.fld fa0, 8(s0)                      # 2.25
  CHECKD(46, fa0, 8(a0))
  c.fsd fa0, 88(s0)
  ld t0, 88(a0)
  CHECK(47, t0, 0x4002000000000000)
  mv sp, a0
  c.fldsp f20, 0(sp)
  CHECKD(48, f20, 0(a0))
  c.fsdsp f20, 96(sp)
  ld t0, 96(a0)
  CHECK(49, t0, 0x3ff8000000000000)
  # --- operations (frm = RNE) ---
  fld f1, 0(a0)                         # 1.5
  fld f2, 8(a0)                         # 2.25
  fadd.d f3, f1, f2
  li t1, 0x400e000000000000             # 3.75
  fmv.x.d t0, f3
  CHECKR(50, t0, t1)
  fsub.d f3, f1, f2
  li t1, 0xbfe8000000000000             # -0.75
  fmv.x.d t0, f3
  CHECKR(51, t0, t1)
  fmul.d f3, f1, f2
  li t1, 0x400b000000000000             # 3.375
  fmv.x.d t0, f3
  CHECKR(52, t0, t1)
  fmadd.d f3, f1, f2, f1                # 1.5 * 2.25 + 1.5 = 4.875
  li t1, 0x4013800000000000
  fmv.x.d t0, f3
  CHECKR(53, t0, t1)
  fnmsub.d f3, f1, f2, f1               # -(1.5 * 2.25) + 1.5 = -1.875
  li t1, 0xbffe000000000000
  fmv.x.d t0, f3
  CHECKR(54, t0, t1)
  csrr t0, fflags
  CHECK(55, t0, 0)                      # all exact
  fld f4, 24(a0)                        # 0.1
  fld f5, 32(a0)                        # 0.2
  fadd.d f3, f4, f5
  li t1, 0x3fd3333333333334             # 0.30000000000000004
  fmv.x.d t0, f3
  CHECKR(56, t0, t1)
  csrrw t0, fflags, zero
  CHECK(57, t0, 1)                      # NX
  fld f6, 40(a0)                        # 1.0
  fld f7, 48(a0)                        # 3.0
  fdiv.d f3, f6, f7
  li t1, 0x3fd5555555555555
  fmv.x.d t0, f3
  CHECKR(58, t0, t1)
  fdiv.d f3, f6, f7, rup
  li t1, 0x3fd5555555555556
  fmv.x.d t0, f3
  CHECKR(59, t0, t1)
  fmv.d.x f8, zero
  csrw fflags, zero
  fdiv.d f3, f6, f8                     # 1 / 0 = +inf, DZ
  li t1, 0x7ff0000000000000
  fmv.x.d t0, f3
  CHECKR(60, t0, t1)
  csrrw t0, fflags, zero
  CHECK(61, t0, 8)
  fld f9, 56(a0)                        # 2.0
  fsqrt.d f3, f9
  li t1, 0x3ff6a09e667f3bcd
  fmv.x.d t0, f3
  CHECKR(62, t0, t1)
  fneg.d f10, f9
  csrw fflags, zero
  fsqrt.d f3, f10                       # sqrt(-2): canonical NaN, NV
  li t1, 0x7ff8000000000000
  fmv.x.d t0, f3
  CHECKR(63, t0, t1)
  csrrw t0, fflags, zero
  CHECK(64, t0, 0x10)
  fmin.d f3, f1, f10
  fmv.x.d t0, f3
  li t1, 0xc000000000000000
  CHECKR(65, t0, t1)
  fmax.d f3, f1, f10
  CHECKD(66, f3, 0(a0))
  flt.d t0, f10, f1
  CHECK(67, t0, 1)
  fle.d t0, f1, f10
  CHECK(68, t0, 0)
  fsgnjx.d f3, f10, f10
  CHECKD(69, f3, 56(a0))
  fcvt.s.d f11, f4                      # 0.1 -> 0.1f (inexact)
  fmv.x.d t0, f11
  CHECK(70, t0, 0xffffffff3dcccccd)
  fcvt.d.s f12, f11
  li t1, 0x3fb99999a0000000
  fmv.x.d t0, f12
  CHECKR(71, t0, t1)
  li t0, -7
  fcvt.d.w f3, t0
  li t1, 0xc01c000000000000
  fmv.x.d t0, f3
  CHECKR(72, t0, t1)
  li t0, 0xffffffff
  fcvt.s.wu f3, t0
  fmv.x.w t0, f3
  CHECK(73, t0, 0x4f800000)             # 2^32 (rounded up)
  li t0, -1
  fcvt.d.lu f3, t0
  li t1, 0x43f0000000000000             # 2^64
  fmv.x.d t0, f3
  CHECKR(74, t0, t1)
  fcvt.l.d t0, f10, rtz
  CHECK(75, t0, -2)
  fcvt.wu.d t0, f10, rtz                # negative to unsigned: 0, NV
  CHECK(76, t0, 0)
  fld f13, 104(a0)                      # 1e10
  fcvt.w.d t0, f13                      # saturates: 2^31 - 1, NV
  CHECK(77, t0, 0x7fffffff)
  fcvt.lu.d t0, f13
  li t1, 10000000000
  CHECKR(78, t0, t1)
  flw f14, 16(a0)                       # singles: 2.5f * 2.5f + 2.5f = 8.75f
  fmadd.s f15, f14, f14, f14
  fmv.x.w t0, f15
  CHECK(79, t0, 0x410c0000)
  fdiv.s f15, f14, f14
  fmv.x.w t0, f15
  CHECK(80, t0, 0x3f800000)
  fsqrt.s f15, f14
  fmv.x.w t0, f15
  CHECK(81, t0, 0x3fca62c2)
  fclass.s t0, f14
  CHECK(82, t0, 0x40)
  fclass.s t0, f1                       # an unboxed value reads as a quiet NaN
  CHECK(83, t0, 0x200)
  # --- memory faults of FP loads and stores ---
  fld f16, 0(a0)
  TRAP(84, 4, flw f16, 2(a0))           # misaligned (the core traps, ADR 0016)
  TRAP(85, 6, fsd f16, 4(a0))
  li a1, BUSERR_PA
  TRAP_TVAL(86, 5, BUSERR_PA + 8, fld f16, 8(a1))
  TRAP_TVAL(87, 7, BUSERR_PA, fsw f16, 0(a1))
  CHECKD(88, f16, 0(a0))                # a faulting load leaves f[rd] alone
  # --- an interrupt arrives while the FPU works on a divide: taken after it retires ---
  la t0, firq
  csrw mtvec, t0
  li t0, 0x80
  csrw mie, t0
  li s6, 0
  csrr t0, mcycle
  addi t0, t0, 25
  li t1, MTIMECMP
  sd t0, 0(t1)
  csrsi mstatus, MSTATUS_MIE
  fdiv.d f17, f6, f7
  fdiv.d f18, f9, f7
  fsqrt.d f19, f9
  fdiv.d f17, f6, f7
1:
  beqz s6, 1b
  csrci mstatus, MSTATUS_MIE
  li t1, 0x3fd5555555555555
  fmv.x.d t0, f17
  CHECKR(89, t0, t1)
  la t0, mtrap
  csrw mtvec, t0
  # --- S and U mode: sstatus.FS gates the FPU the same way ---
  li t0, SATP_SV39
  csrw satp, t0
  sfence.vma
  GOTO_S(s_fp)
s_fp:
  li a2, PG(10)
  fsd f1, 8(a2)                         # through the DTLB
  fld f21, 8(a2)
  feq.d t0, f21, f1
  CHECK(90, t0, 1)
  li a2, PG(4)
  TRAP_TVAL(91, 13, PG(4) + 16, fld f21, 16(a2))
  li a2, PG(1)
  TRAP_TVAL(92, 15, PG(1), fsd f21, 0(a2))
  li t0, FS_MASK
  csrc sstatus, t0                      # the kernel turns the FPU off
  TRAP(93, 2, fadd.d f1, f1, f1)
  TRAP(94, 2, csrr t0, fflags)
  li t0, FS_INITIAL
  csrs sstatus, t0
  fadd.d f22, f1, f1
  csrr t0, sstatus
  srli t0, t0, 63
  CHECK(95, t0, 1)
  GOTO_M(m_fp)
m_fp:
  csrw satp, zero
  sfence.vma
  j pass

  .align 2
firq:
  addi s6, s6, 1
  li t6, MTIMECMP
  li t3, -1
  sd t3, 0(t6)
  mret

  .data
  .align 4
fdata:
  .double 1.5                           # 0
  .double 2.25                          # 8
  .float 2.5                            # 16
  .word 0
  .double 0.1                           # 24
  .double 0.2                           # 32
  .double 1.0                           # 40
  .double 3.0                           # 48
  .double 2.0                           # 56
  .dword 0, 0, 0, 0, 0                  # 64..96: scratch
  .double 1e10                          # 104
TEST_END
