# Sv39 on the PRIV=1 hart (ADR 0018): translation, superpages, hardware A/D updates,
# page faults with stval, U/S page protection, SUM, MXR, MPRV, sfence.vma, access
# faults during a walk. Page tables: verif/priv/privenv.py standard_map().
#include "priv_test.h"

#define PG(i)   (VA_PG + (i) * 4096)
#define PPA(i)  (PG_PA + (i) * 4096)
#define L0E(i)  (PT_L0 + (i) * 8)
#define PTE_A   0x40
#define PTE_D   0x80

TEST_BEGIN
  li t0, SATP_SV39
  csrw satp, t0
  sfence.vma
  csrw medeleg, zero
  GOTO_S(s_main)

s_main:
  # 1. translate through a 4 KiB page
  li a0, PG(10)
  li t1, 0x1122334455667788
  sd t1, 8(a0)
  ld t2, 8(a0)
  CHECKR(1, t2, t1)
  # 2. A/D: page 0 starts with A = D = 0
  li a0, PG(0)
  ld t2, 0(a0)
  GOTO_M(m_a)
m_a:
  li t0, L0E(0)
  ld t1, 0(t0)
  andi t1, t1, PTE_A | PTE_D
  CHECK(2, t1, PTE_A)                   # a load sets A only
  GOTO_S(s_d)
s_d:
  li a0, PG(0)
  li t1, 77
  sd t1, 16(a0)                         # the TLB entry has D = 0: walks again, sets D
  li a0, PG(7)
  sw t1, 0(a0)                          # A = 1, D = 0 -> D
  # 3. page faults, stval = the virtual address
  li a0, PG(4)
  TRAP_TVAL(3, 13, PG(4) + 8, ld t2, 8(a0))
  TRAP_TVAL(4, 15, PG(4), sd t2, 0(a0))
  li a0, PG(5)
  TRAP_TVAL(5, 13, PG(5), ld t2, 0(a0))
  li a0, PG(1)
  ld t2, 0(a0)                          # read-only: loads work
  TRAP_TVAL(6, 15, PG(1) + 0x10, sd t2, 0x10(a0))
  li a0, PG(3)
  TRAP(7, 13, ld t2, 0(a0))             # execute-only
  li t0, MSTATUS_MXR
  csrs sstatus, t0
  ld t2, 0(a0)                          # MXR: readable
  TRAP(8, 15, sd t2, 0(a0))
  csrc sstatus, t0
  li a0, PG(2)
  TRAP(9, 13, ld t2, 0(a0))             # U page from S without SUM
  TRAP(10, 15, sd t2, 0(a0))
  li t0, MSTATUS_SUM
  csrs sstatus, t0
  ld t2, 0(a0)
  sd t2, 0(a0)
  TRAP_TVAL(11, 12, PG(2), jr a0)       # never executable from S, even with SUM
  csrc sstatus, t0
  li a0, PG(8)
  TRAP(12, 13, ld t2, 0(a0))            # reserved PTE bit
  li a0, VA_MEGA_BAD
  TRAP(13, 13, ld t2, 0(a0))            # misaligned megapage
  li a0, VA_GIGA_BAD
  TRAP(14, 15, sd t2, 0(a0))            # invalid gigapage
  li a0, VA_NONLEAF_A
  TRAP(15, 13, ld t2, 0(a0))            # non-leaf PTE with A set
  li a0, 0x4000000000                   # bit 38 set, bits 63:39 clear: not canonical
  TRAP_TVAL(16, 13, 0x4000000000, ld t2, 0(a0))
  li a0, VA_PT_BUSERR
  TRAP_TVAL(17, 5, VA_PT_BUSERR, ld t2, 0(a0))   # walk reads a PTE from the bus-error region
  TRAP(18, 7, sd t2, 0(a0))
  li a0, PG(12)
  TRAP(19, 5, lw t2, 0(a0))             # the page maps the bus-error region
  TRAP(20, 7, sw t2, 0(a0))
  li a0, PG(10)
  TRAP_TVAL(21, 12, PG(10), jr a0)      # no X
  li a0, PG(4)
  TRAP_TVAL(22, 12, PG(4) + 6, jalr 6(a0))
  # 4. a 2 MiB megapage
  li a0, VA_MEGA + 0x1230
  li t1, 0x0bad0000cafe
  sd t1, 0(a0)
  li a1, VA_MEGA + 0x1ff000
  sd t1, 0x8(a1)                        # last 4 KiB of the megapage
  ld t2, 0(a0)
  CHECKR(23, t2, t1)
  # 5. sfence.vma after changing a PTE: page 10 now maps page 11's frame
  li a0, PG(10)
  ld t3, 8(a0)                          # fill the DTLB with the old mapping
  li t0, L0E(10)
  ld t4, 0(t0)
  li t1, ((PPA(11) >> 12) << 10) | 0xc7 # V R W A D
  sd t1, 0(t0)
  sfence.vma
  li t1, 0x5a5a
  sd t1, 8(a0)
  li a1, PPA(11) + 8                    # the identity gigapage reaches the frame
  ld t2, 0(a1)
  CHECK(24, t2, 0x5a5a)
  sd t4, 0(t0)                          # restore
  sfence.vma
  ld t2, 8(a0)
  CHECKR(25, t2, t3)
  # 6. a fetch sets A: page 11 made RWX with A = D = 0, holding a c.jr ra
  li t0, L0E(11)
  li t1, ((PPA(11) >> 12) << 10) | 0xf  # V R W X
  sd t1, 0(t0)
  sfence.vma
  li a1, PPA(11) + 0x40
  li t1, 0x8082                         # c.jr ra
  sh t1, 0(a1)
  fence.i
  li a0, PG(11) + 0x40
  jalr a0
  # 7. U mode through the user alias
  li t0, MSTATUS_SPP
  csrc sstatus, t0
  la t0, u_main
  li t1, U_ALIAS_OFF
  sub t0, t0, t1
  csrw sepc, t0
  sret

u_main:
  li a0, PG(2)
  li t1, 99
  sd t1, 0x18(a0)
  ld t2, 0x18(a0)
  CHECK(26, t2, 99)
  li a0, PG(10)
  TRAP(27, 13, ld t2, 0(a0))            # S page from U
  li a0, PG(9)
  ld t2, 0(a0)
  TRAP(28, 15, sd t2, 0(a0))            # U read-only
  li a0, PG(11) + 0x40
  TRAP(29, 12, jalr a0)                 # S page: U cannot execute it
  li t0, MSTATUS_SUM                    # sstatus is not accessible from U
  TRAP(30, 2, csrs sstatus, t0)
  GOTO_M_FROM_ALIAS(m_main)

m_main:
  # A/D results
  li t0, L0E(0)
  ld t1, 0(t0)
  andi t1, t1, PTE_A | PTE_D
  CHECK(31, t1, PTE_A | PTE_D)
  li t0, L0E(7)
  ld t1, 0(t0)
  andi t1, t1, PTE_A | PTE_D
  CHECK(32, t1, PTE_A | PTE_D)
  li t0, L0E(11)
  ld t1, 0(t0)
  andi t1, t1, PTE_A | PTE_D
  CHECK(33, t1, PTE_A)                  # fetched, never written
  li t0, L0E(1)
  ld t1, 0(t0)
  andi t1, t1, PTE_D
  CHECK(34, t1, 0)                      # a faulting store sets nothing
  # physical results
  li t0, PPA(10) + 8
  ld t1, 0(t0)
  li t2, 0x1122334455667788
  CHECKR(35, t1, t2)
  li t0, MEGA_PA + 0x1ff008
  ld t1, 0(t0)
  li t2, 0x0bad0000cafe
  CHECKR(36, t1, t2)
  li t0, PPA(2) + 0x18
  ld t1, 0(t0)
  CHECK(37, t1, 99)
  # 8. MPRV: M-mode loads and stores translated as MPP
  li t0, MSTATUS_MPP
  csrc mstatus, t0
  li t0, MSTATUS_MPRV | 0x800           # MPP = S
  csrs mstatus, t0
  li a0, PG(10)
  ld t1, 8(a0)
  li t2, 0x1122334455667788
  CHECKR(38, t1, t2)
  li a0, PG(2)
  TRAP(39, 13, ld t1, 0(a0))            # U page as S without SUM (trap entry sets MPP = M)
  li t0, MSTATUS_MPP
  csrc mstatus, t0                      # MPP = U: the U page is fine
  ld t1, 0x18(a0)
  CHECK(40, t1, 99)
  li t0, MSTATUS_MPRV
  csrc mstatus, t0
  li t0, PG(2)                          # untranslated again: VA_PG is not memory here
  csrw satp, zero
  sfence.vma
TEST_END
