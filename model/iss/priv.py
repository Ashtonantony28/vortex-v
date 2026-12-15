"""Privileged RV64IMAC hart: the golden model of vortex_core with PRIV=1 (ADR 0018).

Extends the M-mode ISS (rv64i.Hart) with what a standard RISC-V OS needs, following
the RISC-V privileged spec v1.12:

  * M, S and U modes; mstatus/sstatus, medeleg/mideleg, mie/mip and sie/sip,
    stvec/sepc/scause/stval/sscratch, satp, sret/mret to any mode, wfi, trap
    delegation and interrupt priority (MEI, MSI, MTI, SEI, SSI, STI);
  * Sv39 paging with hardware A/D updates, superpages, MPRV/SUM/MXR, page faults
    (12/13/15) with the faulting virtual address in xtval; sfence.vma;
  * the A extension (LR/SC with one reservation, cleared by SC and by every trap;
    all AMO*.W/D);
  * the C extension (RV64C, without the FP loads/stores until an FPU exists);
  * access faults (1/5/7) from a `bus_error(paddr)` predicate, which the co-sim
    harness shares with its memory model;
  * cycle/time/instret with mcounteren/scounteren; `time`, `cycle` and the pin
    bits of mip are read from the co-sim (read_override), like mcycle in M1.

This model has no TLB: it walks the page table on every access. The RTL's TLBs
match it whenever software follows the spec (sfence.vma after changing a PTE).
"""
from __future__ import annotations

from .. import fpu_model as fpm
from .rv64i import (CAUSE_ILLEGAL, CAUSE_INTERRUPT, CSR_CYCLE, CSR_INSTRET, CSR_MCAUSE,
                    CSR_MCYCLE, CSR_MEPC, CSR_MHARTID, CSR_MIE, CSR_MINSTRET, CSR_MIP,
                    CSR_MISA, CSR_MLCFG, CSR_MLSTAT, CSR_MSCRATCH, CSR_MSTATUS, CSR_MTVAL,
                    CSR_MTVEC, CSR_MARCHID, CSR_MIMPID, CSR_MVENDORID, INST_EBREAK,
                    INST_ECALL, INST_MRET, INST_WFI, MASK64, RESET_PC, TOHOST_ADDR, Hart,
                    IllegalInstruction, Misaligned, sext, u64)

PRV_U, PRV_S, PRV_M = 0, 1, 3
FETCH, LOAD, STORE = 0, 1, 2

# Exception causes
EXC_FETCH_ACCESS, EXC_BREAKPOINT = 1, 3
EXC_LOAD_MISALIGNED, EXC_LOAD_ACCESS, EXC_STORE_MISALIGNED, EXC_STORE_ACCESS = 4, 5, 6, 7
EXC_ECALL_U = 8
EXC_FETCH_PAGE, EXC_LOAD_PAGE, EXC_STORE_PAGE = 12, 13, 15
PAGE_FAULT = {FETCH: EXC_FETCH_PAGE, LOAD: EXC_LOAD_PAGE, STORE: EXC_STORE_PAGE}
ACCESS_FAULT = {FETCH: EXC_FETCH_ACCESS, LOAD: EXC_LOAD_ACCESS, STORE: EXC_STORE_ACCESS}

# Interrupts
IRQ_SSI, IRQ_MSI, IRQ_STI, IRQ_MTI, IRQ_SEI, IRQ_MEI = 1, 3, 5, 7, 9, 11
IRQ_PRIORITY = (IRQ_MEI, IRQ_MSI, IRQ_MTI, IRQ_SEI, IRQ_SSI, IRQ_STI)
S_IRQS = (1 << IRQ_SSI) | (1 << IRQ_STI) | (1 << IRQ_SEI)
M_IRQS = (1 << IRQ_MSI) | (1 << IRQ_MTI) | (1 << IRQ_MEI)
# mip bits driven by pins (the co-sim reads them from the RTL): MSIP, MTIP, MEIP, SEIP
MIP_PIN_MASK = M_IRQS | (1 << IRQ_SEI)

# CSRs added by S/U mode
CSR_SSTATUS, CSR_SIE, CSR_STVEC, CSR_SCOUNTEREN, CSR_SENVCFG = 0x100, 0x104, 0x105, 0x106, 0x10A
CSR_SSCRATCH, CSR_SEPC, CSR_SCAUSE, CSR_STVAL, CSR_SIP = 0x140, 0x141, 0x142, 0x143, 0x144
CSR_SATP = 0x180
CSR_MEDELEG, CSR_MIDELEG, CSR_MCOUNTEREN, CSR_MENVCFG = 0x302, 0x303, 0x306, 0x30A
CSR_MCOUNTINHIBIT, CSR_PMPCFG0, CSR_PMPCFG2 = 0x320, 0x3A0, 0x3A2
CSR_TIME, CSR_MCONFIGPTR = 0xC01, 0xF15

PRIV_CSRS = frozenset({
    CSR_SSTATUS, CSR_SIE, CSR_STVEC, CSR_SCOUNTEREN, CSR_SENVCFG, CSR_SSCRATCH, CSR_SEPC,
    CSR_SCAUSE, CSR_STVAL, CSR_SIP, CSR_SATP, CSR_MSTATUS, CSR_MISA, CSR_MEDELEG, CSR_MIDELEG,
    CSR_MIE, CSR_MTVEC, CSR_MCOUNTEREN, CSR_MENVCFG, CSR_MCOUNTINHIBIT, CSR_MSCRATCH, CSR_MEPC,
    CSR_MCAUSE, CSR_MTVAL, CSR_MIP, CSR_PMPCFG0, CSR_PMPCFG2, CSR_MCYCLE, CSR_MINSTRET,
    CSR_CYCLE, CSR_TIME, CSR_INSTRET, CSR_MVENDORID, CSR_MARCHID, CSR_MIMPID, CSR_MHARTID,
    CSR_MCONFIGPTR, CSR_MLCFG, CSR_MLSTAT})


def csr_exists(csr: int) -> bool:
    return (csr in PRIV_CSRS
            or 0xC03 <= csr <= 0xC1F or 0xB03 <= csr <= 0xB1F      # hpmcounter3-31
            or 0x323 <= csr <= 0x33F                                 # mhpmevent3-31
            or 0x3B0 <= csr <= 0x3BF                                 # pmpaddr0-15
            or 0x7A0 <= csr <= 0x7A3)                                # tselect, tdata1-3 (RAZ/WI)


# mstatus fields
MS_SIE, MS_MIE, MS_SPIE, MS_MPIE, MS_SPP = 1 << 1, 1 << 3, 1 << 5, 1 << 7, 1 << 8
MS_MPP_SHIFT = 11
MS_MPP = 3 << MS_MPP_SHIFT
MS_MPRV, MS_SUM, MS_MXR, MS_TVM, MS_TW, MS_TSR = (1 << 17, 1 << 18, 1 << 19, 1 << 20,
                                                  1 << 21, 1 << 22)
MS_UXL_SXL = (2 << 32) | (2 << 34)
MSTATUS_WMASK = (MS_SIE | MS_MIE | MS_SPIE | MS_MPIE | MS_SPP | MS_MPP | MS_MPRV | MS_SUM
                 | MS_MXR | MS_TVM | MS_TW | MS_TSR)
SSTATUS_WMASK = MS_SIE | MS_SPIE | MS_SPP | MS_SUM | MS_MXR
SSTATUS_RMASK = SSTATUS_WMASK | (3 << 32)
# F/D (ADR 0019): mstatus.FS (Off/Initial/Clean/Dirty) and SD = (FS == Dirty)
MS_FS_SHIFT = 13
MS_FS = 3 << MS_FS_SHIFT
MS_SD = 1 << 63
CSR_FFLAGS, CSR_FRM, CSR_FCSR = 0x001, 0x002, 0x003
FP_CSRS = (CSR_FFLAGS, CSR_FRM, CSR_FCSR)
MISA_FD = (1 << 3) | (1 << 5)
FP_OPCODES = (fpm.OPC_LOAD_FP, fpm.OPC_STORE_FP, fpm.OPC_FMADD, fpm.OPC_FMSUB,
              fpm.OPC_FNMSUB, fpm.OPC_FNMADD, fpm.OPC_OP_FP)
MEDELEG_WMASK = 0xB3FF
COUNTEREN_WMASK = 0b111
MISA_PRIV = (2 << 62) | (1 << 0) | (1 << 2) | (1 << 8) | (1 << 12) | (1 << 18) | (1 << 20) \
    | (1 << 23)                                     # RV64 A C I M S U X(mlacc)

# Sv39
PTE_V, PTE_R, PTE_W, PTE_X, PTE_U, PTE_G, PTE_A, PTE_D = (1 << i for i in range(8))
SATP_BARE, SATP_SV39 = 0, 8
PPN_MASK = (1 << 44) - 1
INST_SRET = 0x10200073


class Trap(Exception):
    """A synchronous exception with its cause and xtval."""

    def __init__(self, cause: int, tval: int = 0):
        super().__init__(f"trap cause {cause} tval {tval:#x}")
        self.cause, self.tval = cause, u64(tval)


# --- RV64C expansion ---------------------------------------------------------

def _bits(x: int, hi: int, lo: int) -> int:
    return (x >> lo) & ((1 << (hi - lo + 1)) - 1)


def _i(imm, rs1, f3, rd, opc):
    return ((imm & 0xFFF) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | opc


def _s(imm, rs2, rs1, f3, opc):
    imm &= 0xFFF
    return ((imm >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | ((imm & 0x1F) << 7) | opc


def _r(f7, rs2, rs1, f3, rd, opc):
    return (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | opc


def _b(imm, rs1, f3):
    imm &= 0x1FFF
    return (((imm >> 12) & 1) << 31) | (((imm >> 5) & 0x3F) << 25) | (rs1 << 15) | (f3 << 12) \
        | (((imm >> 1) & 0xF) << 8) | (((imm >> 11) & 1) << 7) | 0x63


def _j(imm, rd):
    imm &= 0x1FFFFF
    return (((imm >> 20) & 1) << 31) | (((imm >> 1) & 0x3FF) << 21) | (((imm >> 11) & 1) << 20) \
        | (((imm >> 12) & 0xFF) << 12) | (rd << 7) | 0x6F


def _sx(v: int, bits: int) -> int:
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def expand_rvc(c: int, fp: bool = False) -> int:
    """Expand a 16-bit RV64C instruction to its 32-bit equivalent, or raise
    IllegalInstruction (reserved encodings; the FP loads/stores unless `fp`: C.FLD,
    C.FSD, C.FLDSP and C.FSDSP expand to FLD/FSD, ADR 0019)."""
    op, f3 = c & 3, _bits(c, 15, 13)
    rd = _bits(c, 11, 7)
    rs2 = _bits(c, 6, 2)
    rdp, rs1p, rs2p = 8 + _bits(c, 4, 2), 8 + _bits(c, 9, 7), 8 + _bits(c, 4, 2)
    imm6 = _sx((_bits(c, 12, 12) << 5) | _bits(c, 6, 2), 6)
    shamt = (_bits(c, 12, 12) << 5) | _bits(c, 6, 2)
    lw_off = (_bits(c, 5, 5) << 6) | (_bits(c, 12, 10) << 3) | (_bits(c, 6, 6) << 2)
    ld_off = (_bits(c, 6, 5) << 6) | (_bits(c, 12, 10) << 3)

    def ill(why):
        raise IllegalInstruction(f"illegal compressed 0x{c:04x}: {why}")

    if op == 0:
        if f3 == 0:
            imm = (_bits(c, 10, 7) << 6) | (_bits(c, 12, 11) << 4) | (_bits(c, 5, 5) << 3) \
                | (_bits(c, 6, 6) << 2)
            if imm == 0:
                ill("c.addi4spn with zero immediate")
            return _i(imm, 2, 0, rdp, 0x13)
        if f3 == 2:
            return _i(lw_off, rs1p, 2, rdp, 0x03)
        if f3 == 3:
            return _i(ld_off, rs1p, 3, rdp, 0x03)
        if f3 == 6:
            return _s(lw_off, rs2p, rs1p, 2, 0x23)
        if f3 == 7:
            return _s(ld_off, rs2p, rs1p, 3, 0x23)
        if fp and f3 == 1:
            return _i(ld_off, rs1p, 3, rdp, 0x07)                  # c.fld
        if fp and f3 == 5:
            return _s(ld_off, rs2p, rs1p, 3, 0x27)                 # c.fsd
        ill("reserved or FP quadrant-0 encoding")
    if op == 1:
        if f3 == 0:
            return _i(imm6, rd, 0, rd, 0x13)                       # c.addi
        if f3 == 1:
            if rd == 0:
                ill("c.addiw rd=0")
            return _i(imm6, rd, 0, rd, 0x1B)
        if f3 == 2:
            return _i(imm6, 0, 0, rd, 0x13)                        # c.li
        if f3 == 3:
            if rd == 2:
                imm = _sx((_bits(c, 12, 12) << 9) | (_bits(c, 4, 3) << 7) | (_bits(c, 5, 5) << 6)
                          | (_bits(c, 2, 2) << 5) | (_bits(c, 6, 6) << 4), 10)
                if imm == 0:
                    ill("c.addi16sp zero")
                return _i(imm, 2, 0, 2, 0x13)
            if imm6 == 0:
                ill("c.lui zero")
            return ((imm6 & 0xFFFFF) << 12) | (rd << 7) | 0x37
        if f3 == 4:
            f2 = _bits(c, 11, 10)
            if f2 == 0:
                return _i(shamt, rs1p, 5, rs1p, 0x13)               # c.srli
            if f2 == 1:
                return _i(shamt | 0x400, rs1p, 5, rs1p, 0x13)       # c.srai
            if f2 == 2:
                return _i(imm6, rs1p, 7, rs1p, 0x13)                # c.andi
            sel = _bits(c, 6, 5)
            if not _bits(c, 12, 12):
                f7, f3r = [(0x20, 0), (0, 4), (0, 6), (0, 7)][sel]
                return _r(f7, rs2p, rs1p, f3r, rs1p, 0x33)
            if sel == 0:
                return _r(0x20, rs2p, rs1p, 0, rs1p, 0x3B)         # c.subw
            if sel == 1:
                return _r(0, rs2p, rs1p, 0, rs1p, 0x3B)            # c.addw
            ill("reserved c.subw/addw slot")
        if f3 == 5:
            imm = _sx((_bits(c, 12, 12) << 11) | (_bits(c, 8, 8) << 10) | (_bits(c, 10, 9) << 8)
                      | (_bits(c, 6, 6) << 7) | (_bits(c, 7, 7) << 6) | (_bits(c, 2, 2) << 5)
                      | (_bits(c, 11, 11) << 4) | (_bits(c, 5, 3) << 1), 12)
            return _j(imm, 0)
        imm = _sx((_bits(c, 12, 12) << 8) | (_bits(c, 6, 5) << 6) | (_bits(c, 2, 2) << 5)
                  | (_bits(c, 11, 10) << 3) | (_bits(c, 4, 3) << 1), 9)
        return _b(imm, rs1p, 0 if f3 == 6 else 1)
    # op == 2
    if f3 == 0:
        return _i(shamt, rd, 1, rd, 0x13)                          # c.slli
    if f3 == 2:
        if rd == 0:
            ill("c.lwsp rd=0")
        imm = (_bits(c, 3, 2) << 6) | (_bits(c, 12, 12) << 5) | (_bits(c, 6, 4) << 2)
        return _i(imm, 2, 2, rd, 0x03)
    if f3 == 3:
        if rd == 0:
            ill("c.ldsp rd=0")
        imm = (_bits(c, 4, 2) << 6) | (_bits(c, 12, 12) << 5) | (_bits(c, 6, 5) << 3)
        return _i(imm, 2, 3, rd, 0x03)
    if f3 == 4:
        if not _bits(c, 12, 12):
            if rs2 == 0:
                if rd == 0:
                    ill("c.jr x0")
                return _i(0, rd, 0, 0, 0x67)                       # c.jr
            return _r(0, rs2, 0, 0, rd, 0x33)                      # c.mv
        if rd == 0 and rs2 == 0:
            return INST_EBREAK
        if rs2 == 0:
            return _i(0, rd, 0, 1, 0x67)                           # c.jalr
        return _r(0, rs2, rd, 0, rd, 0x33)                         # c.add
    if f3 == 6:
        imm = (_bits(c, 8, 7) << 6) | (_bits(c, 12, 9) << 2)
        return _s(imm, rs2, 2, 2, 0x23)
    if f3 == 7:
        imm = (_bits(c, 9, 7) << 6) | (_bits(c, 12, 10) << 3)
        return _s(imm, rs2, 2, 3, 0x23)
    if fp and f3 == 1:
        imm = (_bits(c, 4, 2) << 6) | (_bits(c, 12, 12) << 5) | (_bits(c, 6, 5) << 3)
        return _i(imm, 2, 3, rd, 0x07)                             # c.fldsp
    if fp and f3 == 5:
        imm = (_bits(c, 9, 7) << 6) | (_bits(c, 12, 10) << 3)
        return _s(imm, rs2, 2, 3, 0x27)                            # c.fsdsp
    ill("FP quadrant-2 encoding")
    return 0  # unreachable


# --- The hart ----------------------------------------------------------------

class PrivHart(Hart):
    """RV64IMAC + Xmlacc hart with M/S/U and Sv39 (vortex_core PRIV=1); with
    `fpu=True` also F and D, i.e. RV64GC (vortex_core PRIV=1 FPU=1, ADR 0019):
    f0-f31, fcsr, mstatus.FS/SD, every FP result from model/fpu_model.py."""

    def __init__(self, mem=None, reset_pc: int = RESET_PC, tohost_addr: int = TOHOST_ADDR,
                 hartid: int = 0, bus_error=None, fpu: bool = False):
        self.hartid = hartid
        self.fpu = fpu
        self.ms_wmask = MSTATUS_WMASK | (MS_FS if fpu else 0)
        self.ss_wmask = SSTATUS_WMASK | (MS_FS if fpu else 0)
        self.bus_error = bus_error or (lambda pa: False)
        super().__init__(mem=mem, reset_pc=reset_pc, tohost_addr=tohost_addr,
                         ecall_halts=False, traps=True)

    def reset(self) -> None:
        super().reset()
        self.priv = PRV_M
        self.mstatus = MS_MPP                      # MPP = M after reset (as the M1 core)
        self.medeleg = self.mideleg = 0
        self.mip_sw = 0                            # SSIP, STIP, SEIP (software bits)
        self.stvec = self.sscratch = self.sepc = self.scause = self.stval = 0
        self.satp = 0
        self.mcounteren = self.scounteren = 0
        self.resv: int | None = None
        self.f = [0] * 32                          # FP registers (raw 64-bit, NaN-boxed singles)
        self.fcsr = 0                              # frm << 5 | fflags
        self.pins = 0                              # pin bits of mip for interrupt checks

    # -- address translation -------------------------------------------------
    def _data_priv(self) -> int:
        if self.priv == PRV_M and self.mstatus & MS_MPRV:
            return (self.mstatus >> MS_MPP_SHIFT) & 3
        return self.priv

    def translate(self, va: int, acc: int) -> int:
        """Virtual -> physical for an access of kind `acc`, with hardware A/D updates.
        Raises Trap with a page fault or (for a PTE access) an access fault."""
        prv = self.priv if acc == FETCH else self._data_priv()
        if (self.satp >> 60) != SATP_SV39 or prv == PRV_M:
            return va
        if sext(va, 39) != va:
            raise Trap(PAGE_FAULT[acc], va)
        a = (self.satp & PPN_MASK) << 12
        for lvl in (2, 1, 0):
            pte_addr = a + (((va >> (12 + 9 * lvl)) & 0x1FF) << 3)
            if self.bus_error(pte_addr):
                raise Trap(ACCESS_FAULT[acc], va)
            pte = self.mem.load(pte_addr, 8)
            if not (pte & PTE_V) or (not (pte & PTE_R) and (pte & PTE_W)) or (pte >> 54):
                raise Trap(PAGE_FAULT[acc], va)
            ppn = (pte >> 10) & PPN_MASK
            if pte & (PTE_R | PTE_X):
                if ppn & ((1 << (9 * lvl)) - 1):
                    raise Trap(PAGE_FAULT[acc], va)           # misaligned superpage
                u = bool(pte & PTE_U)
                if acc == FETCH:
                    ok = bool(pte & PTE_X) and (u if prv == PRV_U else not u)
                else:
                    uok = u if prv == PRV_U else (not u or bool(self.mstatus & MS_SUM))
                    if acc == LOAD:
                        ok = uok and bool((pte & PTE_R) or ((self.mstatus & MS_MXR)
                                                            and (pte & PTE_X)))
                    else:
                        ok = uok and bool(pte & PTE_W)
                if not ok:
                    raise Trap(PAGE_FAULT[acc], va)
                if not (pte & PTE_A) or (acc == STORE and not (pte & PTE_D)):
                    new = pte | PTE_A | (PTE_D if acc == STORE else 0)
                    if self.bus_error(pte_addr):
                        raise Trap(ACCESS_FAULT[acc], va)
                    self.mem.store(pte_addr, 8, new)
                low = (1 << (12 + 9 * lvl)) - 1
                return ((ppn << 12) & ~low) | (va & low)
            if lvl == 0 or pte & (PTE_A | PTE_D | PTE_U):
                raise Trap(PAGE_FAULT[acc], va)
            a = ppn << 12
        raise AssertionError("unreachable")

    def _phys(self, va: int, acc: int) -> int:
        pa = self.translate(va, acc)
        if self.bus_error(pa):
            raise Trap(ACCESS_FAULT[acc], va)
        return pa

    def _mem_load(self, addr: int, size: int) -> int:
        return self.mem.load(self._phys(addr, LOAD), size)

    def _mem_store(self, addr: int, size: int, data: int) -> int:
        pa = self._phys(addr, STORE)
        self.mem.store(pa, size, data)
        return pa

    def _check_target(self, target: int) -> None:
        if target & 1:                               # IALIGN = 16 with C
            raise Misaligned(0, target)

    # -- fetch -----------------------------------------------------------------
    def _fetch16(self, va: int) -> int:
        return self.mem.load(self._phys(va, FETCH), 2)

    def step(self) -> dict:
        if self.halted:
            return {"pc": self.pc, "inst": 0, "rd": None, "rd_val": 0,
                    "mem_write": None, "halted": True}
        pc = self.pc & MASK64
        self.mcycle = u64(self.mcycle + 1)
        raw = 0
        try:
            raw = self._fetch16(pc)
            if raw & 3 == 3:
                raw |= self._fetch16(u64(pc + 2)) << 16
                self.ilen, inst = 4, raw
            else:
                self.ilen = 2
                inst = expand_rvc(raw, self.fpu and bool(self.mstatus & MS_FS))
            return self._exec(pc, inst)
        except IllegalInstruction:
            return self._trap(pc, raw, CAUSE_ILLEGAL, raw)
        except Misaligned as m:
            return self._trap(pc, raw, m.cause, m.tval)
        except Trap as t:
            return self._trap(pc, raw, t.cause, t.tval)

    # -- traps and interrupts --------------------------------------------------
    def _trap(self, pc: int, inst: int, cause: int, tval: int) -> dict:
        irq = bool(cause & CAUSE_INTERRUPT)
        code = cause & 63
        self.resv = None
        deleg = self.priv != PRV_M and (((self.mideleg if irq else self.medeleg) >> code) & 1)
        if deleg:
            self.sepc, self.scause, self.stval = pc & ~1 & MASK64, cause, u64(tval)
            sie = self.mstatus & MS_SIE
            self.mstatus &= ~(MS_SIE | MS_SPIE | MS_SPP)
            self.mstatus |= (MS_SPIE if sie else 0) | (MS_SPP if self.priv == PRV_S else 0)
            self.priv = PRV_S
            tvec = self.stvec
        else:
            self.mepc, self.mcause, self.mtval = pc & ~1 & MASK64, cause, u64(tval)
            mie = self.mstatus & MS_MIE
            self.mstatus &= ~(MS_MIE | MS_MPIE | MS_MPP)
            self.mstatus |= (MS_MPIE if mie else 0) | (self.priv << MS_MPP_SHIFT)
            self.priv = PRV_M
            tvec = self.mtvec
        base = tvec & ~3 & MASK64
        self.pc = u64(base + 4 * code) if (irq and tvec & 1) else base
        self.inst_count += 1
        return {"pc": pc, "inst": inst, "rd": None, "rd_val": 0,
                "mem_write": None, "halted": False, "trap": cause}

    def mip(self, pins: int | None = None) -> int:
        """mip as read: the software bits OR the pin bits (`pins`, default the last set)."""
        return self.mip_sw | ((self.pins if pins is None else pins) & MIP_PIN_MASK)

    def pending_interrupt(self, mip: int) -> int | None:
        """The interrupt the hart takes with these pin levels (mip pin bits), or None."""
        pend = self.mip(mip) & self.mie
        m_en = self.priv != PRV_M or bool(self.mstatus & MS_MIE)
        s_en = self.priv == PRV_U or (self.priv == PRV_S and bool(self.mstatus & MS_SIE))
        for en, mask in ((m_en, ~self.mideleg), (s_en, self.mideleg)):
            if en:
                for code in IRQ_PRIORITY:
                    if pend & mask & (1 << code):
                        return code
        return None

    # -- CSRs ------------------------------------------------------------------
    def _status(self) -> int:
        """mstatus as read: UXL/SXL, and SD when FS is Dirty."""
        v = self.mstatus | MS_UXL_SXL
        return v | MS_SD if (v & MS_FS) == MS_FS else v

    def _csr_ok(self, csr: int, writes: bool) -> bool:
        if csr in FP_CSRS:
            return self.fpu and bool(self.mstatus & MS_FS)
        if not csr_exists(csr) or ((csr >> 8) & 3) > self.priv:
            return False
        if writes and (csr >> 10) == 3:
            return False
        if 0xC00 <= csr <= 0xC1F:
            bit = 1 << (csr & 31)
            if self.priv == PRV_S and not self.mcounteren & bit:
                return False
            if self.priv == PRV_U and not (self.mcounteren & self.scounteren & bit):
                return False
        if csr == CSR_SATP and self.priv == PRV_S and self.mstatus & MS_TVM:
            return False
        return True

    def _csr_read(self, csr: int) -> int:
        ov = self.read_override
        if csr in (CSR_MIP, CSR_SIP):
            pins = (u64(ov) if ov is not None else self.pins) & MIP_PIN_MASK
            v = self.mip(pins)
            return v & self.mideleg if csr == CSR_SIP else v
        if csr == CSR_TIME:
            return self.mcycle if ov is None else u64(ov)
        if csr == CSR_MSTATUS:
            return self._status()
        if csr == CSR_SSTATUS:
            return self._status() & (SSTATUS_RMASK | MS_FS | MS_SD)
        if csr == CSR_MISA:
            return MISA_PRIV | (MISA_FD if self.fpu else 0)
        if csr == CSR_FFLAGS:
            return self.fcsr & 0x1F
        if csr == CSR_FRM:
            return self.fcsr >> 5
        if csr == CSR_FCSR:
            return self.fcsr
        if csr == CSR_SIE:
            return self.mie & self.mideleg
        simple = {CSR_STVEC: self.stvec, CSR_SCOUNTEREN: self.scounteren,
                  CSR_SSCRATCH: self.sscratch, CSR_SEPC: self.sepc, CSR_SCAUSE: self.scause,
                  CSR_STVAL: self.stval, CSR_SATP: self.satp, CSR_MEDELEG: self.medeleg,
                  CSR_MIDELEG: self.mideleg, CSR_MCOUNTEREN: self.mcounteren,
                  CSR_MHARTID: self.hartid}
        if csr in simple:
            return simple[csr]
        if csr in (CSR_MCYCLE, CSR_CYCLE, CSR_MIE, CSR_MTVEC, CSR_MSCRATCH, CSR_MEPC,
                   CSR_MCAUSE, CSR_MTVAL, CSR_MINSTRET, CSR_INSTRET, CSR_MLSTAT):
            return super()._csr_read(csr)
        return 0                                       # RAZ: envcfg, pmp, hpm, IDs, mlcfg

    def _csr_write(self, csr: int, op: int, src: int, old: int) -> bool:
        if csr in (CSR_MIP, CSR_SIP):                  # read-modify-write uses SEIP's sw bit
            old = (old & ~(1 << IRQ_SEI)) | (self.mip_sw & (1 << IRQ_SEI))
            if csr == CSR_SIP:
                old &= self.mideleg
        if csr == CSR_MLSTAT:
            return super()._csr_write(csr, op, src, old)
        new = {0b01: src, 0b10: old | src, 0b11: old & ~src}[op] & MASK64
        if csr in FP_CSRS:                            # any write makes FS Dirty
            if csr == CSR_FFLAGS:
                self.fcsr = (self.fcsr & 0xE0) | (new & 0x1F)
            elif csr == CSR_FRM:
                self.fcsr = (self.fcsr & 0x1F) | ((new & 7) << 5)
            else:
                self.fcsr = new & 0xFF
            self.mstatus |= MS_FS
        elif csr == CSR_MSTATUS:
            v = new & self.ms_wmask
            if (v & MS_MPP) == (2 << MS_MPP_SHIFT):
                v &= ~MS_MPP                           # WARL: reserved MPP=2 -> U
            self.mstatus = v
        elif csr == CSR_SSTATUS:
            self.mstatus = (self.mstatus & ~self.ss_wmask) | (new & self.ss_wmask)
        elif csr == CSR_MIE:
            self.mie = new & (S_IRQS | M_IRQS)
        elif csr == CSR_SIE:
            self.mie = (self.mie & ~self.mideleg) | (new & self.mideleg)
        elif csr == CSR_MIP:
            self.mip_sw = new & S_IRQS
        elif csr == CSR_SIP:
            m = self.mideleg & (1 << IRQ_SSI)
            self.mip_sw = (self.mip_sw & ~m) | (new & m)
        elif csr in (CSR_MTVEC, CSR_STVEC):
            v = new & ~2 & MASK64
            if csr == CSR_MTVEC:
                self.mtvec = v
            else:
                self.stvec = v
        elif csr == CSR_MEPC:
            self.mepc = new & ~1 & MASK64
        elif csr == CSR_SEPC:
            self.sepc = new & ~1 & MASK64
        elif csr == CSR_MEDELEG:
            self.medeleg = new & MEDELEG_WMASK
        elif csr == CSR_MIDELEG:
            self.mideleg = new & S_IRQS
        elif csr == CSR_MCOUNTEREN:
            self.mcounteren = new & COUNTEREN_WMASK
        elif csr == CSR_SCOUNTEREN:
            self.scounteren = new & COUNTEREN_WMASK
        elif csr == CSR_SATP:
            if (new >> 60) in (SATP_BARE, SATP_SV39):
                self.satp = new & ((0xF << 60) | PPN_MASK)
        elif csr == CSR_SSCRATCH:
            self.sscratch = new
        elif csr == CSR_SCAUSE:
            self.scause = new
        elif csr == CSR_STVAL:
            self.stval = new
        elif csr in (CSR_MSCRATCH, CSR_MCAUSE, CSR_MTVAL, CSR_MCYCLE, CSR_MINSTRET):
            return super()._csr_write(csr, op, src, old)
        return False                                   # RAZ/WI and read-only

    # -- execution -------------------------------------------------------------
    def _done(self, pc: int, inst: int, rd: int | None, val: int, next_pc: int,
              no_count: bool = False, mem_write=None) -> dict:
        rec = {"pc": pc, "inst": inst, "rd": rd, "rd_val": 0, "mem_write": mem_write,
               "halted": False}
        if rd is not None and rd != 0:
            self.wr_reg(rd, val)
            rec["rd_val"] = u64(val)
        self.pc = next_pc & MASK64
        self.inst_count += 1
        if not no_count:
            self.minstret = u64(self.minstret + 1)
        return rec

    def _exec(self, pc: int, inst: int) -> dict:
        opcode = inst & 0x7F
        if opcode == 0x2F:
            return self._amo(pc, inst)
        if opcode == 0x73:
            return self._system(pc, inst)
        if opcode in FP_OPCODES:
            return self._fp(pc, inst)
        return super()._exec(pc, inst)

    # -- F and D (ADR 0019) ----------------------------------------------------
    def _done_f(self, pc: int, inst: int, rd: int, val: int) -> dict:
        """Retire an instruction that writes f[rd] (FS becomes Dirty)."""
        rec = self._done(pc, inst, None, 0, u64(pc + self.ilen))
        self.f[rd] = val & MASK64
        self.mstatus |= MS_FS
        rec.update(rd=rd, rd_val=val & MASK64, rd_fp=True)
        return rec

    def _fp(self, pc: int, inst: int) -> dict:
        d = fpm.decode_fp(inst) if self.fpu and self.mstatus & MS_FS else None
        if d is None:
            raise IllegalInstruction(f"FP 0x{inst:08x} (no FPU, FS = Off, or not F/D)")
        op, fmt, rd = d["op"], d["fmt"], d["rd"]
        nxt = u64(pc + self.ilen)
        if isinstance(op, str):                                   # FLW FLD FSW FSD
            size = 4 if fmt == fpm.FMT_S else 8
            if op[1] == "L":
                addr = u64(self.rd_reg(d["rs1"]) + self._imm_i(inst))
                self._check_addr(addr, size, EXC_LOAD_MISALIGNED)
                raw = self._mem_load(addr, size)
                return self._done_f(pc, inst, rd, fpm.box(fmt, raw))   # FLW NaN-boxes
            addr = u64(self.rd_reg(d["rs1"]) + self._imm_s(inst))
            self._check_addr(addr, size, EXC_STORE_MISALIGNED)
            data = self.f[d["rs2"]] & ((1 << (8 * size)) - 1)     # FSW: low word, no box check
            pa = self._mem_store(addr, size, data)
            rec = self._done(pc, inst, None, 0, nxt, mem_write=(pa, size, data))
            self._tohost(pa, data, rec)
            return rec
        frm = self.fcsr >> 5
        if fpm.uses_rm(op) and (frm if d["rm"] == fpm.RM_DYN else d["rm"]) > fpm.RM_RMM:
            raise IllegalInstruction(f"FP 0x{inst:08x}: reserved rounding mode")
        a = self.rd_reg(d["rs1"]) if d["rs1_int"] else self.f[d["rs1"]]
        res, flags = fpm.fpu_exec(op, fmt, d["rm"], a, self.f[d["rs2"]], self.f[d["rs3"]], frm)
        if flags:                                                 # accrued flags: Dirty
            self.fcsr |= flags
            self.mstatus |= MS_FS
        if d["rd_int"]:
            return self._done(pc, inst, rd, res, nxt)
        return self._done_f(pc, inst, rd, res)

    def _system(self, pc: int, inst: int) -> dict:
        f3 = (inst >> 12) & 7
        rd, rs1 = (inst >> 7) & 0x1F, (inst >> 15) & 0x1F
        nxt = u64(pc + self.ilen)
        prv, ms = self.priv, self.mstatus
        if f3 == 0:
            if inst == INST_ECALL:
                raise Trap(EXC_ECALL_U + prv, 0)
            if inst == INST_EBREAK:
                raise Trap(EXC_BREAKPOINT, pc)
            if inst == INST_MRET and prv == PRV_M:
                mpp = (ms >> MS_MPP_SHIFT) & 3
                ms = (ms & ~(MS_MIE | MS_MPIE | MS_MPP)) | MS_MPIE \
                    | (MS_MIE if ms & MS_MPIE else 0)
                if mpp != PRV_M:
                    ms &= ~MS_MPRV
                self.mstatus, self.priv = ms, mpp
                return self._done(pc, inst, None, 0, self.mepc)
            if inst == INST_SRET and (prv == PRV_M or (prv == PRV_S and not ms & MS_TSR)):
                spp = PRV_S if ms & MS_SPP else PRV_U
                ms = (ms & ~(MS_SIE | MS_SPIE | MS_SPP | MS_MPRV)) | MS_SPIE \
                    | (MS_SIE if ms & MS_SPIE else 0)
                self.mstatus, self.priv = ms, spp
                return self._done(pc, inst, None, 0, self.sepc)
            if inst == INST_WFI and (prv == PRV_M or (prv == PRV_S and not ms & MS_TW)):
                return self._done(pc, inst, None, 0, nxt)
            if (inst >> 25) == 0b0001001 and (inst & 0x7FFF) == 0x73:     # sfence.vma
                if prv == PRV_M or (prv == PRV_S and not ms & MS_TVM):
                    return self._done(pc, inst, None, 0, nxt)
            raise IllegalInstruction(f"SYSTEM 0x{inst:08x} in mode {prv}")
        if f3 == 4:
            raise IllegalInstruction("SYSTEM funct3 100")
        csr = inst >> 20
        op = f3 & 3
        src = rs1 if f3 & 4 else self.rd_reg(rs1)
        writes = op == 0b01 or rs1 != 0
        if not self._csr_ok(csr, writes):
            raise IllegalInstruction(f"CSR 0x{csr:03x} in mode {prv}")
        old = u64(self._csr_read(csr))
        no_count = self._csr_write(csr, op, src, old) if writes else False
        return self._done(pc, inst, rd, old, nxt, no_count=no_count)

    def _amo(self, pc: int, inst: int) -> dict:
        f3, f5 = (inst >> 12) & 7, inst >> 27
        rd, rs1, rs2 = (inst >> 7) & 0x1F, (inst >> 15) & 0x1F, (inst >> 20) & 0x1F
        if f3 not in (2, 3) or f5 not in (0x02, 0x03, 0x01, 0x00, 0x04, 0x0C, 0x08, 0x10, 0x14,
                                          0x18, 0x1C) or (f5 == 0x02 and rs2 != 0):
            raise IllegalInstruction(f"AMO 0x{inst:08x}")
        size = 4 if f3 == 2 else 8
        bits = 8 * size
        va = self.rd_reg(rs1)
        nxt = u64(pc + self.ilen)
        if f5 == 0x02:                                            # LR
            if va & (size - 1):
                raise Misaligned(EXC_LOAD_MISALIGNED, va)
            pa = self._phys(va, LOAD)
            val = sext(self.mem.load(pa, size), bits)
            self.resv = pa
            return self._done(pc, inst, rd, val, nxt)
        if va & (size - 1):
            raise Misaligned(EXC_STORE_MISALIGNED, va)
        if f5 == 0x03:                                            # SC
            pa = self.translate(va, STORE)
            ok = self.resv == pa
            self.resv = None
            if not ok:
                return self._done(pc, inst, rd, 1, nxt)
            if self.bus_error(pa):
                raise Trap(EXC_STORE_ACCESS, va)
            data = self.rd_reg(rs2) & ((1 << bits) - 1)
            self.mem.store(pa, size, data)
            rec = self._done(pc, inst, rd, 0, nxt, mem_write=(pa, size, data))
            self._tohost(pa, data, rec)
            return rec
        pa = self._phys(va, STORE)
        a = sext(self.mem.load(pa, size), bits)
        b = sext(self.rd_reg(rs2), bits)
        sa, sb = (a ^ (1 << 63)) - (1 << 63), (b ^ (1 << 63)) - (1 << 63)
        res = {0x01: b, 0x00: a + b, 0x04: a ^ b, 0x0C: a & b, 0x08: a | b,
               0x10: a if sa < sb else b, 0x14: a if sa > sb else b,
               0x18: a if a < b else b, 0x1C: a if a > b else b}[f5]
        data = res & ((1 << bits) - 1)
        self.mem.store(pa, size, data)
        rec = self._done(pc, inst, rd, a, nxt, mem_write=(pa, size, data))
        self._tohost(pa, data, rec)
        return rec

    def _tohost(self, pa: int, data: int, rec: dict) -> None:
        if pa == self.tohost_addr:
            self.halted = True
            self.halt_code = (data == 1, data >> 1)
            rec["halted"] = True
