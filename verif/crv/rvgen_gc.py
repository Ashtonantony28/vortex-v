"""Seeded constrained-random RV64GC programs for the PRIV=1 FPU=1 hart (ADR 0018, 0019).

rvgen.py builds RV64IM + Xmlacc programs word by word for the M-mode cores. This
generator emits GNU assembly instead and lets the assembler compress it (rv64gc), so
2- and 4-byte instructions mix freely and 4-byte ones land on pc[1] = 1. A program is
a chain of segments, each run in M, S or U mode:

- S and U segments run under Sv39 (one root table each): an identity gigapage for the
  image, and the data region again through 4 KiB pages (random A/D, some read-only,
  some invalid) and through a 2 MiB megapage, so the TLBs, the walker and the A/D
  updates see random traffic. M segments use the physical data region.
- Items: integer ALU / M ops, loads and stores, LR/SC and AMOs, every F/D operation
  with random static or dynamic rounding, FP loads/stores, fcsr/frm writes (frm 5-7
  makes dynamic ops illegal), FS switched off and on, bounded loops and forward
  branches, raw OP-FP/FMADD words with random function fields (decoder fuzz against
  model/fpu_model.decode_fp), misaligned accesses, ecall/ebreak.
- One M-mode handler: it counts and re-arms the timer interrupt, and skips any
  instruction that raises an exception (by its length), so page faults, illegal
  instructions and misaligned accesses are ordinary events. `ecall` ends a segment:
  the handler returns in M mode.

Registers: x1..x27 are random (x8..x15 preferred, which the compressed forms need);
x9 and sp hold data-region bases, x28 is scratch, x29 a loop counter, x30 unused,
x31 swaps with mscratch in the handler. The same seed always gives the same program.
"""
import random
import shutil
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
BUILD = HERE / "build_gc"
LINK_LD = ROOT / "verif" / "priv" / "include" / "link.ld"
GCC = "riscv64-unknown-elf-gcc"
OBJCOPY = "riscv64-unknown-elf-objcopy"

RESET_PC, TOHOST, MTIMECMP = 0x8000_0000, 0x8000_1000, 0x8000_1008
SAVE = 0x8000_1040                 # handler save area: x5, x6, interrupt count, exception count
DATA_PA, N_PAGES = 0x8020_0000, 16
DATA_BYTES = N_PAGES * 4096
PT_BASE = 0x8010_0000              # root, L1, L0 for S; then the same three for U
VA_WIN, VA_MEGA = 0x4000_0000, 0x4020_0000
MEM_BYTES = 1 << 22                # ISS memory: image, tables, data
V, R, W, X, U, G, A, D = (1 << i for i in range(8))
IRQ_GAP = 150

POOL = [r for r in range(1, 28) if r not in (2, 9)]
CREGS = [8, 10, 11, 12, 13, 14, 15]
RMS = ["", "", "", ", rne", ", rtz", ", rdn", ", rup", ", rmm"]

ALU_RR = ["add", "sub", "sll", "slt", "sltu", "xor", "srl", "sra", "or", "and", "addw", "subw",
          "sllw", "srlw", "sraw", "mul", "mulh", "mulhsu", "mulhu", "mulw"]
DIVS = ["div", "divu", "rem", "remu", "divw", "divuw", "remw", "remuw"]
ALU_RI = ["addi", "slti", "sltiu", "xori", "ori", "andi", "addiw"]
LOADS = {"lb": 1, "lh": 2, "lw": 4, "ld": 8, "lbu": 1, "lhu": 2, "lwu": 4}
STORES = {"sb": 1, "sh": 2, "sw": 4, "sd": 8}
AMOS = ["amoswap", "amoadd", "amoxor", "amoand", "amoor", "amomin", "amomax", "amominu",
        "amomaxu"]
FP3 = ["fadd", "fsub", "fmul", "fmin", "fmax", "fsgnj", "fsgnjn", "fsgnjx"]
FP_ROUNDS = {"fadd", "fsub", "fmul", "fdiv"}
FMA = ["fmadd", "fmsub", "fnmsub", "fnmadd"]
FP_OPCODES = [0x53, 0x53, 0x53, 0x43, 0x47, 0x4B, 0x4F]

FP_SPECIAL_D = [0, 1 << 63, 0x7FF0 << 48, 0xFFF0 << 48, 0x7FF8 << 48, (0x7FF0 << 48) | 1,
                1, (1 << 52) - 1, 1 << 52, 0x7FEF_FFFF_FFFF_FFFF, 0x3FF0 << 48, 0xBFF0 << 48,
                0x3FE0 << 48, 0x4000 << 48, 0x4340 << 48, 0x41DF_FFFF_FFC0_0000, 0xC1E0 << 48,
                0x43E0 << 48, 0x3CA0 << 48, 0x3FF0_0000_0000_0001]
FP_SPECIAL_S = [0, 1 << 31, 0x7F80_0000, 0xFF80_0000, 0x7FC0_0000, 0x7F80_0001, 1, 0x007F_FFFF,
                0x0080_0000, 0x7F7F_FFFF, 0x3F80_0000, 0xBF80_0000, 0x3F00_0000, 0x4F00_0000,
                0xCF00_0000, 0x5F00_0000, 0x3380_0000, 0x3F80_0001]
INT_SPECIAL = [0, 1, -1, 2, 0x7FFF_FFFF, 0x8000_0000, 0xFFFF_FFFF, 1 << 63, (1 << 63) - 1,
               0x1_0000_0000, -0x8000_0000, 0x5555_5555_5555_5555, 1 << 53, (1 << 24) + 1]


def have_toolchain():
    return all(shutil.which(t) for t in (GCC, OBJCOPY))


class RandomGcProgram:
    """One random program: `.source()` is the assembly, `.data()` the page tables and
    initial data as (addr, nbytes, value) tuples for the harness and the ISS."""

    def __init__(self, seed, n_items=220, irq=True):
        self.rng = random.Random(0x6C00 + seed)
        self.seed, self.n_items, self.irq = seed, n_items, irq
        self.lines, self.label_n = [], 0
        self.mode = "M"
        self.page_flags = self._page_flags()

    # -- helpers ---------------------------------------------------------------
    def e(self, s):
        self.lines.append("  " + s)

    def label(self):
        self.label_n += 1
        return f".L{self.label_n}"

    def x(self):
        return self.rng.choice(CREGS) if self.rng.random() < 0.45 else self.rng.choice(POOL)

    def xs(self):
        return 0 if self.rng.random() < 0.05 else self.x()

    def f(self):
        return self.rng.randrange(8, 16) if self.rng.random() < 0.4 else self.rng.randrange(32)

    def rm(self):
        return self.rng.choice(RMS)

    def _page_flags(self):
        """Leaf flags (without U) of the 16 window pages: page 0 is always plain RW."""
        rng, out = self.rng, [V | R | W | A | D]
        for _ in range(1, N_PAGES):
            p = rng.random()
            if p < 0.10:
                out.append(0)                                   # invalid: page faults
            elif p < 0.22:
                out.append(V | R | (A if rng.random() < 0.5 else 0))   # read-only
            else:
                out.append(V | R | W | rng.choice([0, A, A | D, A | D]))
        return out

    def data(self):
        rng, out = self.rng.__class__(0xDA7A + self.seed), []
        for i in range(0, DATA_BYTES, 8):
            v = rng.getrandbits(64) if rng.random() < 0.7 else rng.choice(INT_SPECIAL) & (2**64 - 1)
            out.append((DATA_PA + i, 8, v))
        for m, u in ((0, 0), (1, U)):                           # S tables, then U tables
            root, l1, l0 = (PT_BASE + (3 * m + k) * 4096 for k in range(3))
            out.append((root + 8 * 2, 8, ((RESET_PC >> 12) << 10) | V | R | W | X | A | D | u))
            out.append((root + 8 * 1, 8, ((l1 >> 12) << 10) | V))
            out.append((l1 + 8 * 0, 8, ((l0 >> 12) << 10) | V))
            out.append((l1 + 8 * 1, 8, ((DATA_PA >> 12) << 10) | V | R | W | A | D | u))
            for i, fl in enumerate(self.page_flags):
                out.append((l0 + 8 * i, 8, (((DATA_PA + 4096 * i) >> 12) << 10) | fl | u
                            if fl else 0))
        return out

    # -- memory operands ---------------------------------------------------------
    def addr(self, size, fault_ok=True):
        """Emit address setup if needed; returns an `off(base)` operand."""
        rng = self.rng
        mis = 1 if (fault_ok and size > 1 and rng.random() < 0.03) else 0
        if rng.random() < 0.5:                                  # page 0, compressible forms
            base = rng.choice(["x9", "sp"])
            lim = 248 if rng.random() < 0.6 else 2040
            return f"{rng.randrange(0, lim // size) * size + mis}({base})"
        page = rng.randrange(N_PAGES)
        off = rng.randrange(0, 4096 // size) * size
        self.e(f"li x28, {page * 4096 + (off & ~0x7FF)}")
        self.e("add x28, x28, x9")
        return f"{(off & 0x7FF) + mis}(x28)"

    def addr_reg(self, size):
        """An aligned (rarely misaligned) data address in x28, for LR/SC/AMO."""
        rng = self.rng
        off = rng.randrange(N_PAGES) * 4096 + rng.randrange(0, 4096 // size) * size
        if rng.random() < 0.03:
            off += 1
        self.e(f"li x28, {off}")
        self.e("add x28, x28, x9")

    # -- items -------------------------------------------------------------------
    def item_int(self):
        rng = self.rng
        k = rng.random()
        if k < 0.35:
            self.e(f"{rng.choice(ALU_RR)} x{self.xs()}, x{self.x()}, x{self.x()}")
        elif k < 0.42:
            self.e(f"{rng.choice(DIVS)} x{self.xs()}, x{self.x()}, x{self.x()}")
        elif k < 0.62:
            self.e(f"{rng.choice(ALU_RI)} x{self.xs()}, x{self.x()}, {rng.randrange(-2048, 2048)}")
        elif k < 0.72:
            op = rng.choice(["slli", "srli", "srai", "slliw", "srliw", "sraiw"])
            self.e(f"{op} x{self.xs()}, x{self.x()}, {rng.randrange(32 if op[-1] == 'w' else 64)}")
        elif k < 0.80:
            self.e(f"li x{self.x()}, {rng.choice(INT_SPECIAL) if rng.random() < 0.5 else rng.getrandbits(64) - (1 << 63)}")
        elif k < 0.88:
            r = self.x()
            self.e(f"{rng.choice(['c.mv', 'c.add'])} x{r}, x{self.x()}")
        elif k < 0.94:
            r = rng.choice(CREGS)
            self.e(f"{rng.choice(['c.sub', 'c.xor', 'c.or', 'c.and', 'c.subw', 'c.addw'])} "
                   f"x{r}, x{rng.choice(CREGS)}")
        else:
            self.e(f"auipc x{self.x()}, {rng.randrange(1 << 20)}")

    def item_mem(self):
        rng = self.rng
        if rng.random() < 0.5:
            op = rng.choice(list(LOADS))
            a = self.addr(LOADS[op])
            self.e(f"{op} x{self.xs()}, {a}")
        else:
            op = rng.choice(list(STORES))
            a = self.addr(STORES[op])
            self.e(f"{op} x{self.x()}, {a}")

    def item_atomic(self):
        rng = self.rng
        w = rng.choice(["w", "d"])
        size = 4 if w == "w" else 8
        self.addr_reg(size)
        k = rng.random()
        if k < 0.45:
            self.e(f"{rng.choice(AMOS)}.{w} x{self.xs()}, x{self.x()}, (x28)")
        elif k < 0.85:
            self.e(f"lr.{w} x{self.x()}, (x28)")
            for _ in range(rng.randrange(3)):
                self.item_int()
            if rng.random() < 0.2:
                self.e("addi x28, x28, 8")                      # SC to another address fails
            self.e(f"sc.{rng.choice([w, w, 'w', 'd'])} x{self.x()}, x{self.x()}, (x28)")
        else:
            self.e(f"sc.{w} x{self.x()}, x{self.x()}, (x28)")   # no reservation

    def item_fp(self):
        rng = self.rng
        t = rng.choice(["s", "d"])
        k = rng.random()
        if k < 0.30:
            op = rng.choice(FP3)
            self.e(f"{op}.{t} f{self.f()}, f{self.f()}, f{self.f()}{self.rm() if op in FP_ROUNDS else ''}")
        elif k < 0.36:
            self.e(f"fdiv.{t} f{self.f()}, f{self.f()}, f{self.f()}{self.rm()}")
        elif k < 0.40:
            self.e(f"fsqrt.{t} f{self.f()}, f{self.f()}{self.rm()}")
        elif k < 0.52:
            self.e(f"{rng.choice(FMA)}.{t} f{self.f()}, f{self.f()}, f{self.f()}, f{self.f()}{self.rm()}")
        elif k < 0.60:
            self.e(f"{rng.choice(['feq', 'flt', 'fle'])}.{t} x{self.xs()}, f{self.f()}, f{self.f()}")
        elif k < 0.64:
            self.e(f"fclass.{t} x{self.xs()}, f{self.f()}")
        elif k < 0.74:
            self.e(f"fcvt.{rng.choice(['w', 'wu', 'l', 'lu'])}.{t} x{self.xs()}, f{self.f()}{self.rm()}")
        elif k < 0.82:
            src = rng.choice(['w', 'wu', 'l', 'lu'])
            exact = t == "d" and src in ("w", "wu")             # exact: gas takes no rm
            self.e(f"fcvt.{t}.{src} f{self.f()}, x{self.x()}{'' if exact else self.rm()}")
        elif k < 0.87:
            self.e(f"fcvt.s.d f{self.f()}, f{self.f()}{self.rm()}" if t == "s"
                   else f"fcvt.d.s f{self.f()}, f{self.f()}")  # widening is exact
        elif k < 0.91:
            self.e(f"fmv.x.{'w' if t == 's' else 'd'} x{self.xs()}, f{self.f()}")
        elif k < 0.95:
            self.e(f"fmv.{'w' if t == 's' else 'd'}.x f{self.f()}, x{self.x()}")
        else:                                                   # decoder fuzz: no memory forms
            w = (rng.getrandbits(32) & ~0xFFF) | (rng.choice(POOL) << 7) | rng.choice(FP_OPCODES)
            if rng.random() < 0.5:
                w &= ~(0x3 << 26) | (rng.getrandbits(1) << 25)  # mostly the S and D formats
                w &= 0xF9FF_FFFF | (rng.getrandbits(1) << 25)
            self.e(f".4byte {w:#010x}")

    def item_fpmem(self):
        rng = self.rng
        size = rng.choice([4, 8])
        op = ("fl" if rng.random() < 0.5 else "fs") + ("w" if size == 4 else "d")
        a = self.addr(size)
        self.e(f"{op} f{self.f()}, {a}")

    def item_csr(self):
        rng = self.rng
        k = rng.random()
        if k < 0.35:
            self.e(f"csrwi frm, {rng.choice([0, 0, 1, 2, 3, 4, 4, 5, 7])}")
        elif k < 0.50:
            self.e(f"csrrw x{self.xs()}, fflags, x{self.x()}")
        elif k < 0.65:
            self.e(f"csrr x{self.x()}, fcsr")
        elif k < 0.75:
            self.e(f"csrrs x{self.xs()}, fcsr, x{self.x()}")
        elif k < 0.85 and self.mode != "U":                     # FPU off for a while, then on
            st = "mstatus" if self.mode == "M" else "sstatus"
            self.e("li x28, 0x6000")
            self.e(f"csrc {st}, x28")
            for _ in range(rng.randrange(1, 4)):
                rng.choice([self.item_fp, self.item_fpmem, self.item_int])()
            self.e(f"li x28, {rng.choice([0x2000, 0x4000, 0x6000])}")
            self.e(f"csrs {st}, x28")
        elif k < 0.92:
            st = "mstatus" if self.mode == "M" else "sstatus"
            self.e(f"csrr x{self.x()}, {st}" if self.mode != "U" else f"csrr x{self.x()}, fcsr")
        else:
            self.e(rng.choice(["c.ebreak", "ebreak", ".2byte 0x0000", "c.nop", "fence.i",
                               "sfence.vma" if self.mode != "U" else "c.nop"]))

    def item_simple(self):
        k = self.rng.random()
        if k < 0.34:
            self.item_int()
        elif k < 0.50:
            self.item_mem()
        elif k < 0.58:
            self.item_atomic()
        elif k < 0.84:
            self.item_fp()
        elif k < 0.93:
            self.item_fpmem()
        else:
            self.item_csr()

    def item(self):
        rng = self.rng
        k = rng.random()
        if k < 0.08:                                            # forward branch over a few items
            lab = self.label()
            op = rng.choice(["beq", "bne", "blt", "bge", "bltu", "bgeu"])
            if rng.random() < 0.4:
                self.e(f"{rng.choice(['c.beqz', 'c.bnez'])} x{rng.choice(CREGS)}, {lab}")
            else:
                self.e(f"{op} x{self.x()}, x{self.x()}, {lab}")
            for _ in range(rng.randrange(1, 5)):
                self.item_simple()
            self.lines.append(f"{lab}:")
        elif k < 0.12:                                          # bounded loop
            lab = self.label()
            self.e(f"li x29, {rng.randrange(2, 5)}")
            self.lines.append(f"{lab}:")
            for _ in range(rng.randrange(2, 6)):
                self.item_simple()
            self.e("addi x29, x29, -1")
            self.e(f"bnez x29, {lab}")
        elif k < 0.15:                                          # jal / jalr forward
            lab = self.label()
            if rng.random() < 0.5:
                self.e(f"jal x{rng.choice([0, 1, self.x()])}, {lab}")
            else:
                self.e(f"la x28, {lab}")
                self.e(f"jalr x{rng.choice([0, 1, self.x()])}, x28")
            self.item_simple()
            self.lines.append(f"{lab}:")
        else:
            self.item_simple()

    # -- program -----------------------------------------------------------------
    def enter(self, mode):
        """From M: start a segment in `mode` (ends with leave())."""
        self.mode = mode
        lab = self.label()
        self.e("csrci mstatus, 8")                              # no interrupt between here and mret
        if mode == "M":
            self.e(f"li x9, {DATA_PA}")
            self.e(f"li sp, {DATA_PA + self.rng.randrange(4) * 2048}")
            self.e("csrsi mstatus, 8")
            return
        root = PT_BASE + (0 if mode == "S" else 3 * 4096)
        self.e(f"li x28, {(8 << 60) | (root >> 12)}")
        self.e("csrw satp, x28")
        self.e("sfence.vma")
        self.e("li x28, 0x1800")
        self.e("csrc mstatus, x28")
        self.e(f"li x28, {0x80 | (0x800 if mode == 'S' else 0) | (0x40000 if self.rng.random() < 0.5 else 0)}")
        self.e("csrs mstatus, x28")                             # MPIE, MPP, sometimes SUM
        self.e(f"la x28, {lab}")
        self.e("csrw mepc, x28")
        self.e(f"li x9, {VA_WIN}")
        self.e(f"li sp, {self.rng.choice([VA_WIN, VA_MEGA, VA_MEGA + 4096, DATA_PA])}")
        self.e("mret")
        self.lines.append(f"{lab}:")

    def leave(self):
        if self.mode != "M":
            self.e("ecall")                                     # the handler returns in M mode
        self.mode = "M"

    def source(self):
        rng = self.rng
        L = self.lines
        L += ["  .section .text.init", "  .globl _start", "_start:"]
        self.e("la x28, mtrap")
        self.e("csrw mtvec, x28")
        self.e(f"li x28, {SAVE}")
        self.e("csrw mscratch, x28")
        self.e("li x28, 0x2000")
        self.e("csrs mstatus, x28")                             # FS = Initial
        self.e("la x28, fpinit")
        for i in range(32):
            self.e(f"fld f{i}, {8 * i}(x28)")
        for r in range(1, 28):
            self.e(f"li x{r}, {rng.choice(INT_SPECIAL) if rng.random() < 0.4 else rng.getrandbits(64) - (1 << 63)}")
        self.e(f"csrwi frm, {rng.randrange(5)}")
        if self.irq:
            self.e("li x28, 0x80")
            self.e("csrw mie, x28")
            self.e("csrr x28, mcycle")
            self.e(f"addi x28, x28, {IRQ_GAP}")
            self.e(f"li x29, {MTIMECMP}")
            self.e("sd x28, 0(x29)")
        self.e("j main")
        L += ["  .align 2", "mtrap:"]
        for s in ["csrrw x31, mscratch, x31", "sd x5, 0(x31)", "sd x6, 8(x31)", "csrr x5, mcause",
                  "bgez x5, 2f",
                  "ld x5, 16(x31)", "addi x5, x5, 1", "sd x5, 16(x31)",     # timer: count, re-arm
                  "csrr x5, mcycle", "andi x6, x5, 63", "add x5, x5, x6",
                  f"addi x5, x5, {IRQ_GAP}", f"li x6, {MTIMECMP}", "sd x5, 0(x6)", "j 9f"]:
            self.e(s)
        L.append("2:")
        for s in ["ld x6, 24(x31)", "addi x6, x6, 1", "sd x6, 24(x31)",
                  "addi x5, x5, -8", "sltiu x5, x5, 4", "beqz x5, 3f",       # ecall: back to M
                  "li x6, 0x1800", "csrs mstatus, x6"]:
            self.e(s)
        L.append("3:")
        for s in ["csrr x5, mepc", "lhu x6, 0(x5)", "andi x6, x6, 3", "addi x6, x6, -3",
                  "seqz x6, x6", "slli x6, x6, 1", "addi x6, x6, 2", "add x5, x5, x6",
                  "csrw mepc, x5"]:                                           # skip the instruction
            self.e(s)
        L.append("9:")
        for s in ["ld x5, 0(x31)", "ld x6, 8(x31)", "csrrw x31, mscratch, x31", "mret"]:
            self.e(s)
        L += ["  .text", "main:"]
        modes = ["M"] + [rng.choice(["M", "S", "S", "U", "U"]) for _ in range(rng.randrange(2, 5))]
        per = max(1, self.n_items // len(modes))
        for m in modes:
            self.enter(m)
            for _ in range(per):
                self.item()
            self.leave()
        self.e("csrci mstatus, 8")
        self.e("csrw mie, zero")
        self.e(f"li x28, {TOHOST}")
        self.e("li x29, 1")
        self.e("sd x29, 0(x28)")
        L.append("1:")
        self.e("j 1b")
        L += ["  .section .tohost, \"aw\", @progbits", "  .align 3", "tohost: .dword 0, 0, 0, 0",
              "  .dword 0, 0, 0, 0, 0, 0, 0, 0", "  .data", "  .align 3", "fpinit:"]
        for _ in range(32):
            p = rng.random()
            if p < 0.3:
                v = rng.choice(FP_SPECIAL_D)
            elif p < 0.6:
                v = 0xFFFF_FFFF_0000_0000 | rng.choice(FP_SPECIAL_S)
            elif p < 0.8:
                v = rng.getrandbits(64)
            else:
                v = 0xFFFF_FFFF_0000_0000 | rng.getrandbits(32)
            L.append(f"  .dword {v:#018x}")
        return "\n".join(L) + "\n"

    def build(self):
        """Assemble; returns the image as 32-bit words."""
        BUILD.mkdir(exist_ok=True)
        src, elf, binf = (BUILD / f"seed{self.seed}.{e}" for e in ("S", "elf", "bin"))
        src.write_text(self.source())
        r = subprocess.run([GCC, "-march=rv64gc", "-mabi=lp64d", "-static", "-mcmodel=medany",
                            "-mno-relax", "-nostdlib", "-nostartfiles",
                            "-Wl,--no-warn-rwx-segments", f"-T{LINK_LD}", str(src), "-o",
                            str(elf)], capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError(f"seed {self.seed}: assembly failed:\n{r.stderr[-3000:]}")
        subprocess.run([OBJCOPY, "-O", "binary", str(elf), str(binf)], check=True,
                       capture_output=True, text=True)
        b = binf.read_bytes()
        b += b"\0" * (-len(b) % 4)
        return [int.from_bytes(b[i:i + 4], "little") for i in range(0, len(b), 4)]
