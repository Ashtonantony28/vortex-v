"""Build and memory-map helpers for the PRIV=1 directed tests (ADR 0018).

* `build(src)`: assemble one verif/priv/tests/*.S with riscv64-unknown-elf-gcc
  (rv64imac: the assembler emits compressed forms wherever it can, so every test
  also exercises C) into a flat image at RESET_PC, returned as 32-bit words.
* `PageTables`: an Sv39 page-table builder that returns `(addr, nbytes, value)`
  tuples, the `data=` format of harness.run_program / cosim_lockstep, so a test's
  tables are seeded into both the RTL memory and the ISS memory.
* `standard_map()`: the map every directed test shares (sec. "Memory map" below);
  its addresses reach the assembly as -D defines, so they are written once, here.

Memory map (physical):
  0x8000_0000  image (code, tohost at 0x8000_1000, data)
  0x8010_0000  root table, 0x8010_1000 level-1 table, 0x8010_2000 level-0 table
  0x8020_0000  16 test pages (PG_PA + i * 4 KiB)
  0x8040_0000  a 2 MiB megapage
  0x6000_0000  the harness bus-error region (access faults)

Virtual map (Sv39, in S/U mode):
  0x8000_0000 + 1 GiB   identity gigapage, S (RWX AD): code, tohost, page tables
  0x0000_0000 + 1 GiB   alias of PA 0x8000_0000, U (RWX AD): user code runs here
  0x4000_0000 + i*4K    test page i -> PG_PA + i*4K with PAGE_FLAGS[i]
  0x4020_0000 + 2 MiB   megapage -> MEGA_PA (RW AD)
  0x4040_0000           misaligned megapage (page fault)
  0x4060_0000           level-1 pointer into the bus-error region (walk access fault)
  0xC000_0000           invalid gigapage (page fault)
  0x1_0000_0000         non-leaf root entry with A set (page fault)
"""
import os
import shutil
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
ENV = HERE / "include"
TESTS = HERE / "tests"
BUILD = HERE / "build"
GCC = "riscv64-unknown-elf-gcc"
OBJCOPY = "riscv64-unknown-elf-objcopy"
RESET_PC = 0x8000_0000

V, R, W, X, U, G, A, D = (1 << i for i in range(8))

PT_ROOT = 0x8010_0000
PT_L1 = 0x8010_1000
PT_L0 = 0x8010_2000
PG_PA = 0x8020_0000
MEGA_PA = 0x8040_0000
BUSERR_PA = 0x6000_0000
VA_PG = 0x4000_0000
VA_MEGA = 0x4020_0000
VA_MEGA_BAD = 0x4040_0000
VA_PT_BUSERR = 0x4060_0000
VA_GIGA_BAD = 0xC000_0000
VA_NONLEAF_A = 0x1_0000_0000
U_ALIAS_OFF = 0x8000_0000          # user VA = PA - U_ALIAS_OFF
SATP_SV39 = (8 << 60) | (PT_ROOT >> 12)

# Flags of the 16 test pages (VA_PG + i * 4 KiB). Page i maps PG_PA + i * 4 KiB
# except page 12, which maps the bus-error region.
PAGE_FLAGS = [
    V | R | W,                     # 0  S RW, A = D = 0: hardware sets them
    V | R | A,                     # 1  S read-only
    V | R | W | U | A | D,         # 2  U RW
    V | X | A,                     # 3  S execute-only (MXR)
    0,                             # 4  invalid
    V | W | A | D,                 # 5  W without R: reserved
    V | R | W | X | U | A | D,     # 6  U RWX
    V | R | W | A,                 # 7  S RW, A = 1, D = 0
    V | R | W | A | D | (1 << 54), # 8  reserved PTE bit set
    V | R | U | A,                 # 9  U read-only
    V | R | W | A | D,             # 10 S RW
    V | R | W | X | A | D,         # 11 S RWX
    V | R | W | A | D,             # 12 S RW -> bus-error region (access fault)
    V | R | W | X | A | D,         # 13 S RWX (page-straddling fetch, first page)
    V | R | W | X | A | D,         # 14 S RWX (second page; straddle from 14 into 15 faults)
    0,                             # 15 invalid
]
N_PAGES = len(PAGE_FLAGS)


def pte(pa, flags):
    return ((pa >> 12) << 10) | flags


class PageTables:
    """Collects Sv39 PTE writes as (addr, 8, pte) data tuples."""

    def __init__(self):
        self.entries = {}

    def set(self, table_pa, index, value):
        assert table_pa % 4096 == 0 and 0 <= index < 512
        self.entries[table_pa + 8 * index] = value
        return self

    def leaf(self, table_pa, index, pa, flags):
        return self.set(table_pa, index, pte(pa, flags | V))

    def pointer(self, table_pa, index, next_pa, flags=0):
        return self.set(table_pa, index, pte(next_pa, V | flags))

    def data(self):
        return [(a, 8, v) for a, v in sorted(self.entries.items())]


def standard_map():
    """The shared directed-test page tables (module docstring)."""
    pt = PageTables()
    pt.leaf(PT_ROOT, 2, 0x8000_0000, R | W | X | A | D | G)          # identity, S
    pt.leaf(PT_ROOT, 0, 0x8000_0000, R | W | X | U | A | D)          # user alias
    pt.pointer(PT_ROOT, 1, PT_L1)                                    # VA 0x4000_0000
    pt.set(PT_ROOT, 3, 0)                                            # invalid gigapage
    pt.pointer(PT_ROOT, 4, PT_L1, A)                                 # non-leaf with A
    pt.pointer(PT_L1, 0, PT_L0)
    pt.leaf(PT_L1, 1, MEGA_PA, R | W | A | D)                        # 2 MiB megapage
    pt.leaf(PT_L1, 2, MEGA_PA + 0x1000, R | W | A | D)               # misaligned megapage
    pt.pointer(PT_L1, 3, BUSERR_PA)                                  # table in bus-error region
    for i, f in enumerate(PAGE_FLAGS):
        pa = BUSERR_PA if i == 12 else PG_PA + 4096 * i
        pt.set(PT_L0, i, pte(pa, f) if f else 0)
    return pt.data()


DEFINES = {
    "PT_ROOT": PT_ROOT, "PT_L1": PT_L1, "PT_L0": PT_L0, "PG_PA": PG_PA, "MEGA_PA": MEGA_PA,
    "BUSERR_PA": BUSERR_PA, "VA_PG": VA_PG, "VA_MEGA": VA_MEGA, "VA_MEGA_BAD": VA_MEGA_BAD,
    "VA_PT_BUSERR": VA_PT_BUSERR, "VA_GIGA_BAD": VA_GIGA_BAD, "VA_NONLEAF_A": VA_NONLEAF_A,
    "U_ALIAS_OFF": U_ALIAS_OFF, "SATP_SV39": SATP_SV39,
}


def have_toolchain():
    return all(shutil.which(t) for t in (GCC, OBJCOPY))


def build(src, extra_defines=None):
    """Assemble `src` (a .S path) to an image at RESET_PC; returns a list of words."""
    src = Path(src)
    BUILD.mkdir(exist_ok=True)
    elf = BUILD / f"{src.stem}.elf"
    binf = BUILD / f"{src.stem}.bin"
    defs = {**DEFINES, **(extra_defines or {})}
    cmd = [GCC, "-march=rv64imafdc_zicsr_zifencei", "-mabi=lp64", "-static", "-mcmodel=medany", "-mno-relax",
           "-nostdlib", "-nostartfiles", "-Wl,--no-warn-rwx-segments", f"-I{ENV}",
           f"-T{ENV / 'link.ld'}", *[f"-D{k}={v:#x}" for k, v in defs.items()],
           str(src), "-o", str(elf)]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(f"assembling {src.name} failed:\n{r.stderr}")
    subprocess.run([OBJCOPY, "-O", "binary", str(elf), str(binf)], check=True,
                   capture_output=True, text=True)
    data = binf.read_bytes()
    data += b"\0" * (-len(data) % 4)
    return [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]


def sources():
    return sorted(TESTS.glob("*.S"))


def env_flag(name, default=""):
    return os.environ.get(name, default)
