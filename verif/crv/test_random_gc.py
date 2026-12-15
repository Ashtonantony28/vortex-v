"""Constrained-random co-simulation of the RV64GC hart (PRIV=1 FPU=1, ADR 0018, 0019).

Random programs from verif/crv/rvgen_gc.py (M/S/U segments under Sv39, compressed and
32-bit instructions mixed, A, F and D with every rounding mode, FP decoder fuzz, page
faults, timer interrupts) run on vortex_core PRIV=1 FPU=1 in lockstep with the golden
ISS: every retire is compared (pc, x or f write-back, fflags), and at the end the data
region and both sets of page tables (the hardware A/D updates). Half of the seeds run
with random stall bursts, which also checks the M2 hold contract on every stall.

Run (from the repo root):  python3 -m pytest verif/crv/test_random_gc.py -q
More seeds:  VORTEX_GC_SEEDS=0-199 python3 -m pytest verif/crv/test_random_gc.py -q
"""
import os
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
CORE_DIR = ROOT / "verif" / "core"
for _p in (str(HERE), str(CORE_DIR), str(ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rvgen_gc as g  # noqa: E402
from cores import FPU_CORES, build_and_test  # noqa: E402
from rvgen import parse_seeds  # noqa: E402

DEFAULT_SEEDS = "0-15"
ISS_SEEDS = range(40)
N_ITEMS = 220
MAX_ISS_STEPS = 60_000
MAX_RTL_CYCLES = 120_000
MEM_CHECKS = [(g.DATA_PA, g.DATA_BYTES), (g.PT_BASE, 6 * 4096)]


def _require_toolchain():
    if not g.have_toolchain():
        if os.environ.get("CI"):
            pytest.fail("riscv64-unknown-elf-gcc missing")
        pytest.skip("riscv64-unknown-elf-gcc missing")


def test_generator_is_deterministic():
    assert g.RandomGcProgram(7).source() == g.RandomGcProgram(7).source()
    assert g.RandomGcProgram(7).source() != g.RandomGcProgram(8).source()
    assert g.RandomGcProgram(7).data() == g.RandomGcProgram(7).data()


def test_programs_pass_on_iss_and_cover_the_isa():
    """Every program ends with PASS on the ISS alone; across the seeds every mode runs,
    interrupts and exceptions are taken, FP flags are raised and f registers written."""
    _require_toolchain()
    import issplat
    irqs = excs = 0
    modes, flags = set(), 0
    for seed in ISS_SEEDS:
        prog = g.RandomGcProgram(seed, n_items=N_ITEMS)
        hart = issplat.make_hart(words=prog.build(), data=prog.data(), fpu=True,
                                 mem_size=g.MEM_BYTES)
        steps = 0
        while not hart.halted and steps < MAX_ISS_STEPS:      # issplat.run_iss, sampling modes
            r = issplat.run_iss(hart, 1)
            steps += 1
            modes.add(hart.priv)
        assert hart.halted, f"seed {seed}: no tohost store in {MAX_ISS_STEPS} steps (pc={hart.pc:#x})"
        assert hart.halt_code == (True, 0), f"seed {seed}: halt_code={hart.halt_code}"
        irqs += hart.mem.load(g.SAVE + 16, 8)
        excs += hart.mem.load(g.SAVE + 24, 8)
        flags |= hart.fcsr & 0x1F
    assert modes == {0, 1, 3}, f"privilege modes seen: {modes}"
    assert excs > len(ISS_SEEDS) and flags == 0x1F, (irqs, excs, flags)


try:
    import cocotb
except ImportError:  # pragma: no cover
    cocotb = None

if cocotb is not None:
    @cocotb.test()
    async def random_gc_cosim(dut):
        """Every seed in VORTEX_GC_SEEDS; odd seeds with stall injection."""
        from harness import cosim_lockstep
        seeds = parse_seeds(os.environ.get("VORTEX_GC_SEEDS", DEFAULT_SEEDS))
        total = irqs = stalls = 0
        for seed in seeds:
            prog = g.RandomGcProgram(seed, n_items=N_ITEMS)
            stall = (seed, 0.05 + 0.1 * (seed % 4), 1 + seed % 6) if seed % 2 else None
            retires, state, iss = await cosim_lockstep(
                dut, f"gc-seed{seed}", prog.build(), data=prog.data(),
                max_cycles=MAX_RTL_CYCLES, mem_check=MEM_CHECKS, stall=stall,
                iss_mem_size=g.MEM_BYTES)
            count = iss.mem.load(g.SAVE + 16, 8)
            assert count == len(state["irqs"]), \
                f"seed{seed}: handler counted {count} interrupts, RTL took {len(state['irqs'])}"
            total += len(retires)
            irqs += count
            stalls += state["stall_cycles"]
        dut._log.info("RV64GC random co-sim: %d seeds, %d retires matched the ISS (x and f "
                      "write-backs, fflags), data region and page tables matched; %d timer "
                      "interrupts, %d stall cycles", len(seeds), total, irqs, stalls)
        assert irqs > 0


@pytest.mark.parametrize("toplevel", FPU_CORES)
def test_random_gc_cosim(toplevel):
    _require_toolchain()
    build_and_test(toplevel, "test_random_gc", HERE, extra_pythonpath=[CORE_DIR, ROOT],
                   env={"VORTEX_GC_SEEDS": os.environ.get("VORTEX_GC_SEEDS", DEFAULT_SEEDS)})
