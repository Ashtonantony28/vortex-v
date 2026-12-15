"""Directed tests of the PRIV=1 hart (ADR 0018): privilege, delegation, Sv39, A, C,
access faults, the M2 stall contract, and an S-mode boot capstone.

Each verif/priv/tests/*.S is self-checking (tohost 1 = pass, (n << 1) | 1 = check n
failed) and runs three ways:
  * on the golden ISS alone (model/iss/priv.py; fast, no simulator);
  * on the RTL in lockstep co-sim with the ISS (every retire compared, and the
    page-table and test-page memory compared at the end);
  * the same with random stall bursts injected (harness stall=(seed, p, max_len)):
    the harness also checks that the request outputs hold during every stall.
The shared page tables (privenv.standard_map) are seeded into both memories.

Run (from the repo root):  python3 -m pytest verif/priv/ -q
Needs riscv64-unknown-elf-gcc; tests skip without it (and fail under CI).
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

import privenv  # noqa: E402
from cores import FPU_CORES, PRIV_CORES, build_and_test  # noqa: E402

NAMES = [p.stem for p in privenv.sources()]
FP_NAMES = {"fp"}                    # need F/D: run on the FPU=1 configurations only
MAX_ISS_STEPS = 200_000
MAX_RTL_CYCLES = int(os.environ.get("VORTEX_PRIV_MAX_CYCLES", "200000"))
STALL = (2024, 0.25, 4)              # seed, burst probability per cycle, longest burst
# Memory compared RTL vs ISS at the end: the tables (A/D updates) and the test pages.
# Console output (harness CONSOLE_ADDR) a test must print, on the ISS and on the RTL.
CONSOLE_EXPECT = {"boot": b"M\nS\nttt\nhi\nok\n"}
MEM_CHECKS = [(privenv.PT_ROOT, 3 * 4096), (privenv.PG_PA, privenv.N_PAGES * 4096)]


def _require_toolchain():
    if not privenv.have_toolchain():
        if os.environ.get("CI"):
            pytest.fail("riscv64-unknown-elf-gcc missing")
        pytest.skip("riscv64-unknown-elf-gcc missing")


@pytest.fixture(scope="session")
def images():
    _require_toolchain()
    return {n: privenv.build(privenv.TESTS / f"{n}.S") for n in NAMES}


def run_iss(words, max_steps=MAX_ISS_STEPS):
    """On the ISS alone, with the harness devices (verif/core/issplat.py)."""
    import issplat
    hart = issplat.make_hart(words=words, data=privenv.standard_map(), fpu=True)
    return issplat.run_iss(hart, max_steps), hart


@pytest.mark.parametrize("name", NAMES)
def test_iss(images, name):
    r, hart = run_iss(images[name])
    assert r["halted"], f"{name}: no tohost store in {MAX_ISS_STEPS} steps (pc={r['pc']:#x})"
    assert r["halt_code"] == (True, 0), f"{name}: check {r['halt_code'][1]} failed (ISS)"
    if name in CONSOLE_EXPECT:
        assert r["console"] == CONSOLE_EXPECT[name], f"{name}: console {r['console']!r}"


def test_page_table_helper():
    data = dict((a, v) for a, _, v in privenv.standard_map())
    # identity gigapage: PPN of 0x8000_0000, R W X A D G, valid
    assert data[privenv.PT_ROOT + 16] == ((0x8000_0000 >> 12) << 10) | 0xEF
    # page 4 is invalid, page 12 maps the bus-error region
    assert data[privenv.PT_L0 + 8 * 4] == 0
    assert (data[privenv.PT_L0 + 8 * 12] >> 10) << 12 == privenv.BUSERR_PA


# ---------------------------------------------------------------------------
# RTL (cocotb)
# ---------------------------------------------------------------------------
try:
    import cocotb
except ImportError:  # pragma: no cover
    cocotb = None

if cocotb is not None:
    @cocotb.test()
    async def priv_directed(dut):
        """Every image in VORTEX_PRIV_TESTS, co-simulated, with and without stalls."""
        from harness import cosim_lockstep
        names = os.environ["VORTEX_PRIV_TESTS"].split(",")
        stall_modes = os.environ.get("VORTEX_PRIV_STALL", "0,1").split(",")
        data = privenv.standard_map()
        for name in names:
            words = privenv.build(privenv.TESTS / f"{name}.S")
            for mode in stall_modes:
                stall = STALL if mode == "1" else None
                retires, state, iss = await cosim_lockstep(
                    dut, f"{name}{'+stall' if stall else ''}", words, data=data,
                    max_cycles=MAX_RTL_CYCLES, mem_check=MEM_CHECKS, stall=stall)
                if name in CONSOLE_EXPECT:
                    assert bytes(state["console"]) == CONSOLE_EXPECT[name], \
                        f"{name}: RTL console {bytes(state['console'])!r}"
                dut._log.info("%s%s: %d retires matched the ISS, %d interrupts, %d stall "
                              "cycles, %d fence.i pulses", name, " (stalls)" if stall else "",
                              len(retires), len(state["irqs"]), state["stall_cycles"],
                              state["fencei"])


@pytest.mark.parametrize("toplevel", PRIV_CORES)
def test_rtl(images, toplevel):
    names = [n for n in images if toplevel in FPU_CORES or n not in FP_NAMES]
    build_and_test(toplevel, "test_priv", HERE, extra_pythonpath=[CORE_DIR, ROOT],
                   env={"VORTEX_PRIV_TESTS": ",".join(names),
                        "VORTEX_PRIV_STALL": "0" if toplevel.endswith("tlb1") else "0,1"})
