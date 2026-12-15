"""riscv-tests on the PRIV=1 hart, with the upstream environments (ADR 0018, 0019).

Where test_conformance.py runs rv64ui/rv64um in a CSR-free environment on the M-mode
cores, this file runs the upstream suites with the upstream `env/p` (physical, the
reset code sets up mtvec, delegation and FS, then drops to the mode the test asks
for) and `env/v` (the test runs in U mode under an Sv39 kernel that demand-pages it
and handles its traps), both vendored in third_party/riscv-tests/env:

    rv64ui rv64um rv64ua rv64uc rv64uf rv64ud   -p and -v
    rv64si rv64mi                               -p

Each image runs on the golden ISS alone (model/iss/priv.py with fpu=True) and on the
RTL (vortex_core PRIV=1 FPU=1) in lockstep co-sim with the ISS, so a riscv-tests
pass is a pass of both, and any divergence between them is reported at the first
differing retire. The tests are self-checking and independent of our ISS.

Tests that cannot pass are in EXCLUDED with the reason; test_inventory_is_complete
fails if an upstream test is neither run nor excluded.

Run (from the repo root):  python3 -m pytest verif/conformance/test_conformance_priv.py -q
"""
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

try:
    import cocotb
except ImportError:  # pragma: no cover
    cocotb = None

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
CORE_DIR = ROOT / "verif" / "core"
RT = ROOT / "third_party" / "riscv-tests"
ISA = RT / "isa"
ENV = RT / "env"
SHIM = HERE / "rvtest_env_v"          # libc header shims for env/v (the CI toolchain has no libc)
BUILD_DIR = HERE / "build_priv"
GCC = "riscv64-unknown-elf-gcc"
OBJCOPY = "riscv64-unknown-elf-objcopy"
NM = "riscv64-unknown-elf-nm"

for _p in (str(CORE_DIR), str(ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

U_SUITES = ("rv64ui", "rv64um", "rv64ua", "rv64uc", "rv64uf", "rv64ud")
P_SUITES = U_SUITES + ("rv64si", "rv64mi")
V_SUITES = U_SUITES
CONFIG = "vortex_core_gc"            # PRIV=1 FPU=1 (verif/core/cores.py)

# name -> reason. Revisit each when its prerequisite lands.
EXCLUDED = {
    "rv64mi-p-pmpaddr": "no PMP: pmpcfg/pmpaddr read zero and ignore writes (ADR 0018)",
    "rv64ui-p-ma_data": "expects misaligned loads/stores to work in hardware; the hart "
                        "traps them (causes 4/6, ADR 0016) for M-mode firmware to emulate",
    "rv64ui-v-ma_data": "as rv64ui-p-ma_data",
}

MAX_ISS_STEPS = 400_000
MAX_RTL_CYCLES = 400_000
V_MEM_BYTES = 1 << 22                # env/v keeps its page tables and frames after the image


def _all():
    out = {}
    for suite in P_SUITES:
        for f in sorted((ISA / suite).glob("*.S")):
            out[f"{suite}-p-{f.stem}"] = (f, "p")
    for suite in V_SUITES:
        for f in sorted((ISA / suite).glob("*.S")):
            out[f"{suite}-v-{f.stem}"] = (f, "v")
    return out


ALL = _all()
RUN_NAMES = sorted(n for n in ALL if n not in EXCLUDED)


def _require_toolchain():
    missing = [t for t in (GCC, OBJCOPY) if shutil.which(t) is None]
    if missing:
        msg = f"missing {missing}; run scripts/setup-toolchain.sh"
        if os.environ.get("CI"):
            pytest.fail(msg)
        pytest.skip(msg)


def build(name):
    """Compile one test like upstream isa/Makefile does; returns the flat image path."""
    src, env = ALL[name]
    BUILD_DIR.mkdir(exist_ok=True)
    elf, binf = BUILD_DIR / f"{name}.elf", BUILD_DIR / f"{name}.bin"
    cmd = [GCC, "-march=rv64g", "-mabi=lp64", "-static", "-mcmodel=medany",
           "-fvisibility=hidden", "-nostdlib", "-nostartfiles", "-Wl,--no-warn-rwx-segments",
           f"-I{ENV / env}", f"-I{ENV}", f"-I{ISA / 'macros' / 'scalar'}",
           f"-T{ENV / env / 'link.ld'}"]
    if env == "v":
        # as upstream: the kernel (entry.S, vm.c, string.c) is linked with the test
        cmd += ["-DENTROPY=0x1234567", "-std=gnu99", "-O2", "-ffreestanding", "-fno-builtin",
                "-w", f"-isystem{SHIM}",
                str(ENV / "v" / "entry.S"), str(ENV / "v" / "vm.c"), str(ENV / "v" / "string.c")]
    r = subprocess.run(cmd + [str(src), "-o", str(elf)], capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(f"building {name} failed:\n{r.stderr[-2000:]}")
    subprocess.run([OBJCOPY, "-O", "binary", str(elf), str(binf)], check=True,
                   capture_output=True, text=True)
    return binf


def tohost_addr(name):
    """Where the image's tohost is: after .text.init, which is larger than 4 KiB in a
    few tests, so not always the core's TOHOST_ADDR."""
    out = subprocess.run([NM, str(BUILD_DIR / f"{name}.elf")], check=True,
                         capture_output=True, text=True).stdout
    for line in out.splitlines():
        parts = line.split()
        if parts[-1] == "tohost":
            return int(parts[0], 16)
    raise RuntimeError(f"{name}: no tohost symbol")


@pytest.fixture(scope="session")
def built():
    _require_toolchain()
    return {n: build(n) for n in RUN_NAMES}


def test_inventory_is_complete():
    stale = set(EXCLUDED) - set(ALL)
    assert not stale, f"EXCLUDED names that no longer exist upstream: {stale}"
    assert len(RUN_NAMES) + len(EXCLUDED) == len(ALL)
    assert len(ALL) >= 244, f"expected the full -p and -v sets, got {len(ALL)}"


def words_of(binf):
    data = binf.read_bytes()
    data += b"\0" * (-len(data) % 4)
    return [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]


@pytest.mark.parametrize("name", RUN_NAMES)
def test_iss(built, name):
    import issplat
    hart = issplat.make_hart(image=built[name].read_bytes(), fpu=True, mem_size=V_MEM_BYTES,
                             tohost_addr=tohost_addr(name))
    r = issplat.run_iss(hart, MAX_ISS_STEPS)
    assert r["halted"], f"{name}: no tohost store in {MAX_ISS_STEPS} steps (pc={r['pc']:#x})"
    assert r["halt_code"] == (True, 0), f"{name}: failed test case {r['halt_code'][1]}"


if cocotb is not None:
    @cocotb.test()
    async def conformance_priv_rtl(dut):
        """Every image in VORTEX_CONF_TESTS on the RTL, in lockstep with the ISS."""
        from harness import cosim_lockstep
        names = os.environ["VORTEX_CONF_TESTS"].split(",")
        stall = (7, 0.2, 3) if os.environ.get("VORTEX_CONF_STALL") == "1" else None
        failures = []
        for name in names:
            try:
                retires, state, _ = await cosim_lockstep(
                    dut, name, words_of(BUILD_DIR / f"{name}.bin"), max_cycles=MAX_RTL_CYCLES,
                    stall=stall, iss_mem_size=V_MEM_BYTES, tohost_addr=tohost_addr(name))
                dut._log.info("PASS %s (%d retires, %d cycles)", name, len(retires),
                              state["cycles"])
            except AssertionError as e:
                failures.append(f"{name}: {e}")
        dut._log.info("riscv-tests on %s: %d/%d pass", CONFIG, len(names) - len(failures),
                      len(names))
        assert not failures, "RTL riscv-tests failures:\n  " + "\n  ".join(failures)


def _run_rtl(built, names, stall=False):
    from cores import build_and_test
    build_and_test(CONFIG, "test_conformance_priv", HERE, extra_pythonpath=[CORE_DIR, ROOT],
                   env={"VORTEX_CONF_TESTS": ",".join(names),
                        "VORTEX_CONF_STALL": "1" if stall else "0"})


@pytest.mark.parametrize("env", ("p", "v"))
def test_rtl(built, env):
    """All -p (or -v) images on the RV64GC hart, co-simulated."""
    _run_rtl(built, [n for n in RUN_NAMES if ALL[n][1] == env])


def test_rtl_stalled(built):
    """A cross-section again with random stall bursts (the M2 contract under real code)."""
    pick = [n for n in RUN_NAMES if n.split("-")[2] in
            ("lrsc", "rvc", "fdiv", "fmadd", "dirty", "illegal", "ma_fetch", "csr", "scall")]
    _run_rtl(built, pick, stall=True)
