"""Which cores the verification suites run on, and how to build and run them.

Every core here has the docs/M1-INTERFACE-v1.md ports, so the same cocotb tests,
ISS co-sim and conformance suites apply to all of them (ADR 0006). Adding a core
to CORES runs every suite on it.
"""
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RTL_DIR = ROOT / "rtl" / "core"
FILELIST = RTL_DIR / "files.f"

# Each configuration is a name -> (HDL toplevel, parameters). The in-order reference
# core, the M4 out-of-order core (ADR 0006), the same core two-wide (ADR 0007), and
# two-wide with branch prediction and speculation (ADR 0008), and that plus the
# load/store queue with store-to-load forwarding (ADR 0009), and that plus a
# pipelined Xmlacc unit (ADR 0010), and that with block-RAM-style memory (ADR 0012)
# and a second Xmlacc unit on issue port 1 (ADR 0013): the board configuration.
CORE_CONFIGS = {
    "vortex_core": ("vortex_core", {}),
    "vortex_ooo_core": ("vortex_ooo_core", {}),
    "vortex_ooo_core_w2": ("vortex_ooo_core", {"WIDTH": 2}),
    "vortex_ooo_core_spec": ("vortex_ooo_core", {"WIDTH": 2, "SPEC_BRANCHES": 1}),
    "vortex_ooo_core_lsq": ("vortex_ooo_core", {"WIDTH": 2, "SPEC_BRANCHES": 1, "LSQ": 1}),
    "vortex_ooo_core_xm": ("vortex_ooo_core", {"WIDTH": 2, "SPEC_BRANCHES": 1, "LSQ": 1,
                                               "XM_LATENCY": 3}),
    "vortex_ooo_core_xm2": ("vortex_ooo_core", {"WIDTH": 2, "SPEC_BRANCHES": 1, "LSQ": 1,
                                                "XM_PORTS": 2}),
    "vortex_ooo_core_sync": ("vortex_ooo_core", {"WIDTH": 2, "SPEC_BRANCHES": 1, "LSQ": 1,
                                                 "XM_LATENCY": 3, "SYNC_MEM": 1, "XM_PORTS": 2}),
}
CORES = tuple(CORE_CONFIGS)

# The OS-capable in-order hart (ADR 0018): vortex_core with PRIV=1 (M/S/U, Sv39, A, C and
# the M2 memory contract). Kept out of CORE_CONFIGS: the M-mode suites that iterate it
# assume the M1 architecture (no C: 2-byte jump targets trap there). The suites that
# apply to it name it explicitly; build_and_test accepts names from either table.
PRIV_CONFIGS = {
    "vortex_core_priv": ("vortex_core", {"PRIV": 1}),
    "vortex_core_priv_tlb1": ("vortex_core", {"PRIV": 1, "ITLB_ENTRIES": 1,
                                              "DTLB_ENTRIES": 1}),
    # RV64GC: the same hart with F and D (ADR 0019). The chip's hart 0.
    "vortex_core_gc": ("vortex_core", {"PRIV": 1, "FPU": 1}),
}
PRIV_CORES = tuple(PRIV_CONFIGS)
FPU_CORES = tuple(n for n, (_, p) in PRIV_CONFIGS.items() if p.get("FPU"))
ALL_CONFIGS = {**CORE_CONFIGS, **PRIV_CONFIGS}


def rtl_sources():
    """RTL sources from rtl/core/files.f, the list lint also uses."""
    return [str(ROOT / line.strip()) for line in FILELIST.read_text().splitlines()
            if line.strip() and not line.strip().startswith("//")]


def build_and_test(config, test_module, test_dir, extra_pythonpath=(), env=None):
    """Build core configuration `config` (a CORE_CONFIGS name) under the cocotb runner
    and run the cocotb tests in `test_module` on it.

    Raises (via the runner) if any cocotb test fails, which fails the calling pytest.
    """
    try:
        from cocotb_tools.runner import get_runner
    except ImportError:  # older cocotb
        from cocotb.runner import get_runner

    toplevel, parameters = ALL_CONFIGS[config]
    test_dir = Path(test_dir)
    build_dir = test_dir / "sim_build" / config
    paths = [str(test_dir), str(Path(__file__).parent), *map(str, extra_pythonpath)]
    os.environ["PYTHONPATH"] = os.pathsep.join(paths + [os.environ.get("PYTHONPATH", "")])
    for k, v in (env or {}).items():
        os.environ[k] = v
    # The harness serves memory with one cycle of read latency for SYNC_MEM cores.
    os.environ["VORTEX_SYNC_MEM"] = str(parameters.get("SYNC_MEM", 0))
    # The co-sim uses the privileged ISS (model/iss/priv.py) for PRIV=1 builds.
    os.environ["VORTEX_PRIV"] = str(parameters.get("PRIV", 0))
    os.environ["VORTEX_FPU"] = str(parameters.get("FPU", 0))

    runner = get_runner(os.getenv("SIM", "icarus"))
    runner.build(sources=rtl_sources(), hdl_toplevel=toplevel, build_dir=str(build_dir),
                 parameters=parameters, always=True, timescale=("1ns", "1ps"))
    runner.test(hdl_toplevel=toplevel, test_module=test_module, test_dir=str(test_dir),
                build_dir=str(build_dir), timescale=("1ns", "1ps"))
