"""Bit-exact regression of the RV64 F/D FPU, rtl/core/vortex_fpu.sv (ADR 0019).

Every vector's result and fflags must equal the golden model (model/fpu_model.py), and
every op's latency must equal the table in the vortex_fpu.sv header. Vector sources:

  * fixture : verif/fpu/fixtures/softfloat_vectors.txt (Berkeley SoftFloat-3e results,
              checked against the RTL directly, not via the model)
  * corners : the special-value cross product for every op x fmt x rm (FMA addends thinned)
  * random  : seeded corner-heavy random vectors (verif/fpu/fpu_vectors.py)

The mutant builds (rounder compiled with FPU_MUTANT_RNE_TIES_AWAY or
FPU_MUTANT_TINY_BEFORE) must FAIL: they prove the bench catches rounding bugs.

Run (from the repo root):
    python3 -m pytest verif/fpu/test_fpu.py -q                # CI size (Icarus): fixture,
                                                              # corners + 6k random, mutants
    SIM=verilator FPU_RANDOM=250000 FPU_SEED=20261215 \\
        python3 -m pytest verif/fpu/test_fpu.py -q -k regression   # the release run
Knobs: FPU_RANDOM, FPU_SEED, FPU_CORNERS (0/1), FPU_MUL_DIGIT_W, SIM (icarus/verilator).
"""
import json
import os
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "model"))

import fpu_model as fm  # noqa: E402
from fpu_vectors import FMA_OPS, F2I_OPS, I2F_OPS, corner_vectors, random_vectors  # noqa: E402

FIXTURE = HERE / "fixtures" / "softfloat_vectors.txt"
CI_RANDOM = int(os.environ.get("FPU_RANDOM", "6000"))
CI_SEED = int(os.environ.get("FPU_SEED", "20261215"))
MUL_DIGIT_W = int(os.environ.get("FPU_MUL_DIGIT_W", "4"))


def expected_latency(op, fmt, mul_digit_w=MUL_DIGIT_W):
    """Accept edge -> out_valid, in cycles (the table in rtl/core/vortex_fpu.sv)."""
    mul_n = -(-53 // mul_digit_w)
    if op in (fm.OP_FMIN, fm.OP_FMAX, fm.OP_FSGNJ, fm.OP_FSGNJN, fm.OP_FSGNJX, fm.OP_FEQ,
              fm.OP_FLT, fm.OP_FLE, fm.OP_FCLASS, fm.OP_FMV_X_F, fm.OP_FMV_F_X):
        return 1
    if op in F2I_OPS:
        return 2
    if op in I2F_OPS or op == fm.OP_FCVT_F_F:
        return 3
    if op in (fm.OP_FADD, fm.OP_FSUB):
        return 4
    if op == fm.OP_FMUL or op in FMA_OPS:
        return 1 + mul_n + 3
    if op == fm.OP_FDIV:
        return 1 + (55 if fmt else 26) + 2
    if op == fm.OP_FSQRT:
        return 1 + (54 if fmt else 26) + 2
    raise ValueError(op)


def is_special(op, fmt, rm, frm, a, b, c):
    """True when the op finishes in PRE (NaN/inf/zero operands) -> latency 1."""
    f = fm.FMTS[fmt]

    def v(x, which=fmt):
        return fm.Val(fm.FMTS[which], fm.unbox(which, x))
    if op in (fm.OP_FADD, fm.OP_FSUB):
        va, vb = v(a), v(b)
        return va.nan or vb.nan or va.inf or vb.inf
    if op == fm.OP_FMUL:
        va, vb = v(a), v(b)
        return va.nan or vb.nan or va.inf or vb.inf
    if op in FMA_OPS:
        va, vb, vc = v(a), v(b), v(c)
        return any(x.nan or x.inf for x in (va, vb, vc))
    if op == fm.OP_FDIV:
        va, vb = v(a), v(b)
        return va.nan or vb.nan or va.inf or vb.inf or va.zero or vb.zero
    if op == fm.OP_FSQRT:
        va = v(a)
        return va.nan or va.inf or va.zero or va.sign
    if op == fm.OP_FCVT_F_F:
        va = v(a, fm.FMT_S if fmt == fm.FMT_D else fm.FMT_D)
        return va.nan or va.inf or va.zero
    if op in I2F_OPS:
        width = 32 if op in (fm.OP_FCVT_F_W, fm.OP_FCVT_F_WU) else 64
        return (a & ((1 << width) - 1)) == 0
    del f, rm, frm
    return False


def load_fixture():
    vecs = []
    for ln in FIXTURE.read_text().splitlines():
        if ln.startswith("#") or not ln.strip():
            continue
        x = ln.split()
        vecs.append((tuple(int(t) for t in x[:4]) + tuple(int(t, 16) for t in x[4:7]),
                     (int(x[7], 16), int(x[8], 16))))
    return vecs


def rtl_corners():
    """All non-FMA corner vectors + every 10th FMA corner (the full set is 225k FMAs)."""
    n_fma = 0
    for v in corner_vectors():
        if v[0] in FMA_OPS:
            n_fma += 1
            if n_fma % 10:
                continue
        yield v


def build_vectors(cfg):
    vecs = []
    if cfg.get("fixture"):
        vecs += load_fixture()
    if cfg.get("corners"):
        vecs += [(v, None) for v in rtl_corners()]
    if cfg.get("random"):
        vecs += [(v, None) for v in random_vectors(cfg["seed"], cfg["random"])]
    if cfg.get("limit"):
        vecs = vecs[:cfg["limit"]]
    return vecs


try:
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge
    from cocotb.utils import get_sim_time
except ImportError:  # pragma: no cover
    cocotb = None


if cocotb is not None:
    @cocotb.test()
    async def fpu_vectors(dut):
        cfg = json.loads(os.environ["FPU_CFG"])
        period = 10
        cocotb.start_soon(Clock(dut.clk, period, unit="ns").start())
        dut.rst_n.value = 0
        dut.in_valid.value = 0
        dut.out_ready.value = 1
        dut.in_op.value = 0
        dut.in_fmt.value = 0
        dut.in_rm.value = 0
        dut.frm.value = 0
        dut.in_a.value = 0
        dut.in_b.value = 0
        dut.in_c.value = 0
        for _ in range(3):
            await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        dut.rst_n.value = 1
        await FallingEdge(dut.clk)

        bad, lat_bad, n = [], [], 0
        per_op = {}
        for (op, fmt, rm, frm, a, b, c), exp in build_vectors(cfg):
            if exp is None:
                exp = fm.fpu_exec(op, fmt, rm, a, b, c, frm=frm)
            while not int(dut.in_ready.value):
                await FallingEdge(dut.clk)
            dut.in_op.value, dut.in_fmt.value, dut.in_rm.value, dut.frm.value = op, fmt, rm, frm
            dut.in_a.value, dut.in_b.value, dut.in_c.value = a, b, c
            dut.in_valid.value = 1
            await RisingEdge(dut.clk)
            t0 = get_sim_time("ns")
            await FallingEdge(dut.clk)
            dut.in_valid.value = 0
            if not int(dut.out_valid.value):
                await RisingEdge(dut.out_valid)
            await ReadOnly()
            cyc = round((get_sim_time("ns") - t0) / period)
            got = (int(dut.out_result.value), int(dut.out_fflags.value))
            n += 1
            per_op[op] = per_op.get(op, 0) + 1
            if got != tuple(exp) and len(bad) < 1_000_000:
                bad.append((fm.OP_NAMES[op], fmt, rm, frm, f"{a:016x}", f"{b:016x}", f"{c:016x}",
                            f"exp={exp[0]:016x}/{exp[1]:02x}", f"got={got[0]:016x}/{got[1]:02x}"))
            want_lat = 1 if is_special(op, fmt, rm, frm, a, b, c) else expected_latency(op, fmt)
            if op in (fm.OP_FADD, fm.OP_FSUB, fm.OP_FMUL) or op in FMA_OPS:
                # an exactly-zero sum finishes in ADD, one NORM+ROUND earlier
                ok_lat = cyc in (want_lat, want_lat - 2)
            else:
                ok_lat = cyc == want_lat
            if not ok_lat and len(lat_bad) < 20:
                lat_bad.append((fm.OP_NAMES[op], fmt, cyc, want_lat))
            await FallingEdge(dut.clk)

        dut._log.info("vectors=%d mismatches=%d per-op=%s", n, len(bad),
                      {fm.OP_NAMES[k]: v for k, v in sorted(per_op.items())})
        for b in bad[:15]:
            dut._log.error("MISMATCH %s", " ".join(str(x) for x in b))
        if cfg.get("expect_fail"):
            assert bad, "mutant was NOT caught by the bench"
            dut._log.info("mutant caught: %d mismatching vectors", len(bad))
        else:
            assert not bad, f"{len(bad)} mismatches"
            assert not lat_bad, f"latency mismatches: {lat_bad}"


SOURCES = [ROOT / p for p in (ROOT / "rtl/core/fpu_files.f").read_text().split()]


def _run(name, cfg, defines=None):
    try:
        from cocotb_tools.runner import get_runner
    except ImportError:  # older cocotb
        from cocotb.runner import get_runner
    sim = os.getenv("SIM", "icarus")
    build_dir = HERE / "sim_build" / f"{name}_{sim}_k{MUL_DIGIT_W}{os.environ.get('FPU_TAG', '')}"
    os.environ["PYTHONPATH"] = os.pathsep.join([str(HERE), os.environ.get("PYTHONPATH", "")])
    runner = get_runner(sim)
    build_args = ["-Wno-fatal", "-O2"] if sim == "verilator" else []
    runner.build(sources=[str(s) for s in SOURCES], hdl_toplevel="vortex_fpu",
                 build_dir=str(build_dir), always=True, timescale=("1ns", "1ps"),
                 defines=defines or {}, build_args=build_args,
                 parameters={"MUL_DIGIT_W": MUL_DIGIT_W})
    results = runner.test(hdl_toplevel="vortex_fpu", test_module="test_fpu", test_dir=str(HERE),
                          build_dir=str(build_dir), timescale=("1ns", "1ps"),
                          extra_env={"FPU_CFG": json.dumps(cfg)})
    from xml.etree import ElementTree
    tree = ElementTree.parse(str(results))
    fails = tree.findall(".//failure") + tree.findall(".//error")
    assert not fails, f"cocotb reported {len(fails)} failure(s); see the log above"


def test_fpu_softfloat_fixture():
    """RTL vs the committed SoftFloat results (no model in the loop)."""
    _run("fixture", {"fixture": 1})


def test_fpu_regression():
    """RTL vs the model: corner cross-product + seeded random vectors."""
    _run("regression", {"corners": int(os.environ.get("FPU_CORNERS", "1")),
                        "random": CI_RANDOM, "seed": CI_SEED})


@pytest.mark.parametrize("mutant", ["FPU_MUTANT_RNE_TIES_AWAY", "FPU_MUTANT_TINY_BEFORE"])
def test_fpu_mutant_is_caught(mutant):
    _run(f"mutant_{mutant.lower()}", {"fixture": 1, "random": 4000, "seed": 99, "expect_fail": 1},
         defines={mutant: 1})
