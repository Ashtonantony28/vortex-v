"""Tests for the FPU golden model, model/fpu_model.py (ADR 0018).

1. Replays the committed Berkeley SoftFloat-3e fixture (RISCV specialization) bit-exact.
2. Hand-derived cases for RMM (SoftFloat is the only machine reference for it) and for
   tininess-after-rounding, NaN boxing and the RISC-V conversion saturation rules.
3. The op codes match rtl/core/vortex_fpu_pkg.sv.
4. With SOFTFLOAT_SRC=<berkeley-softfloat-3 checkout> set, a fresh seeded random
   cross-check against SoftFloat (skipped otherwise; CI replays the fixture only).

Run: python3 -m pytest model/test_fpu_model.py -q
"""
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

import fpu_model as fm  # noqa: E402
from fpu_model import (FLAG_DZ, FLAG_NV, FLAG_NX, FLAG_OF, FLAG_UF, FMT_D, FMT_S,  # noqa: E402
                       RM_DYN, RM_RDN, RM_RMM, RM_RNE, RM_RTZ, RM_RUP, fpu_exec)

FIXTURE = ROOT / "verif" / "fpu" / "fixtures" / "softfloat_vectors.txt"
B = 0xFFFF_FFFF_0000_0000


def load_fixture():
    out = []
    for ln in FIXTURE.read_text().splitlines():
        if ln.startswith("#") or not ln.strip():
            continue
        f = ln.split()
        out.append(tuple(int(x) for x in f[:4]) + tuple(int(x, 16) for x in f[4:]))
    return out


def test_fixture_replays_bit_exact():
    vecs = load_fixture()
    assert len(vecs) > 10_000
    bad = []
    for op, fmt, rm, frm, a, b, c, res, fl in vecs:
        got = fpu_exec(op, fmt, rm, a, b, c, frm=frm)
        if got != (res, fl):
            bad.append((fm.OP_NAMES[op], fmt, rm, frm, hex(a), hex(b), hex(c), hex(res), fl,
                        hex(got[0]), got[1]))
    assert not bad, f"{len(bad)} mismatches, first: {bad[:5]}"


def test_fixture_covers_every_op_fmt_rm():
    seen = {(v[0], v[1], v[2] if v[2] != RM_DYN else v[3]) for v in load_fixture()}
    for op in fm.ALL_OPS:
        for fmt in (FMT_S, FMT_D):
            rms = (0, 1, 2, 3, 4) if fm.uses_rm(op) else (0,)
            for rm in rms:
                assert (op, fmt, rm) in seen, (fm.OP_NAMES[op], fmt, rm)


# ---------------------------------------------------------------- hand-derived
ONE_S, ONE_D = 0x3F80_0000, 0x3FF0_0000_0000_0000


@pytest.mark.parametrize("rm,exp_s,exp_d", [
    # 1 + 2^-(p) is exactly halfway between 1 and 1 + ulp
    (RM_RNE, ONE_S, ONE_D), (RM_RMM, ONE_S + 1, ONE_D + 1), (RM_RTZ, ONE_S, ONE_D),
    (RM_RDN, ONE_S, ONE_D), (RM_RUP, ONE_S + 1, ONE_D + 1)])
def test_ties(rm, exp_s, exp_d):
    half_ulp_s = 0x3380_0000            # 2^-24
    half_ulp_d = 0x3CA0_0000_0000_0000  # 2^-53
    assert fpu_exec(fm.OP_FADD, FMT_S, rm, B | ONE_S, B | half_ulp_s) == (B | exp_s, FLAG_NX)
    assert fpu_exec(fm.OP_FADD, FMT_D, rm, ONE_D, half_ulp_d) == (exp_d, FLAG_NX)
    # and the negative mirror: RDN/RUP swap
    neg = {RM_RDN: RM_RUP, RM_RUP: RM_RDN}.get(rm, rm)
    assert fpu_exec(fm.OP_FADD, FMT_D, neg, ONE_D | 1 << 63, half_ulp_d | 1 << 63) == \
        (exp_d | 1 << 63, FLAG_NX)


def test_rmm_ties_away_on_odd_and_even():
    # 1 + 3*2^-53: halfway between 1+ulp (odd) and 1+2ulp (even)
    a = 0x3FF0_0000_0000_0001
    h = 0x3CA0_0000_0000_0000
    assert fpu_exec(fm.OP_FADD, FMT_D, RM_RNE, a, h) == (a + 1, FLAG_NX)
    assert fpu_exec(fm.OP_FADD, FMT_D, RM_RMM, a, h) == (a + 1, FLAG_NX)
    assert fpu_exec(fm.OP_FADD, FMT_D, RM_RMM, ONE_D, h) == (ONE_D + 1, FLAG_NX)


@pytest.mark.parametrize("val,rm,res,fl", [
    (0x4020_0000, RM_RNE, 2, FLAG_NX), (0x4020_0000, RM_RMM, 3, FLAG_NX),     # 2.5
    (0xC020_0000, RM_RMM, (-3) & ((1 << 64) - 1), FLAG_NX),                  # -2.5
    (0xC020_0000, RM_RDN, (-3) & ((1 << 64) - 1), FLAG_NX),
    (0xC020_0000, RM_RUP, (-2) & ((1 << 64) - 1), FLAG_NX),
    (0x3FC0_0000, RM_RMM, 2, FLAG_NX), (0x3FC0_0000, RM_RTZ, 1, FLAG_NX)])   # 1.5
def test_fcvt_w_rounding(val, rm, res, fl):
    assert fpu_exec(fm.OP_FCVT_W_F, FMT_S, rm, B | val) == (res, fl)


def test_fcvt_saturation_and_nv():
    nan = B | 0x7FC0_0000
    assert fpu_exec(fm.OP_FCVT_W_F, FMT_S, RM_RNE, nan) == (0x7FFF_FFFF, FLAG_NV)
    assert fpu_exec(fm.OP_FCVT_WU_F, FMT_S, RM_RNE, nan) == ((1 << 64) - 1, FLAG_NV)
    # -1.0 -> unsigned: invalid, 0; -0.4 -> unsigned rounds to 0: inexact only
    assert fpu_exec(fm.OP_FCVT_WU_F, FMT_S, RM_RNE, B | 0xBF80_0000) == (0, FLAG_NV)
    assert fpu_exec(fm.OP_FCVT_LU_F, FMT_S, RM_RNE, B | 0xBECC_CCCD) == (0, FLAG_NX)
    # 2^31 does not fit W: saturate high; -2^31 fits exactly
    assert fpu_exec(fm.OP_FCVT_W_F, FMT_S, RM_RNE, B | 0x4F00_0000) == (0x7FFF_FFFF, FLAG_NV)
    assert fpu_exec(fm.OP_FCVT_W_F, FMT_S, RM_RNE, B | 0xCF00_0000) == (B | 0x8000_0000, 0)
    # FCVT.WU result is sign-extended from bit 31 on RV64
    assert fpu_exec(fm.OP_FCVT_WU_F, FMT_S, RM_RNE, B | 0x4F00_0000) == (B | 0x8000_0000, 0)
    # -inf -> L: most negative
    assert fpu_exec(fm.OP_FCVT_L_F, FMT_D, RM_RNE, 0xFFF0_0000_0000_0000) == (1 << 63, FLAG_NV)


def test_tininess_after_rounding():
    # (1 - 2^-24) * 2^-126 lies exactly halfway between the largest subnormal and 2^-126.
    # Unbounded rounding at 24 bits is exact (so the result is tiny), inexact in the
    # subnormal grid -> UF | NX; RNE rounds to the even candidate 2^-126.
    a, b = B | 0x3F7F_FFFF, B | 0x0080_0000
    assert fpu_exec(fm.OP_FMUL, FMT_S, RM_RNE, a, b) == (B | 0x0080_0000, FLAG_UF | FLAG_NX)
    assert fpu_exec(fm.OP_FMUL, FMT_S, RM_RTZ, a, b) == (B | 0x007F_FFFF, FLAG_UF | FLAG_NX)
    # exact subnormal result: no flags at all
    assert fpu_exec(fm.OP_FMADD, FMT_D, RM_RNE, ONE_D, 0x0010_0000_0000_0000,
                    0x8000_0000_0000_0001) == (0x000F_FFFF_FFFF_FFFF, 0)
    # D: (1 - 2^-53) * 2^-1022 is again a tie that is exact at 53 bits -> tiny
    assert fpu_exec(fm.OP_FMUL, FMT_D, RM_RNE, 0x3FEF_FFFF_FFFF_FFFF, 0x0010_0000_0000_0000) == \
        (0x0010_0000_0000_0000, FLAG_UF | FLAG_NX)
    # (1 - 2^-27)(1 + 2^-27) * 2^-1022 = 2^-1022 (1 - 2^-54): RNE at 53 bits with an
    # unbounded exponent rounds up to 2^-1022 -> NOT tiny -> NX only. Under RTZ it
    # truncates below 2^-1022 -> tiny -> UF | NX.
    a, b = 0x3FEF_FFFF_FC00_0000, 0x0010_0000_0200_0000
    assert fpu_exec(fm.OP_FMUL, FMT_D, RM_RNE, a, b) == (0x0010_0000_0000_0000, FLAG_NX)
    assert fpu_exec(fm.OP_FMUL, FMT_D, RM_RTZ, a, b) == (0x000F_FFFF_FFFF_FFFF, FLAG_UF | FLAG_NX)


def test_overflow_by_mode():
    big = 0x7FEF_FFFF_FFFF_FFFF
    for rm, pos, neg in [(RM_RNE, 0x7FF0 << 48, 0xFFF0 << 48),
                         (RM_RTZ, big, big | 1 << 63),
                         (RM_RDN, big, 0xFFF0 << 48),
                         (RM_RUP, 0x7FF0 << 48, big | 1 << 63),
                         (RM_RMM, 0x7FF0 << 48, 0xFFF0 << 48)]:
        assert fpu_exec(fm.OP_FMUL, FMT_D, rm, big, 0x4000_0000_0000_0000) == (pos, FLAG_OF | FLAG_NX)
        assert fpu_exec(fm.OP_FMUL, FMT_D, rm, big | 1 << 63, 0x4000_0000_0000_0000) == \
            (neg, FLAG_OF | FLAG_NX)


def test_nan_boxing_and_specials():
    unboxed_one = 0x0000_0000_3F80_0000
    # an improperly boxed single reads as the canonical NaN
    assert fpu_exec(fm.OP_FADD, FMT_S, RM_RNE, unboxed_one, B | ONE_S) == (B | 0x7FC0_0000, 0)
    assert fpu_exec(fm.OP_FCLASS, FMT_S, RM_RNE, unboxed_one) == (1 << 9, 0)
    assert fpu_exec(fm.OP_FSGNJN, FMT_S, RM_RNE, unboxed_one, B) == (B | 0xFFC0_0000, 0)
    # FMV.X.W ignores boxing and sign-extends; FMV.W.X boxes
    assert fpu_exec(fm.OP_FMV_X_F, FMT_S, RM_RNE, 0x1234_5678_8000_0001) == (B | 0x8000_0001, 0)
    assert fpu_exec(fm.OP_FMV_F_X, FMT_S, RM_RNE, 0x1234_5678_3F80_0000) == (B | ONE_S, 0)
    # min/max: one qNaN -> the other operand; sNaN -> NV; -0 < +0
    qn, sn = B | 0x7FC0_0000, B | 0x7F80_0001
    assert fpu_exec(fm.OP_FMIN, FMT_S, RM_RNE, qn, B | ONE_S) == (B | ONE_S, 0)
    assert fpu_exec(fm.OP_FMAX, FMT_S, RM_RNE, sn, B | ONE_S) == (B | ONE_S, FLAG_NV)
    assert fpu_exec(fm.OP_FMIN, FMT_S, RM_RNE, B, B | 0x8000_0000) == (B | 0x8000_0000, 0)
    assert fpu_exec(fm.OP_FMAX, FMT_S, RM_RNE, B | 0x8000_0000, B) == (B, 0)
    # inf*0 + qNaN raises NV (RISC-V), x/0 raises DZ
    assert fpu_exec(fm.OP_FMADD, FMT_D, RM_RNE, 0x7FF0 << 48, 0, 0x7FF8 << 48) == \
        (0x7FF8 << 48, FLAG_NV)
    assert fpu_exec(fm.OP_FDIV, FMT_D, RM_RNE, ONE_D, 0) == (0x7FF0 << 48, FLAG_DZ)
    # exact cancellation: +0, except -0 under RDN
    assert fpu_exec(fm.OP_FSUB, FMT_D, RM_RNE, ONE_D, ONE_D) == (0, 0)
    assert fpu_exec(fm.OP_FSUB, FMT_D, RM_RDN, ONE_D, ONE_D) == (1 << 63, 0)
    # dynamic rounding mode reads frm
    assert fpu_exec(fm.OP_FADD, FMT_D, RM_DYN, ONE_D, 0x3CA0_0000_0000_0000, frm=RM_RUP) == \
        (ONE_D + 1, FLAG_NX)
    assert FLAG_OF  # (imported for the overflow test above)


def test_op_codes_match_rtl_package():
    pkg = (ROOT / "rtl" / "core" / "vortex_fpu_pkg.sv").read_text()
    found = dict((m.group(1), int(m.group(2)))
                 for m in re.finditer(r"FPU_(\w+)\s*=\s*5'd(\d+)", pkg))
    for code, name in fm.OP_NAMES.items():
        assert found.get(name) == code, name
    assert len(found) == len(fm.OP_NAMES)


@pytest.mark.skipif(not os.environ.get("SOFTFLOAT_SRC"), reason="set SOFTFLOAT_SRC to cross-check")
def test_random_against_softfloat():
    r = subprocess.run([sys.executable, str(ROOT / "scripts" / "fpu_softfloat_fixture.py"),
                        "--softfloat", os.environ["SOFTFLOAT_SRC"], "--check", "--seed", "3",
                        "--count", "200000"], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


# ---------------------------------------------------------------- decode table vs GNU as
ASM_CASES = [
    ("fadd.s f1, f2, f3, rne", fm.OP_FADD, FMT_S, 0), ("fsub.d f1, f2, f3, rtz", fm.OP_FSUB, FMT_D, 1),
    ("fmul.s f4, f5, f6, rdn", fm.OP_FMUL, FMT_S, 2), ("fdiv.d f7, f8, f9, rup", fm.OP_FDIV, FMT_D, 3),
    ("fsqrt.s f1, f2, rmm", fm.OP_FSQRT, FMT_S, 4), ("fsqrt.d f1, f2", fm.OP_FSQRT, FMT_D, 7),
    ("fmadd.s f1, f2, f3, f4", fm.OP_FMADD, FMT_S, 7), ("fmsub.d f1, f2, f3, f4", fm.OP_FMSUB, FMT_D, 7),
    ("fnmsub.s f1, f2, f3, f4", fm.OP_FNMSUB, FMT_S, 7),
    ("fnmadd.d f1, f2, f3, f31, rtz", fm.OP_FNMADD, FMT_D, 1),
    ("fmin.s f1, f2, f3", fm.OP_FMIN, FMT_S, 0), ("fmax.d f1, f2, f3", fm.OP_FMAX, FMT_D, 1),
    ("fsgnj.s f1, f2, f3", fm.OP_FSGNJ, FMT_S, 0), ("fsgnjn.d f1, f2, f3", fm.OP_FSGNJN, FMT_D, 1),
    ("fsgnjx.s f1, f2, f3", fm.OP_FSGNJX, FMT_S, 2),
    ("feq.d a0, f2, f3", fm.OP_FEQ, FMT_D, 2), ("flt.s a0, f2, f3", fm.OP_FLT, FMT_S, 1),
    ("fle.d a0, f2, f3", fm.OP_FLE, FMT_D, 0), ("fclass.s a0, f2", fm.OP_FCLASS, FMT_S, 1),
    ("fcvt.w.s a0, f1, rtz", fm.OP_FCVT_W_F, FMT_S, 1), ("fcvt.wu.d a0, f1", fm.OP_FCVT_WU_F, FMT_D, 7),
    ("fcvt.l.s a0, f1", fm.OP_FCVT_L_F, FMT_S, 7), ("fcvt.lu.d a0, f1, rmm", fm.OP_FCVT_LU_F, FMT_D, 4),
    ("fcvt.s.w f1, a0", fm.OP_FCVT_F_W, FMT_S, 7), ("fcvt.d.wu f1, a0", fm.OP_FCVT_F_WU, FMT_D, 0),
    ("fcvt.s.l f1, a0, rup", fm.OP_FCVT_F_L, FMT_S, 3), ("fcvt.d.lu f1, a0", fm.OP_FCVT_F_LU, FMT_D, 7),
    ("fcvt.s.d f1, f2", fm.OP_FCVT_F_F, FMT_S, 7), ("fcvt.d.s f1, f2", fm.OP_FCVT_F_F, FMT_D, 0),
    ("fmv.x.w a0, f1", fm.OP_FMV_X_F, FMT_S, 0), ("fmv.x.d a0, f1", fm.OP_FMV_X_F, FMT_D, 0),
    ("fmv.w.x f1, a0", fm.OP_FMV_F_X, FMT_S, 0), ("fmv.d.x f1, a0", fm.OP_FMV_F_X, FMT_D, 0),
    ("flw f1, 8(a0)", "FLW", FMT_S, 2), ("fld f1, 8(a0)", "FLD", FMT_D, 3),
    ("fsw f1, 8(a0)", "FSW", FMT_S, 2), ("fsd f1, 8(a0)", "FSD", FMT_D, 3),
]


def _assemble(lines):
    import shutil
    import tempfile
    gas = shutil.which("riscv64-unknown-elf-as")
    objcopy = shutil.which("riscv64-unknown-elf-objcopy")
    if not gas or not objcopy:
        pytest.skip("riscv64-unknown-elf binutils not installed")
    with tempfile.TemporaryDirectory() as td:
        src, obj, binf = Path(td, "t.s"), Path(td, "t.o"), Path(td, "t.bin")
        src.write_text(".option norvc\n" + "\n".join(lines) + "\n")
        subprocess.run([gas, "-march=rv64gc", "-o", str(obj), str(src)], check=True)
        subprocess.run([objcopy, "-O", "binary", "-j", ".text", str(obj), str(binf)], check=True)
        data = binf.read_bytes()
    return [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]


def test_decode_table_matches_gnu_as():
    words = _assemble([c[0] for c in ASM_CASES])
    assert len(words) == len(ASM_CASES)
    for (text, op, fmt, rm), w in zip(ASM_CASES, words):
        d = fm.decode_fp(w)
        assert d is not None, text
        assert (d["op"], d["fmt"], d["rm"]) == (op, fmt, rm), (text, hex(w), d)
    # non-F/D encodings decode to None
    assert fm.decode_fp(0x00000013) is None               # addi x0, x0, 0
    assert fm.decode_fp(0x0601F0D3 | (2 << 25)) is None   # fadd.h-like fmt=10
