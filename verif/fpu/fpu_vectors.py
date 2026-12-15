"""Seeded operand/vector generators for the Vortex-V FPU (ADR 0018).

Shared by the SoftFloat fixture generator (scripts/fpu_softfloat_fixture.py), the model
cross-check (model/test_fpu_model.py) and the RTL bench (verif/fpu/test_fpu.py), so all
three exercise the same corner-heavy distribution:

* specials: +-0, +-inf, qNaN, sNaN (with payloads), canonical NaN, +-1, +-2
* subnormals (random and min/max), the normal/subnormal boundary, max finite
* exponents near emin/emax, mantissa patterns (all-ones, single bits) that produce ties
* FMA addends chosen to cancel the product, add operands with close exponents
* float->int operands around +-2^31, 2^32, +-2^63, 2^64 and small values with .5 fractions
* integer sources around 0, +-2^k, and the type extremes
* singles that are not NaN-boxed (must read as the canonical NaN)

Every random choice comes from the `random.Random` instance passed in (seeded by the
caller), so a seed fully determines a vector stream.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "model"))

from fpu_model import (ALL_OPS, F32, F64, FMT_D, FMT_S, MASK64, OP_FADD, OP_FCLASS,  # noqa: E402
                       OP_FCVT_F_F, OP_FCVT_F_L, OP_FCVT_F_LU, OP_FCVT_F_W, OP_FCVT_F_WU,
                       OP_FCVT_L_F, OP_FCVT_LU_F, OP_FCVT_W_F, OP_FCVT_WU_F, 
                       OP_FMADD, OP_FMSUB, OP_FMUL, OP_FMV_F_X, OP_FMV_X_F, OP_FNMADD,
                       OP_FNMSUB, OP_FSQRT, OP_FSUB, RM_DYN, box, uses_rm)

FMA_OPS = (OP_FMADD, OP_FMSUB, OP_FNMSUB, OP_FNMADD)
F2I_OPS = (OP_FCVT_W_F, OP_FCVT_WU_F, OP_FCVT_L_F, OP_FCVT_LU_F)
I2F_OPS = (OP_FCVT_F_W, OP_FCVT_F_WU, OP_FCVT_F_L, OP_FCVT_F_LU)


def _fmt(fmt):
    return F64 if fmt == FMT_D else F32


def raw_from(f, sign, bexp, frac):
    return (sign << (f.width - 1)) | (bexp << f.fw) | (frac & f.fmask)


def specials(f):
    s = []
    for sign in (0, 1):
        s += [raw_from(f, sign, 0, 0), raw_from(f, sign, f.emask, 0),
              raw_from(f, sign, 0, 1), raw_from(f, sign, 0, f.fmask),
              raw_from(f, sign, 1, 0), raw_from(f, sign, f.emask - 1, f.fmask),
              raw_from(f, sign, f.bias, 0), raw_from(f, sign, f.bias + 1, 0),
              raw_from(f, sign, f.emask, 1 << (f.fw - 1)),       # qNaN
              raw_from(f, sign, f.emask, 1),                     # sNaN
              raw_from(f, sign, f.emask, (1 << (f.fw - 1)) | 5),  # qNaN payload
              raw_from(f, sign, f.emask, f.fmask >> 1)]          # sNaN payload
    return s


def _frac(rng, f):
    k = rng.random()
    if k < 0.15:
        return f.fmask                                   # all ones
    if k < 0.25:
        return 0
    if k < 0.35:
        return 1 << rng.randrange(f.fw)                  # single bit
    if k < 0.45:
        return f.fmask ^ (1 << rng.randrange(f.fw))      # one zero
    if k < 0.55:                                         # short random tail -> ties
        return rng.getrandbits(rng.randrange(1, 8)) << rng.randrange(f.fw - 8)
    return rng.getrandbits(f.fw)


def fp_raw(rng, f, center=None, spread=None):
    """One raw encoding of format f from the corner-heavy distribution."""
    k = rng.random()
    sign = rng.getrandbits(1)
    if k < 0.08:
        return rng.choice(specials(f))
    if k < 0.20:
        return raw_from(f, sign, 0, rng.getrandbits(rng.randrange(1, f.fw + 1)))
    if k < 0.30:
        return raw_from(f, sign, rng.randrange(1, 4 + f.p // 8), _frac(rng, f))
    if k < 0.38:
        return raw_from(f, sign, rng.randrange(f.emask - 4 - f.p // 8, f.emask), _frac(rng, f))
    if k < 0.45:
        return raw_from(f, sign, rng.randrange(1, f.emask), _frac(rng, f))
    c = f.bias if center is None else center
    sp = (f.p + 4) if spread is None else spread
    e = min(max(c + rng.randrange(-sp, sp + 1), 0), f.emask - 1)
    return raw_from(f, sign, e, _frac(rng, f))


def fp_reg(rng, fmt, **kw):
    """An FP register value: NaN-boxed for singles (and ~2% deliberately not boxed)."""
    f = _fmt(fmt)
    raw = fp_raw(rng, f, **kw)
    if fmt == FMT_S:
        if rng.random() < 0.02:
            return (rng.getrandbits(32) << 32 | raw) & MASK64
        return box(FMT_S, raw)
    return raw


def _bexp(f, raw):
    return (raw >> f.fw) & f.emask


def int_src(rng, width, signed):
    k = rng.random()
    if k < 0.15:
        v = rng.choice([0, 1, 2, 3, (1 << width) - 1, 1 << (width - 1), (1 << (width - 1)) - 1,
                        (1 << (width - 1)) + 1, (1 << width) - 2])
    elif k < 0.40:
        b = rng.randrange(width)
        v = (1 << b) + rng.choice([-1, 0, 1, 2, -2])
    elif k < 0.60:   # long runs of ones near precision boundaries -> ties
        b = rng.randrange(20, width + 1)
        v = ((1 << b) - 1) ^ rng.getrandbits(rng.randrange(1, 6))
    else:
        v = rng.getrandbits(rng.randrange(1, width + 1))
    v &= (1 << width) - 1
    # upper register bits are ignored by W conversions: fill them with junk
    if width == 32:
        v |= rng.getrandbits(32) << 32
    return v & MASK64


def f2i_src(rng, fmt):
    f = _fmt(fmt)
    if rng.random() < 0.4:
        return fp_reg(rng, fmt, center=f.bias + 20, spread=48)
    # around the conversion limits and around small values with fractions
    target = rng.choice([31, 32, 63, 64, 0, 1, 2, -1, -2, 30, 62, 52, 23, 24])
    e = f.bias + target
    frac = _frac(rng, f)
    sign = rng.getrandbits(1)
    if 1 <= e < f.emask:
        raw = raw_from(f, sign, e, frac)
    else:
        raw = raw_from(f, sign, 1, frac)
    return box(fmt, raw)


def vector(rng, op, fmt, rms=(0, 1, 2, 3, 4)):
    """(op, fmt, rm, frm, a, b, c) with rm already legal; ~5% use RM_DYN + frm."""
    f = _fmt(fmt)
    rm = rng.choice(rms)
    frm = rng.choice(rms)
    if uses_rm(op) and rng.random() < 0.05:
        frm, rm = rm, RM_DYN
    a = fp_reg(rng, fmt)
    b = fp_reg(rng, fmt)
    c = fp_reg(rng, fmt)
    if op in (OP_FADD, OP_FSUB) and rng.random() < 0.5:
        # close exponents -> cancellation, ties, carries
        ra = a & ((1 << f.width) - 1)
        b = fp_reg(rng, fmt, center=_bexp(f, ra), spread=rng.choice([0, 1, 2, f.p + 2]))
    if op in FMA_OPS and rng.random() < 0.5:
        ra, rb = a & ((1 << f.width) - 1), b & ((1 << f.width) - 1)
        ep = _bexp(f, ra) + _bexp(f, rb) - f.bias
        if 0 < ep < f.emask:
            c = fp_reg(rng, fmt, center=ep, spread=rng.choice([0, 1, 2, f.p, 2 * f.p + 3]))
    if op == OP_FMUL and rng.random() < 0.3:
        # products near the overflow / underflow thresholds
        ea = rng.choice([f.emin - f.p, f.emin // 2, f.emax // 2, f.emax - 1])
        a = box(fmt, raw_from(f, rng.getrandbits(1), min(max(ea + f.bias, 1), f.emask - 1),
                              _frac(rng, f)))
    if op in (OP_FADD, OP_FSUB) and rng.random() < 0.15:
        # exact ties: b is half an ulp of a (or 1.5 ulp), so the sum sits on a midpoint
        ea = rng.randrange(f.p + 1, f.emask - 1)
        a = box(fmt, raw_from(f, rng.getrandbits(1), ea, _frac(rng, f)))
        b = box(fmt, raw_from(f, rng.getrandbits(1), ea - f.p + rng.choice([0, 1]),
                              rng.choice([0, 0, 1 << (f.fw - 1)])))
    if (op == OP_FMUL or op in FMA_OPS) and rng.random() < 0.15:
        # product just below 2^emin: (2 - x)(1 + y) * 2^(emin-1). Rounding may carry it
        # up to 2^emin, which is where tininess before/after rounding differ.
        ea = -rng.randrange(1, f.bias // 2)
        eb = f.emin - 1 - ea
        fa = f.fmask - rng.randrange(0, 4)
        fb = rng.randrange(0, 4)
        sa, sb = rng.getrandbits(1), rng.getrandbits(1)
        a = box(fmt, raw_from(f, sa, ea + f.bias, fa))
        b = box(fmt, raw_from(f, sb, eb + f.bias, fb))
        if op in FMA_OPS and rng.random() < 0.5:
            c = box(fmt, raw_from(f, rng.getrandbits(1), 0, rng.randrange(0, 3)))
    if op in F2I_OPS:
        a = f2i_src(rng, fmt)
    if op in I2F_OPS:
        width = 32 if op in (OP_FCVT_F_W, OP_FCVT_F_WU) else 64
        a = int_src(rng, width, op in (OP_FCVT_F_W, OP_FCVT_F_L))
    if op == OP_FCVT_F_F:
        src = FMT_S if fmt == FMT_D else FMT_D
        a = fp_reg(rng, src)
        if src == FMT_D and rng.random() < 0.5:
            # doubles that land in or near the single range
            a = raw_from(F64, rng.getrandbits(1),
                         F64.bias + rng.randrange(F32.emin - F32.p - 3, F32.emax + 3),
                         _frac(rng, F64))
    if op == OP_FMV_F_X:
        a = rng.getrandbits(64)
    if op in (OP_FMV_X_F, OP_FCLASS) and rng.random() < 0.3:
        a = rng.getrandbits(64)
    return op, fmt, rm, frm, a & MASK64, b & MASK64, c & MASK64


def random_vectors(seed, n, ops=ALL_OPS, fmts=(FMT_S, FMT_D)):
    import random
    rng = random.Random(seed)
    for _ in range(n):
        yield vector(rng, rng.choice(list(ops)), rng.choice(list(fmts)))


def corner_vectors(ops=ALL_OPS, fmts=(FMT_S, FMT_D), rms=(0, 1, 2, 3, 4)):
    """Exhaustive pairs over the special-value list, every op x fmt x rm (deterministic)."""
    for fmt in fmts:
        f = _fmt(fmt)
        sp = [box(fmt, r) for r in specials(f)]
        if fmt == FMT_S:
            sp.append(0x0000_0000_3F80_0000)      # not NaN-boxed 1.0f
        for op in ops:
            for rm in (rms if uses_rm(op) else (0,)):
                if op in I2F_OPS or op == OP_FMV_F_X:
                    width = 32 if op in (OP_FCVT_F_W, OP_FCVT_F_WU) else 64
                    for v in (0, 1, (1 << width) - 1, 1 << (width - 1), (1 << (width - 1)) - 1,
                              (1 << 24) + 1, (1 << 53) + 1, (1 << 25) - 1, 0xFFFF_FFFF_8000_0001):
                        yield op, fmt, rm, 0, v & MASK64, 0, 0
                    continue
                if op == OP_FCVT_F_F:
                    src = FMT_S if fmt == FMT_D else FMT_D
                    for a in [box(src, r) for r in specials(_fmt(src))]:
                        yield op, fmt, rm, 0, a, 0, 0
                    continue
                for a in sp:
                    if op in (OP_FSQRT, OP_FCLASS, OP_FMV_X_F) or op in F2I_OPS:
                        yield op, fmt, rm, 0, a, 0, 0
                        continue
                    for b in sp:
                        if op in FMA_OPS:
                            for c in sp[::3]:
                                yield op, fmt, rm, 0, a, b, c
                        else:
                            yield op, fmt, rm, 0, a, b, 0
