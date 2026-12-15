"""Bit-exact golden model of the Vortex-V floating-point unit (RV64 F + D), ADR 0019.

This is the *reference* for rtl/core/vortex_fpu.sv. It is written from the RISC-V
unprivileged spec (chapters "F" and "D", 20191213) and IEEE 754-2019, not from the RTL:
every rounded result is computed from the exact value (integers and exact rationals,
no host floating point) and then rounded once with `round_pack`.

The model itself is checked against Berkeley SoftFloat-3e built with the RISCV
specialization (committed fixture verif/fpu/fixtures/softfloat_vectors.txt, produced by
scripts/fpu_softfloat_fixture.py), so the reference chain is SoftFloat -> this model -> RTL.

Interface: ``fpu_exec(op, fmt, rm, a, b, c, frm=0) -> (result64, fflags)``

* ``op``   one of the OP_* codes (identical to vortex_fpu_pkg::fpu_op_e)
* ``fmt``  FMT_S (0) or FMT_D (1). For FP->FP conversion (OP_FCVT_F_F) it is the
           *destination* format; the source is the other one.
* ``rm``   instruction rounding mode field (RM_DYN selects ``frm``)
* ``a,b,c`` 64-bit register values (FP registers for FP sources, the x register for
           integer sources: FCVT.S/D.W[U]/L[U], FMV.W/D.X)
* result: the 64-bit value written to the destination register (NaN-boxed single,
  sign-extended 32-bit integer for W conversions / FMV.X.W, 0/1 for compares, the
  10-bit class mask for FCLASS)
* fflags: NV<<4 | DZ<<3 | OF<<2 | UF<<1 | NX
"""
from math import isqrt

# ---------------------------------------------------------------- encodings
# Operation codes. Keep in lockstep with rtl/core/vortex_fpu_pkg.sv (checked by
# model/test_fpu_model.py::test_op_codes_match_rtl_package).
OP_FADD, OP_FSUB, OP_FMUL, OP_FDIV, OP_FSQRT = 0, 1, 2, 3, 4
OP_FMADD, OP_FMSUB, OP_FNMSUB, OP_FNMADD = 5, 6, 7, 8
OP_FMIN, OP_FMAX = 9, 10
OP_FSGNJ, OP_FSGNJN, OP_FSGNJX = 11, 12, 13
OP_FEQ, OP_FLT, OP_FLE = 14, 15, 16
OP_FCLASS = 17
OP_FCVT_W_F, OP_FCVT_WU_F, OP_FCVT_L_F, OP_FCVT_LU_F = 18, 19, 20, 21
OP_FCVT_F_W, OP_FCVT_F_WU, OP_FCVT_F_L, OP_FCVT_F_LU = 22, 23, 24, 25
OP_FCVT_F_F = 26
OP_FMV_X_F, OP_FMV_F_X = 27, 28

OP_NAMES = {
    OP_FADD: "FADD", OP_FSUB: "FSUB", OP_FMUL: "FMUL", OP_FDIV: "FDIV", OP_FSQRT: "FSQRT",
    OP_FMADD: "FMADD", OP_FMSUB: "FMSUB", OP_FNMSUB: "FNMSUB", OP_FNMADD: "FNMADD",
    OP_FMIN: "FMIN", OP_FMAX: "FMAX", OP_FSGNJ: "FSGNJ", OP_FSGNJN: "FSGNJN",
    OP_FSGNJX: "FSGNJX", OP_FEQ: "FEQ", OP_FLT: "FLT", OP_FLE: "FLE", OP_FCLASS: "FCLASS",
    OP_FCVT_W_F: "FCVT_W_F", OP_FCVT_WU_F: "FCVT_WU_F", OP_FCVT_L_F: "FCVT_L_F",
    OP_FCVT_LU_F: "FCVT_LU_F", OP_FCVT_F_W: "FCVT_F_W", OP_FCVT_F_WU: "FCVT_F_WU",
    OP_FCVT_F_L: "FCVT_F_L", OP_FCVT_F_LU: "FCVT_F_LU", OP_FCVT_F_F: "FCVT_F_F",
    OP_FMV_X_F: "FMV_X_F", OP_FMV_F_X: "FMV_F_X",
}
ALL_OPS = sorted(OP_NAMES)

FMT_S, FMT_D = 0, 1
RM_RNE, RM_RTZ, RM_RDN, RM_RUP, RM_RMM, RM_DYN = 0, 1, 2, 3, 4, 7
RM_NAMES = {RM_RNE: "RNE", RM_RTZ: "RTZ", RM_RDN: "RDN", RM_RUP: "RUP", RM_RMM: "RMM"}

FLAG_NV, FLAG_DZ, FLAG_OF, FLAG_UF, FLAG_NX = 16, 8, 4, 2, 1

MASK32 = (1 << 32) - 1
MASK64 = (1 << 64) - 1
BOX = 0xFFFF_FFFF_0000_0000


class Fmt:
    """IEEE 754 binary interchange format parameters."""

    def __init__(self, ew, p):
        self.ew = ew                      # exponent field width
        self.p = p                        # precision incl. hidden bit
        self.fw = p - 1                   # fraction field width
        self.bias = (1 << (ew - 1)) - 1
        self.emax = self.bias
        self.emin = 1 - self.bias
        self.width = ew + p
        self.emask = (1 << ew) - 1
        self.fmask = (1 << self.fw) - 1
        self.qnan = (self.emask << self.fw) | (1 << (self.fw - 1))   # canonical NaN
        self.inf = self.emask << self.fw
        self.maxfin = ((self.emask - 1) << self.fw) | self.fmask


F32 = Fmt(8, 24)
F64 = Fmt(11, 53)
FMTS = {FMT_S: F32, FMT_D: F64}


# ---------------------------------------------------------------- register views
def unbox(fmt, reg):
    """FP register -> raw encoding of `fmt`. A single that is not NaN-boxed reads as
    the canonical NaN (RISC-V spec, "NaN Boxing of Narrower Values")."""
    if fmt == FMT_D:
        return reg & MASK64
    if (reg >> 32) & MASK32 != MASK32:
        return F32.qnan
    return reg & MASK32


def box(fmt, raw):
    return (BOX | raw) if fmt == FMT_S else raw


def sext32(v):
    v &= MASK32
    return (v | BOX) if v >> 31 else v


class Val:
    """Decoded operand. Finite values are sign * sig * 2**exp exactly."""

    __slots__ = ("sign", "kind", "sig", "exp", "snan", "raw")

    def __init__(self, f, raw):
        self.raw = raw
        self.sign = raw >> (f.width - 1)
        e = (raw >> f.fw) & f.emask
        m = raw & f.fmask
        self.snan = False
        if e == f.emask:
            if m:
                self.kind = "nan"
                self.snan = not (m >> (f.fw - 1)) & 1
            else:
                self.kind = "inf"
            self.sig, self.exp = 0, 0
        elif e == 0:
            self.kind = "zero" if m == 0 else "sub"
            self.sig, self.exp = m, f.emin - f.fw
        else:
            self.kind = "norm"
            self.sig, self.exp = m | (1 << f.fw), e - f.bias - f.fw

    @property
    def nan(self):
        return self.kind == "nan"

    @property
    def inf(self):
        return self.kind == "inf"

    @property
    def zero(self):
        return self.kind == "zero"


# ---------------------------------------------------------------- rounding
def _round_int(sign, n, shift, sticky, rm):
    """Round the non-negative value (n + sticky*eps) / 2**shift to an integer.

    `sticky` means the true value is strictly above n (by less than one unit of n).
    Returns (rounded integer, inexact)."""
    if shift <= 0:
        assert not sticky, "sticky requires dropped bits"
        return n << (-shift), False
    q = n >> shift
    r = n & ((1 << shift) - 1)
    half = 1 << (shift - 1)
    inexact = bool(r) or sticky
    if not inexact:
        return q, False
    if rm == RM_RNE:
        up = r > half or (r == half and (sticky or (q & 1)))
    elif rm == RM_RMM:
        up = r >= half
    elif rm == RM_RTZ:
        up = False
    elif rm == RM_RDN:
        up = bool(sign)
    elif rm == RM_RUP:
        up = not sign
    else:
        raise ValueError(f"bad rounding mode {rm}")
    return q + up, True


def round_pack(f, sign, sig, exp, rm, sticky=False):
    """Round sign * (sig + sticky*eps) * 2**exp (sig > 0) to format f.

    Returns (raw encoding, flags). Tininess is detected after rounding (RISC-V):
    the result is tiny when rounding to p bits with an unbounded exponent range gives
    a magnitude below 2**emin. UF is raised when tiny and inexact."""
    assert sig > 0
    if sticky:
        # Give the sticky information room below any rounding position we use.
        sig, exp = (sig << 2) | 1, exp - 2
        sticky = False
    e_lead = sig.bit_length() - 1 + exp        # exponent of the leading bit
    flags = 0
    # Tininess after rounding: round at p bits, unbounded exponent.
    q_unb = e_lead - (f.p - 1)
    r_unb, _ = _round_int(sign, sig, q_unb - exp, False, rm)
    e_unb = q_unb + r_unb.bit_length() - 1
    tiny = e_unb < f.emin
    # Actual rounding at the quantum of the destination (subnormal aware).
    q = max(e_lead, f.emin) - (f.p - 1)
    r, inexact = _round_int(sign, sig, q - exp, False, rm)
    if r >> f.p:                                # carry out of the significand
        r >>= 1
        q += 1
    if r == 0:                                  # rounded to zero (subnormal range)
        raw = 0
    elif r >> (f.p - 1):                        # normal
        e_res = q + f.p - 1
        if e_res > f.emax:
            flags |= FLAG_OF | FLAG_NX
            to_inf = rm in (RM_RNE, RM_RMM) or (rm == RM_RUP and not sign) or \
                (rm == RM_RDN and sign)
            raw = f.inf if to_inf else f.maxfin
            return raw | (sign << (f.width - 1)), flags
        raw = ((e_res + f.bias) << f.fw) | (r & f.fmask)
    else:                                       # subnormal
        assert q == f.emin - (f.p - 1)
        raw = r
    if inexact:
        flags |= FLAG_NX
        if tiny:
            flags |= FLAG_UF
    return raw | (sign << (f.width - 1)), flags


# ---------------------------------------------------------------- helpers
def _rm(rm, frm):
    r = frm if rm == RM_DYN else rm
    if r not in RM_NAMES:
        raise ValueError(f"reserved rounding mode {r} (illegal instruction)")
    return r


def _zero(f, sign):
    return sign << (f.width - 1)


def _inf(f, sign):
    return f.inf | (sign << (f.width - 1))


def _add_exact(f, s1, sig1, e1, s2, sig2, e2, rm):
    """Round s1*sig1*2^e1 + s2*sig2*2^e2 (both finite, possibly zero)."""
    e = min(e1, e2)
    v = (-1 if s1 else 1) * (sig1 << (e1 - e)) + (-1 if s2 else 1) * (sig2 << (e2 - e))
    if v == 0:
        if sig1 == 0 and sig2 == 0 and s1 == s2:
            return _zero(f, s1), 0
        return _zero(f, 1 if rm == RM_RDN else 0), 0
    sign = 1 if v < 0 else 0
    return round_pack(f, sign, abs(v), e, rm)


def _fma(f, a, b, c, neg_prod, neg_add, rm):
    """(+/-)(a*b) (+/-) c with one rounding. a, b, c are Val."""
    if a.nan or b.nan or c.nan:
        flags = FLAG_NV if (a.snan or b.snan or c.snan) else 0
        # RISC-V: inf*0 + qNaN still raises NV.
        if (a.inf and b.zero) or (a.zero and b.inf):
            flags |= FLAG_NV
        return f.qnan, flags
    sp = a.sign ^ b.sign ^ neg_prod
    sc = c.sign ^ neg_add
    if (a.inf and b.zero) or (a.zero and b.inf):
        return f.qnan, FLAG_NV
    if a.inf or b.inf:
        if c.inf and sc != sp:
            return f.qnan, FLAG_NV
        return _inf(f, sp), 0
    if c.inf:
        return _inf(f, sc), 0
    return _add_exact(f, sp, a.sig * b.sig, a.exp + b.exp, sc, c.sig, c.exp, rm)


def _div(f, a, b, rm):
    if a.nan or b.nan:
        return f.qnan, FLAG_NV if (a.snan or b.snan) else 0
    s = a.sign ^ b.sign
    if (a.inf and b.inf) or (a.zero and b.zero):
        return f.qnan, FLAG_NV
    if a.inf or b.zero:
        return _inf(f, s), (0 if a.inf else FLAG_DZ)
    if a.zero or b.inf:
        return _zero(f, s), 0
    # Quotient with enough bits (>= p+2) and a sticky remainder.
    k = 2 * f.p + 4 + b.sig.bit_length()
    num = a.sig << k
    q, r = divmod(num, b.sig)
    return round_pack(f, s, q, a.exp - b.exp - k, rm, sticky=r != 0)


def _sqrt(f, a, rm):
    if a.nan:
        return f.qnan, FLAG_NV if a.snan else 0
    if a.zero:
        return a.raw, 0
    if a.sign:
        return f.qnan, FLAG_NV
    if a.inf:
        return a.raw, 0
    k = 2 * f.p + 8
    if (a.exp - k) & 1:
        k += 1
    x = a.sig << k
    s = isqrt(x)
    return round_pack(f, 0, s, (a.exp - k) // 2, rm, sticky=s * s != x)


def _minmax(f, a, b, is_max):
    flags = FLAG_NV if (a.snan or b.snan) else 0
    if a.nan and b.nan:
        return f.qnan, flags
    if a.nan:
        return b.raw, flags
    if b.nan:
        return a.raw, flags
    lt = _lt(a, b) or (a.zero and b.zero and a.sign and not b.sign)
    if is_max:
        return (b.raw if lt else a.raw), flags
    return (a.raw if lt else b.raw), flags


def _num(v):
    """Exact value of a finite or infinite Val as a sortable key."""
    if v.inf:
        return (-1 if v.sign else 1, 1, 0)
    if v.zero:
        return (0, 0, 0)
    from fractions import Fraction
    x = Fraction(v.sig) * (Fraction(2) ** v.exp)
    return (-1 if v.sign else 1, 0, x)


def _lt(a, b):
    sa, ia, xa = _num(a)
    sb, ib, xb = _num(b)
    va = (sa * ia, sa * xa)
    vb = (sb * ib, sb * xb)
    return va < vb


def _eq(a, b):
    if a.zero and b.zero:
        return True
    return _num(a) == _num(b)


def _classify(f, v):
    s = v.sign
    if v.kind == "inf":
        return 1 << (0 if s else 7)
    if v.kind == "norm":
        return 1 << (1 if s else 6)
    if v.kind == "sub":
        return 1 << (2 if s else 5)
    if v.kind == "zero":
        return 1 << (3 if s else 4)
    return 1 << (8 if v.snan else 9)


def _f2i(f, v, rm, width, signed):
    """FP -> integer with RISC-V saturation. Returns (unsigned `width`-bit value, flags)."""
    if signed:
        lo, hi = -(1 << (width - 1)), (1 << (width - 1)) - 1
    else:
        lo, hi = 0, (1 << width) - 1
    if v.nan:
        return hi & ((1 << width) - 1), FLAG_NV
    if v.inf:
        return (lo if v.sign else hi) & ((1 << width) - 1), FLAG_NV
    if v.zero:
        return 0, 0
    # magnitude rounded to an integer
    if v.exp >= 0:
        mag, inexact = v.sig << v.exp, False
    else:
        mag, inexact = _round_int(v.sign, v.sig, -v.exp, False, rm)
    val = -mag if v.sign else mag
    if val < lo or val > hi:
        return (lo if v.sign else hi) & ((1 << width) - 1), FLAG_NV
    return val & ((1 << width) - 1), (FLAG_NX if inexact else 0)


def _i2f(f, x, width, signed, rm):
    x &= (1 << width) - 1
    sign = 0
    if signed and x >> (width - 1):
        x = (1 << width) - x
        sign = 1
    if x == 0:
        return 0, 0
    return round_pack(f, sign, x, 0, rm)


# ---------------------------------------------------------------- top level
def fpu_exec(op, fmt, rm, a, b=0, c=0, frm=0):
    """Execute one FPU operation; see module docstring. Returns (result64, fflags)."""
    f = FMTS[fmt]
    a &= MASK64
    b &= MASK64
    c &= MASK64

    def V(reg, which_fmt=fmt):
        return Val(FMTS[which_fmt], unbox(which_fmt, reg))

    if op in (OP_FADD, OP_FSUB, OP_FMUL, OP_FDIV, OP_FSQRT, OP_FMADD, OP_FMSUB,
              OP_FNMSUB, OP_FNMADD, OP_FCVT_F_W, OP_FCVT_F_WU, OP_FCVT_F_L,
              OP_FCVT_F_LU, OP_FCVT_F_F, OP_FCVT_W_F, OP_FCVT_WU_F, OP_FCVT_L_F,
              OP_FCVT_LU_F):
        r = _rm(rm, frm)
    else:
        r = rm

    if op in (OP_FADD, OP_FSUB):
        va, vb = V(a), V(b)
        one = Val(f, (f.bias << f.fw))
        nb = 1 if op == OP_FSUB else 0
        res, fl = _fma(f, va, one, vb, 0, nb, r)
        return box(fmt, res), fl
    if op == OP_FMUL:
        va, vb = V(a), V(b)
        if va.nan or vb.nan or va.inf or vb.inf or va.zero or vb.zero:
            zero = Val(f, _zero(f, va.sign ^ vb.sign))
            res, fl = _fma(f, va, vb, zero, 0, 0, r)
        else:
            res, fl = round_pack(f, va.sign ^ vb.sign, va.sig * vb.sig, va.exp + vb.exp, r)
        return box(fmt, res), fl
    if op in (OP_FMADD, OP_FMSUB, OP_FNMSUB, OP_FNMADD):
        neg_prod = op in (OP_FNMSUB, OP_FNMADD)
        neg_add = op in (OP_FMSUB, OP_FNMADD)
        res, fl = _fma(f, V(a), V(b), V(c), int(neg_prod), int(neg_add), r)
        return box(fmt, res), fl
    if op == OP_FDIV:
        res, fl = _div(f, V(a), V(b), r)
        return box(fmt, res), fl
    if op == OP_FSQRT:
        res, fl = _sqrt(f, V(a), r)
        return box(fmt, res), fl
    if op in (OP_FMIN, OP_FMAX):
        res, fl = _minmax(f, V(a), V(b), op == OP_FMAX)
        return box(fmt, res), fl
    if op in (OP_FSGNJ, OP_FSGNJN, OP_FSGNJX):
        ra, rb = unbox(fmt, a), unbox(fmt, b)
        sb = rb >> (f.width - 1)
        sa = ra >> (f.width - 1)
        s = {OP_FSGNJ: sb, OP_FSGNJN: sb ^ 1, OP_FSGNJX: sa ^ sb}[op]
        res = (ra & ~(1 << (f.width - 1))) | (s << (f.width - 1))
        return box(fmt, res), 0
    if op in (OP_FEQ, OP_FLT, OP_FLE):
        va, vb = V(a), V(b)
        if va.nan or vb.nan:
            if op == OP_FEQ:
                return 0, FLAG_NV if (va.snan or vb.snan) else 0
            return 0, FLAG_NV
        if op == OP_FEQ:
            return int(_eq(va, vb)), 0
        if op == OP_FLT:
            return int(_lt(va, vb) and not _eq(va, vb)), 0
        return int(_lt(va, vb) or _eq(va, vb)), 0
    if op == OP_FCLASS:
        return _classify(f, V(a)), 0
    if op in (OP_FCVT_W_F, OP_FCVT_WU_F, OP_FCVT_L_F, OP_FCVT_LU_F):
        width = 32 if op in (OP_FCVT_W_F, OP_FCVT_WU_F) else 64
        signed = op in (OP_FCVT_W_F, OP_FCVT_L_F)
        res, fl = _f2i(f, V(a), r, width, signed)
        return (sext32(res) if width == 32 else res), fl
    if op in (OP_FCVT_F_W, OP_FCVT_F_WU, OP_FCVT_F_L, OP_FCVT_F_LU):
        width = 32 if op in (OP_FCVT_F_W, OP_FCVT_F_WU) else 64
        signed = op in (OP_FCVT_F_W, OP_FCVT_F_L)
        res, fl = _i2f(f, a, width, signed, r)
        return box(fmt, res), fl
    if op == OP_FCVT_F_F:
        src = FMT_S if fmt == FMT_D else FMT_D
        v = V(a, src)
        if v.nan:
            return box(fmt, f.qnan), FLAG_NV if v.snan else 0
        if v.inf:
            return box(fmt, _inf(f, v.sign)), 0
        if v.zero:
            return box(fmt, _zero(f, v.sign)), 0
        res, fl = round_pack(f, v.sign, v.sig, v.exp, r)
        return box(fmt, res), fl
    if op == OP_FMV_X_F:
        return (sext32(a) if fmt == FMT_S else a), 0
    if op == OP_FMV_F_X:
        return box(fmt, a & (MASK32 if fmt == FMT_S else MASK64)), 0
    raise ValueError(f"unknown op {op}")


def uses_rm(op):
    """True when the op rounds (the rm field is meaningful and must be legal)."""
    return op in (OP_FADD, OP_FSUB, OP_FMUL, OP_FDIV, OP_FSQRT, OP_FMADD, OP_FMSUB,
                  OP_FNMSUB, OP_FNMADD, OP_FCVT_W_F, OP_FCVT_WU_F, OP_FCVT_L_F,
                  OP_FCVT_LU_F, OP_FCVT_F_W, OP_FCVT_F_WU, OP_FCVT_F_L, OP_FCVT_F_LU,
                  OP_FCVT_F_F)


def num_sources(op):
    if op in (OP_FMADD, OP_FMSUB, OP_FNMSUB, OP_FNMADD):
        return 3
    if op in (OP_FSQRT, OP_FCLASS, OP_FCVT_W_F, OP_FCVT_WU_F, OP_FCVT_L_F, OP_FCVT_LU_F,
              OP_FCVT_F_W, OP_FCVT_F_WU, OP_FCVT_F_L, OP_FCVT_F_LU, OP_FCVT_F_F,
              OP_FMV_X_F, OP_FMV_F_X):
        return 1
    return 2


# ---------------------------------------------------------------- instruction decode
# Maps F/D instruction encodings to (op, fmt, rm). This is the table the decoder and the
# ISS integration (ADR 0019, "Integration plan") use, so the op codes above are never
# retyped by hand. model/test_fpu_model.py checks it against GNU as encodings.
OPC_LOAD_FP, OPC_STORE_FP = 0b0000111, 0b0100111
OPC_FMADD, OPC_FMSUB, OPC_FNMSUB, OPC_FNMADD, OPC_OP_FP = (0b1000011, 0b1000111, 0b1001011,
                                                           0b1001111, 0b1010011)
_FMA_OPC = {OPC_FMADD: OP_FMADD, OPC_FMSUB: OP_FMSUB, OPC_FNMSUB: OP_FNMSUB,
            OPC_FNMADD: OP_FNMADD}
_F5_ARITH = {0b00000: OP_FADD, 0b00001: OP_FSUB, 0b00010: OP_FMUL, 0b00011: OP_FDIV}


def decode_fp(inst):
    """Decode one 32-bit F/D instruction.

    Returns a dict with keys op (OP_* or "FLW"/"FLD"/"FSW"/"FSD"), fmt, rm, rd, rs1, rs2,
    rs3, and the register files involved (rd_int: result goes to x[rd]; rs1_int: rs1 is
    an x register), or None when the encoding is not a legal F/D instruction. Rounding
    mode legality (rm 5/6, or DYN with frm > 4) is checked at execute, not here."""
    opc = inst & 0x7F
    rd, f3 = (inst >> 7) & 31, (inst >> 12) & 7
    rs1, rs2, rs3 = (inst >> 15) & 31, (inst >> 20) & 31, (inst >> 27) & 31
    fmt2 = (inst >> 25) & 3
    base = dict(rd=rd, rs1=rs1, rs2=rs2, rs3=rs3, rm=f3, rd_int=False, rs1_int=False)
    if opc in (OPC_LOAD_FP, OPC_STORE_FP):
        width = {0b010: FMT_S, 0b011: FMT_D}.get(f3)
        if width is None:
            return None
        name = ("FL" if opc == OPC_LOAD_FP else "FS") + ("W" if width == FMT_S else "D")
        return dict(base, op=name, fmt=width, rs1_int=True)
    if fmt2 > 1:
        return None                                    # H and Q formats: not implemented
    if opc in _FMA_OPC:
        return dict(base, op=_FMA_OPC[opc], fmt=fmt2)
    if opc != OPC_OP_FP:
        return None
    f5 = inst >> 27
    if f5 in _F5_ARITH:
        return dict(base, op=_F5_ARITH[f5], fmt=fmt2)
    if f5 == 0b01011 and rs2 == 0:
        return dict(base, op=OP_FSQRT, fmt=fmt2)
    if f5 == 0b00100 and f3 <= 2:
        return dict(base, op=(OP_FSGNJ, OP_FSGNJN, OP_FSGNJX)[f3], fmt=fmt2)
    if f5 == 0b00101 and f3 <= 1:
        return dict(base, op=(OP_FMIN, OP_FMAX)[f3], fmt=fmt2)
    if f5 == 0b01000 and rs2 == 1 - fmt2:              # FCVT.S.D (fmt=S, rs2=D) / FCVT.D.S
        return dict(base, op=OP_FCVT_F_F, fmt=fmt2)
    if f5 == 0b10100 and f3 <= 2:
        return dict(base, op=(OP_FLE, OP_FLT, OP_FEQ)[f3], fmt=fmt2, rd_int=True)
    if f5 == 0b11100 and rs2 == 0 and f3 == 0b001:
        return dict(base, op=OP_FCLASS, fmt=fmt2, rd_int=True)
    if f5 == 0b11100 and rs2 == 0 and f3 == 0b000:
        return dict(base, op=OP_FMV_X_F, fmt=fmt2, rd_int=True)
    if f5 == 0b11110 and rs2 == 0 and f3 == 0b000:
        return dict(base, op=OP_FMV_F_X, fmt=fmt2, rs1_int=True)
    if f5 == 0b11000 and rs2 <= 3:
        return dict(base, op=(OP_FCVT_W_F, OP_FCVT_WU_F, OP_FCVT_L_F, OP_FCVT_LU_F)[rs2],
                    fmt=fmt2, rd_int=True)
    if f5 == 0b11010 and rs2 <= 3:
        return dict(base, op=(OP_FCVT_F_W, OP_FCVT_F_WU, OP_FCVT_F_L, OP_FCVT_F_LU)[rs2],
                    fmt=fmt2, rs1_int=True)
    return None
