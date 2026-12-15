#!/usr/bin/env python3
"""Build Berkeley SoftFloat-3e (RISCV specialization) and use it as the reference for
the Vortex-V FPU golden model (ADR 0018).

Two jobs:

  # cross-check model/fpu_model.py against SoftFloat on N seeded random vectors
  python3 scripts/fpu_softfloat_fixture.py --softfloat ~/src/berkeley-softfloat-3 \
      --check --seed 1 --count 1000000

  # (re)generate the committed fixture (a reviewed change, CLAUDE.md)
  python3 scripts/fpu_softfloat_fixture.py --softfloat ~/src/berkeley-softfloat-3 --write

The SoftFloat source is not vendored: clone https://github.com/ucb-bar/berkeley-softfloat-3
(pinned commit below) anywhere and pass its path. Nothing is downloaded by this script.
The fixture records the commit it was produced with.
"""
import argparse
import os
import random
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "model"))
sys.path.insert(0, str(ROOT / "verif" / "fpu"))

from fpu_model import ALL_OPS, FMT_D, FMT_S, OP_NAMES, RM_DYN, fpu_exec  # noqa: E402
from fpu_vectors import corner_vectors, vector  # noqa: E402

SOFTFLOAT_COMMIT = "7ba7965422693f5f45b41378481f25916673d3b1"
FIXTURE = ROOT / "verif" / "fpu" / "fixtures" / "softfloat_vectors.txt"
FIXTURE_SEED = 20261215
FIXTURE_RANDOM_PER_OP_FMT = 120


def build(sf_src: Path, out: Path) -> Path:
    """Build softfloat.a (RISCV specialization) and the driver; return the driver path."""
    bdir = sf_src / "build" / "Linux-x86_64-GCC"
    objdir = out / "sf"
    objdir.mkdir(parents=True, exist_ok=True)
    # Build out of tree: copy the platform header + Makefile, point SOURCE_DIR at the source.
    for name in ("Makefile", "platform.h"):
        (objdir / name).write_text((bdir / name).read_text())
    subprocess.run(["make", "-s", "-j2", f"SOURCE_DIR={sf_src / 'source'}",
                    "SPECIALIZE_TYPE=RISCV"], cwd=objdir, check=True)
    exe = out / "softfloat_ref"
    subprocess.run(["gcc", "-O2", "-Wall", "-Wextra", "-DSOFTFLOAT_FAST_INT64",
                    f"-I{sf_src / 'source' / 'include'}", f"-I{objdir}",
                    str(ROOT / "verif" / "fpu" / "softfloat_ref.c"), str(objdir / "softfloat.a"),
                    "-o", str(exe)], check=True)
    return exe


def run_ref(exe: Path, vecs):
    """Run vectors (op, fmt, rm, frm, a, b, c) through SoftFloat; returns [(res, flags)]."""
    lines = []
    for op, fmt, rm, frm, a, b, c in vecs:
        eff = frm if rm == RM_DYN else rm
        lines.append(f"{op} {fmt} {eff} {a:x} {b:x} {c:x}\n")
    out = subprocess.run([str(exe)], input="".join(lines), capture_output=True, text=True,
                         check=True).stdout.split("\n")
    res = []
    for ln in out[:len(vecs)]:
        r, fl = ln.split()
        res.append((int(r, 16), int(fl, 16)))
    assert len(res) == len(vecs)
    return res


def fixture_vectors():
    rng = random.Random(FIXTURE_SEED)
    vecs = list(corner_vectors(rms=(0, 1, 2, 3, 4)))
    # thin the exhaustive corner set to keep the fixture reviewable
    vecs = vecs[::40]
    for op in ALL_OPS:
        for fmt in (FMT_S, FMT_D):
            for _ in range(FIXTURE_RANDOM_PER_OP_FMT):
                vecs.append(vector(rng, op, fmt))
    return vecs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--softfloat", required=True, type=Path, help="berkeley-softfloat-3 checkout")
    ap.add_argument("--check", action="store_true", help="cross-check the model")
    ap.add_argument("--write", action="store_true", help="regenerate the committed fixture")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--count", type=int, default=200_000)
    ap.add_argument("--corners", action="store_true", help="also check all corner vectors")
    args = ap.parse_args()
    sf = args.softfloat.resolve()
    head = subprocess.run(["git", "-C", str(sf), "rev-parse", "HEAD"], capture_output=True,
                          text=True).stdout.strip()
    if head and head != SOFTFLOAT_COMMIT:
        print(f"warning: SoftFloat at {head}, fixture pinned to {SOFTFLOAT_COMMIT}")
    with tempfile.TemporaryDirectory() as td:
        exe = build(sf, Path(td))
        if args.check:
            rng = random.Random(args.seed)
            vecs = [vector(rng, rng.choice(ALL_OPS), rng.choice((FMT_S, FMT_D)))
                    for _ in range(args.count)]
            if args.corners:
                vecs += list(corner_vectors())
            bad = 0
            chunk = 50_000
            for i in range(0, len(vecs), chunk):
                part = vecs[i:i + chunk]
                for v, (r, fl) in zip(part, run_ref(exe, part)):
                    m = fpu_exec(v[0], v[1], v[2], v[4], v[5], v[6], frm=v[3])
                    if m != (r, fl):
                        bad += 1
                        if bad <= 20:
                            print(f"MISMATCH {OP_NAMES[v[0]]} fmt={v[1]} rm={v[2]} frm={v[3]} "
                                  f"a={v[4]:016x} b={v[5]:016x} c={v[6]:016x} "
                                  f"model={m[0]:016x}/{m[1]:02x} softfloat={r:016x}/{fl:02x}")
            print(f"{len(vecs)} vectors, {bad} mismatches (seed {args.seed})")
            return 1 if bad else 0
        if args.write:
            vecs = fixture_vectors()
            res = run_ref(exe, vecs)
            FIXTURE.parent.mkdir(parents=True, exist_ok=True)
            with open(FIXTURE, "w") as fh:
                fh.write(f"# Berkeley SoftFloat-3e {SOFTFLOAT_COMMIT}, SPECIALIZE_TYPE=RISCV, "
                         f"tininess after rounding. Generated by scripts/fpu_softfloat_fixture.py "
                         f"(seed {FIXTURE_SEED}).\n")
                fh.write("# op fmt rm frm a b c result fflags  (op codes: model/fpu_model.py)\n")
                for (op, fmt, rm, frm, a, b, c), (r, fl) in zip(vecs, res):
                    fh.write(f"{op} {fmt} {rm} {frm} {a:016x} {b:016x} {c:016x} {r:016x} {fl:02x}\n")
            print(f"wrote {len(vecs)} vectors to {FIXTURE.relative_to(ROOT)}")
            return 0
    ap.error("pass --check or --write")
    return 2


if __name__ == "__main__":
    sys.exit(main())
