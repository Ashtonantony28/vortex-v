# 0019. RV64 F/D floating-point unit: one sequential FMA-based datapath, SoftFloat-checked model

- **Status:** Proposed (to be Accepted with ADR 0018 when branch `vx-priv` merges; integration steps 1-6 and 8 are done, see "Integration status")
- **Date:** 2026-12-15

## Context

Running a standard RISC-V Linux user space (RV64GC: `lp64d` binaries) needs the F and D
extensions. Nothing in the repo does floating point today. The privileged-mode / MMU / A / C work
is going on in parallel in `vortex_core.sv`, `vortex_decoder.sv`, `vortex_csr.sv` and the ISS, so
this change delivers the FPU as a **standalone, verified block** with an integration plan, and
does not touch those files.

Requirements: IEEE 754 binary32 and binary64 with the RISC-V rules (canonical NaN, NaN-boxing of
singles, RNE/RTZ/RDN/RUP/RMM and dynamic `frm`, accrued NV/DZ/OF/UF/NX with tininess detected
after rounding, saturating float->int conversion), subnormals in hardware, synthesisable on
sky130 at about 25 MHz, and **area before speed**.

Options weighed:

- **Separate pipelined adder, multiplier and divider (e.g. FPnew-style).** Fast, but three
  rounders, a 53x53 array multiplier and a far larger area than a 25 MHz in-order core can use.
- **One sequential unit around a fused multiply-add.** FADD/FSUB are `x*1 + z`, FMUL is
  `x*y + 0`, so one exact align-and-add, one normalizer and one rounder serve every arithmetic
  op. The multiplier is a small radix-2^k shift-and-add array; divide and square root are
  restoring one-bit-per-cycle loops that share a single subtractor. Slow (14-cycle multiply,
  ~55-cycle divide) but small, and the in-order core already stalls on its multi-cycle divider.
- **Software emulation (trap and emulate).** No area, but every FP op costs hundreds of cycles
  and Linux user space would need an M-mode emulator.

For the reference, a golden model that is only "the same algorithm in Python" would share the
RTL's misconceptions. Berkeley SoftFloat-3e is the de-facto reference (Spike uses it) and its
RISCV specialization encodes the RISC-V NaN and conversion rules.

## Decision

### The unit (`rtl/core/vortex_fpu.sv`, file list `rtl/core/fpu_files.f`)

We will build one sequential FPU, one operation in flight, with a valid/ready handshake:

| Port | Meaning |
|---|---|
| `in_valid` / `in_ready` | issue; `in_ready` is high only when idle |
| `in_op` (5 b), `in_fmt` | `vortex_fpu_pkg::FPU_*` op, `FMT_S`/`FMT_D` (destination format for `FPU_FCVT_F_F`) |
| `in_rm`, `frm` | instruction rm field and `fcsr.frm`; `RM_DYN` selects `frm` inside the unit |
| `in_a`, `in_b`, `in_c` | rs1/rs2/rs3 values, 64 bits; FP registers raw (NaN-box checked inside), x registers for `FCVT.*.W/L` and `FMV.*.X` |
| `in_rm_illegal` | combinational decode helper: the op rounds and the resolved rm is 5, 6 or 7 (the core must raise illegal instruction instead of issuing) |
| `out_valid` / `out_ready` | result handshake; result and flags are held until taken |
| `out_result`, `out_fflags` | 64-bit value for rd (NaN-boxed single, sign-extended word, 0/1, class mask) and NV/DZ/OF/UF/NX |

Sequencer: `IDLE -> PRE -> {MUL -> ADD | ADD | DIV | SQRT | F2I} -> NORM -> ROUND -> DONE`.
`PRE` classifies and normalizes the operands, resolves every NaN/inf/zero special case and
finishes the non-arithmetic ops. Submodules, one per file: `vortex_fpu_classify`,
`vortex_fpu_prenorm`, `vortex_fpu_lzc`, `vortex_fpu_fma_add` (exact 165-bit align/add with a
sticky bit, so FMA rounds once), `vortex_fpu_norm`, `vortex_fpu_round` (the only rounder;
tininess after rounding), `vortex_fpu_f2i`, `vortex_fpu_misc`.

Latency (accept edge to `out_valid`, default `MUL_DIGIT_W=4`; the bench asserts every one):

| Op | Cycles |
|---|---|
| FSGNJ*, FMIN/FMAX, FEQ/FLT/FLE, FCLASS, FMV.*, and any NaN/inf/zero special case | 1 |
| FCVT.W/WU/L/LU.S/D | 2 |
| FCVT.S/D.W/WU/L/LU, FCVT.S.D, FCVT.D.S | 3 |
| FADD, FSUB | 4 (2 when the exact sum is zero) |
| FMUL, FMADD, FMSUB, FNMSUB, FNMADD | 1 + ceil(53/`MUL_DIGIT_W`) + 3 = 18 |
| FDIV | S 29, D 58 |
| FSQRT | S 29, D 57 |

After `out_valid & out_ready` the unit is idle on the next cycle. `MUL_DIGIT_W` trades
multiplier area for FMA latency (1 -> 57 cycles, 8 -> 11 cycles); every value from 1 to 53 lints.
Size: about 17.6k generic gates incl. 864 flip-flops (yosys 0.33 `synth` + `abc` on the
`sv2v` output; not sky130-mapped, no timing yet).

### The reference chain

- `model/fpu_model.py` is the golden model: written from the spec with exact integer arithmetic
  (no host floats) and one rounding function.
- It is checked against **Berkeley SoftFloat-3e** (commit `7ba79654`, `SPECIALIZE_TYPE=RISCV`,
  tininess after rounding) through `verif/fpu/softfloat_ref.c`: zero mismatches on 1,000,000
  seeded random vectors and on the full 240k-vector special-value cross product. SoftFloat is not
  vendored; `scripts/fpu_softfloat_fixture.py --softfloat <checkout>` builds it and either
  cross-checks or regenerates the committed fixture
  `verif/fpu/fixtures/softfloat_vectors.txt` (12,966 vectors, every op x fmt x rm).
- RMM has no host-C reference; besides SoftFloat it has hand-derived tests in
  `model/test_fpu_model.py`, as do tininess-after-rounding and the conversion saturation rules.
- The RTL is checked bit-exact against the model (random + corners) and directly against the
  SoftFloat fixture. Two rounder mutants (RNE ties-away, tininess-before-rounding) are compiled in
  by test-only defines and must make the bench fail.

### Integration plan (for the core work with PRIV=1; not done in this change)

1. **FP register file.** `vortex_fpregfile`: 32 x 64, three read ports (rs1, rs2, rs3), one write
   port; no hard-wired zero register. Single-precision writes are already NaN-boxed by the FPU
   (and by FLW, which must box the loaded word itself).
2. **CSRs (`vortex_csr.sv`).** `fflags` (0x001, 5 bits), `frm` (0x002, 3 bits), `fcsr` (0x003,
   `frm<<5 | fflags`), all user-accessible. An FP op that retires ORs `out_fflags` into `fflags`
   and sets `mstatus.FS = Dirty`. `misa` gains F (bit 5) and D (bit 3).
3. **`mstatus.FS` (bits 14:13: Off/Initial/Clean/Dirty) and SD (bit 63).** Reset value Off
   (Linux turns it on). With FS = Off, every F/D instruction (including FLW/FLD/FSW/FSD, the
   compressed FP loads/stores and any access to `fflags`/`frm`/`fcsr`) raises illegal
   instruction. Any instruction that writes an f register or `fflags`/`frm`/`fcsr` sets FS =
   Dirty (the simple, legal implementation: no Clean tracking in hardware; SD = (FS == Dirty)).
   The same FS/SD bits appear in `sstatus`.
4. **Decoder (`vortex_decoder.sv`).** Opcodes LOAD-FP 0x07, STORE-FP 0x27, FMADD 0x43,
   FMSUB 0x47, FNMSUB 0x4B, FNMADD 0x4F, OP-FP 0x53. The mapping from encoding to
   `(FPU_* op, fmt, rm)` is `model/fpu_model.py::decode_fp`, checked against GNU `as`
   encodings in `model/test_fpu_model.py`; the SV decoder should be generated from (or tested
   against) that table, not retyped. Per op the decoder must say which register files are read
   (`rs1_int` for FCVT.*.W/L and FMV.*.X) and written (`rd_int` for FEQ/FLT/FLE, FCLASS,
   FCVT.W/L.*, FMV.X.*). fmt 2 (H) and 3 (Q) are illegal. rm 5/6, and DYN with `frm` > 4, are
   illegal for ops that round: use `in_rm_illegal` (it already resolves `frm`).
5. **Loads/stores.** FLW (funct3 010) / FLD (011) / FSW / FSD use the integer AGU and the
   existing load/store path (and its misaligned-trap and, with PRIV=1, page-fault rules);
   FLW NaN-boxes the 32-bit value, FSW stores the low 32 bits **without** a box check. The C
   extension adds C.FLD/C.FSD (quadrant 0, funct3 001/101), C.FLDSP/C.FSDSP (quadrant 2,
   funct3 001/101); on RV64 the C.FLW/C.FSW slots are C.LD/C.SD, so only the D forms exist.
   The C expander maps them to the 32-bit FLD/FSD before decode.
6. **In-order stall (`vortex_core.sv`).** Same pattern as `vortex_muldiv`: an FP op is issued
   (`in_valid`) the first cycle it is at execute and the unit is idle; the core holds pc and
   suppresses retire (`fpu_stall`) until `out_valid`, then writes `out_result` to x[rd] or f[rd],
   ORs `out_fflags` into `fflags`, sets FS = Dirty and retires with `out_ready` = 1 in that cycle.
   Interrupts are taken only between instructions, never while the FPU is busy (as for muldiv,
   ADR 0015). The FPU never traps; every exception is a flag.
7. **Out-of-order core.** Later: the FPU becomes a non-pipelined functional unit with its own
   issue queue entry and writeback port, f registers renamed through a second free list, and
   `fflags` accumulated at retire (so a squashed op's flags never reach the CSR).
8. **ISS (`model/iss/`).** Add `f[32]` (64-bit), `fcsr`, the FS field and the opcodes above,
   executing every arithmetic op through `fpu_model.fpu_exec` and decoding with
   `fpu_model.decode_fp`; then the lockstep co-sim compares f registers and `fcsr` too, and the
   riscv-tests `rv64uf`/`rv64ud` suites run on ISS and RTL.

## Consequences

- One rounder and one adder mean one place for rounding bugs, and the two mutants show the
  bench catches them. FMA is exact by construction (single rounding).
- Throughput is low: one op at a time, an 18-cycle multiply and a ~58-cycle double divide. That
  is acceptable for Linux bring-up and the area budget; `MUL_DIGIT_W` and a radix-4 divider are
  the knobs if FP performance matters later (a new ADR).
- The FPU is not yet reachable from software; FP instructions remain illegal until the
  integration steps above land with the privileged-mode work.
- SoftFloat is the trusted reference but is not vendored; regenerating the fixture needs a
  checkout at the pinned commit (the script warns if it differs). CI replays the fixture only.
- No timing or sky130 area number exists yet: the gate count above is a generic-cell estimate.
  The critical paths are expected in `PRE` (classify + 53-bit normalize) and `ADD`
  (165-bit align + add); both have a register on each side.

## Integration status (2026-12-15, branch `vx-priv`)

Steps 1-6 and 8 of the integration plan are implemented on the PRIV=1 hart (ADR 0018) behind
`vortex_core` parameter `FPU` (default 0; valid only with `PRIV = 1`); the cocotb configuration
`vortex_core_gc` is `PRIV = 1, FPU = 1`, i.e. RV64GC.

- RTL: `vortex_fpregfile`, `vortex_fpu_decode` (decode checked against
  `fpu_model.decode_fp` through the ISS in lockstep, including random OP-FP/FMADD words in
  the constrained-random programs), `fcsr`/`frm`/`fflags`, `mstatus.FS`/`SD` (reset Off; any
  f-register or fcsr write sets Dirty; no Clean tracking), `misa.F`/`D`, FLW/FLD/FSW/FSD and
  C.FLD/C.FSD/C.FLDSP/C.FSDSP through the integer load/store, MMU and fault path.
- `vortex_fpu`'s flops reset asynchronously, like the core around them (Verilator 5.054
  flags a mixed sync/async reset net otherwise); behaviour is unchanged and the bench is
  still bit-exact against the model and the SoftFloat fixture.
- The ISS (`model/iss/priv.py`, `fpu=True`) executes F/D through `fpu_model.fpu_exec`; the
  lockstep co-sim compares f-register write-backs (`dbg_wb_fp`) and `fflags` at every retire.
- Verification: `verif/priv/tests/fp.S` (FS rules, rounding-mode legality, NaN boxing,
  faults, interrupts around a divide, sstatus.FS from S); upstream `rv64uf`/`rv64ud` `-p` and
  `-v` in `verif/conformance/test_conformance_priv.py`; constrained-random FP in every static
  and dynamic rounding mode, FS toggling and decoder fuzz in `verif/crv/test_random_gc.py`.
- Not done: step 7 (the FPU on the out-of-order core). FP latency is as in the table above;
  the in-order hart waits for each op, so FP code runs at roughly 1/20 of integer throughput.
