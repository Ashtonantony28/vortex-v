# Known issues / cleanup backlog

Tracked honestly as we go (tiny-gpu audit discipline). None of these are
correctness failures — the full suite is green — but they're real and owned.

## M1
- **I1 (cosmetic):** the core logs `illegal/unsupported instruction 00000000 at
  pc=0x80000000` for the first cycle(s) at reset, before the combinational imem
  read resolves / while the TB is still presenting 0. All programs still retire
  correctly and signal tohost PASS. Fix at M1.1: gate the illegal-instr warning on
  a "fetch valid" condition, or hold the core in reset until imem is driven.
- **I2:** `vortex_pkg.sv` lives in `rtl/core/` but CLAUDE.md wants packages in
  `rtl/pkg/`. Relocate when the M0 folder-ownership constraint no longer applies.
- **I3 (scope, expected):** RV64I base only — no M (mul/div), C (compressed), CSRs,
  or traps/interrupts beyond the tohost halt. These are M1.1 / later milestones.
- **I4:** iverilog prints benign "sorry" notes (ignores `unique` case qualifier;
  always_comb sensitivity note). Verilator `--lint-only -Wall` is the real gate and
  is clean. Revisit if we drop iverilog.

## M3
- **I5 (BUG, FIXED in `fix-rqs-round-overflow`; found by the UVM verification thread):** the
  `rqs` rounding add in `rtl/core/vortex_xmlacc.sv` was 64 bits wide. With `rs1` near INT64_MAX,
  `rs1 + (1<<(sh-1))` wrapped negative before the shift, e.g. `rqs(INT64_MAX, sh=63)` returned -1
  instead of 1, and `sh=1` clamped LOW (-128) instead of HIGH (+127). Now computed in XLEN+1 bits.
  Regression coverage: directed cocotb test `xmlacc_rqs_round_overflow`, co-sim programs
  `rqs_edges` (INT64_MAX/MIN x 5 shifts) and `rqs_random` (64 seeded full-range values x every
  shift 0..63). Each fails on the old RTL and passes on the fix.

## M4
- **I6 (performance, by design for now):** the OoO core reuses the shared `vortex_muldiv` unit
  for both its multiplier and its divider (two instances; ADR 0006 "shared, never copied"). That
  unit takes a multiply in one cycle and returns it the next, so a multiply has 2-cycle latency
  and 1-per-2-cycles throughput, not the 1-cycle multiplier ADR 0006 item 5 describes. Results are
  correct; only overlap is lower. Fix with a pipelined multiplier when M5 widens issue.
- **I7 (performance, by design for M4):** commit is 1 per cycle and the in-order core already
  runs ALU ops at 1 per cycle, so OoO only wins where multi-cycle units overlap (`test_ooo.py`
  uses multiplies behind a divide). Wider commit (M5) and speculation (M6) are where IPC grows.
- **I8 (verification gap):** `dbg_ooo_completions` counts only single-cycle and multiplier
  completions; divider and load completions ahead of older work are not counted. It is a proof
  aid, not a performance counter.

## M5
- **I9 (performance, by design for M5):** on the constrained-random mix the two-wide core is only
  about 7% faster than one-wide (500-seed soak: 4.28 ms vs 4.58 ms simulated). Branches stop
  dispatch until they resolve and memory goes one access per cycle, so groups of two rarely form.
  Independent straight-line code reaches 2 per cycle. M6 (speculation) and M7 (LSQ) are the fix.
- **I10:** issue port 1 is ALU/branch only (ADR 0007 item 5), so two multiplies, two loads or two
  Xmlacc ops never issue in the same cycle.

## M6
- **I11 (performance, by design for M6):** one predicted branch in flight (ADR 0008). A loop with
  a second branch in its body waits at that branch for the first to resolve. JALR (calls and
  returns) still stall. Random code gains almost nothing (500-seed soak: 4.31 ms vs 4.28 ms
  simulated without speculation), because its branches are random by construction.
- **I12:** speculative loads read memory before older branches resolve. That is safe here,
  because the data memory has no side effects on reads. A future MMIO region with read side
  effects must hold its loads until they are non-speculative.

## M7
- **I13 (performance, by design for M7):** one load per cycle and one data-memory port, and a
  load that only partly overlaps an older store waits for that store to commit (ADR 0009).
  Loads stay in the memory queue until they commit, so `MEMQ_DEPTH` fills sooner than at M6.
- **I14 (verification gap):** the forwarding proof runs at XLEN=32 with 3 older stores (yosys
  SAT, since SymbiYosys is not installed). A one-off run at XLEN=64 with 4 stores passed in 22
  minutes, too slow for CI. The core uses up to 7 older stores; beyond the proven sizes it is
  covered by simulation only. ROB formal is not done.
- **I15:** the L1 data cache named in the M7 roadmap row is deferred until a memory model with
  latency exists (ADR 0009 item 6).

## M8
- **I16 (performance, by design for M8):** Xmlacc issues only on port 0, which it shares with
  loads, multiplies and divides. An int8 matrix-vector kernel reaches about 5.3 MACs/cycle, close
  to the in-order core's 5.2, because port 0 is the bottleneck. A second Xmlacc unit on port 1 is
  the fix (ADR 0010 follow-on). **Fixed by `XM_PORTS=2` (ADR 0013):** a second unit on port 1
  takes the kernel to about 7.6 MACs/cycle. `XM_PORTS` defaults to 1, so this still applies
  to a default build; the board configuration uses 2.
- **I17:** the pipelined Xmlacc stages (`XM_LATENCY` > 1) are output registers that rely on
  synthesis retiming. Whether that meets timing on the Arty A7 is unknown until M9.

## M9
- **I18 (fixed for the OoO core, ADR 0012):** the SoC RAM read combinationally (the M1
  interface), so on the FPGA it mapped to distributed RAM. `SYNC_MEM=1` gives `vortex_ooo_core`
  a next-pc fetch and a one-cycle load stage, and the Arty top now builds block RAM. The in-order
  core still needs combinational memory. Regression: `vortex_ooo_core_sync` in every suite, and
  `soc_ooo_sync` in `verif/soc`.
- **I19 (verification gap):** nothing has been synthesised yet. yosys 0.33 cannot parse the
  cores' `import pkg::*` headers, and Vivado is not available here. Utilisation, timing (the
  50 MHz target) and the pin constraints are unchecked until the first Vivado run.
- **I20:** the UART has no receiver, and device reads must have no side effects: with
  `SPEC_BRANCHES=1` a device load at the memory-queue head can still be on a wrong path.

## Zicsr and traps (ADR 0014)
- **I21:** machine mode only, and the only interrupts are the machine timer (ADR 0015) and one
  machine external interrupt line (ADR 0017): no software interrupts, no PLIC, and `wfi` is a
  no-op. Misaligned loads and stores trap
  instead of working (ADR 0016), so riscv-tests `ma_data` (which expects them to work) stays
  excluded.
- **I22 (verification gap):** `mcycle`/`cycle` reads are not checked against the ISS; the co-sim
  hands the ISS the RTL's value. A CSRRS/CSRRC that *writes* `mcycle` with a non-zero mask
  depends on that value too, so the random programs never generate one.
- **I23 (performance, by design):** every CSR access, `fence.i` and trap drains the out-of-order
  pipeline first (it issues only as the oldest instruction). Fine for occasional `rdcycle`; a
  loop that polls a CSR runs at in-order speed or worse.
- **I24 (simulator):** Icarus shares a function's argument storage between callers, so a package
  function called from `always_comb` in two instances of a module can make the two blocks
  retrigger each other forever (seen with `csr_legal` in the two decoders). Call such functions
  from a continuous assignment instead.

## Timer interrupt (ADR 0015)
- **I25 (performance, by design):** the out-of-order core takes an interrupt only once its ROB
  has drained, so the latency is up to one full drain (a divide and a full ROB).
- **I26 (verification gap):** the co-sim checks that each interrupt the RTL takes was enabled
  and that everything after it matches the ISS, but not that the RTL takes it as early as it
  could: an interrupt delayed (not lost) by some cycles passes. `mip` reads come from the RTL,
  like `mcycle`.

## Misaligned traps (ADR 0016)
- **I27 (performance, by design):** a misaligned load, store or jump waits until it is the
  oldest instruction and then flushes the whole out-of-order pipeline.

## Capture/compare timer (ADR 0017)
- **I28 (by design):** each capture channel holds one edge until it enters the FIFO (one per
  clock, lowest channel first), so a second edge on a channel in the next clock or two is
  dropped and counted in CAP_OVF. Engine inputs are thousands of clocks apart.
- **I29:** the Arty top has no pins for the unit yet (`cap_in` tied to 0). (Random external
  interrupts are now in the `verif/crv` co-sim: the harness re-raises `irq_ext` on its own after a
  delay the handler sets, so it collides with the timer and lands anywhere in the random code.)
- **I30 (by design):** timing offsets of the capture/compare timer: an output changes one clock
  after TIME reaches its tick (registered output), and a capture is stamped with TIME two clocks
  after the pin edge (synchroniser). Both are one 20 ns clock or two against a 1 µs tick.
- **I31 (missing feature):** pending compares can only be cancelled all at once (CMP_FLUSH); there
  is no per-slot or per-output cancel, and TIME cannot be written.

## PRIV=1 hart and F/D (ADR 0018, 0019)
- **I32 (performance, by design):** the PRIV=1 hart is in-order and CPI > 1: a 32-bit
  instruction straddling a word takes two fetch cycles, every TLB miss a hardware walk (one PTE
  per cycle, plus an A/D write-back), AMOs two cycles, the divider and every FPU op (other than
  loads/stores) their full latency (FMUL/FMA 18, FDIV.D 58 cycles) with the hart waiting.
  Performance belongs to the out-of-order core once privilege moves there (a later ADR).
- **I33 (performance, by design):** no ASIDs; every `sfence.vma` (whatever its rs1/rs2) and
  every `satp` write flushes both TLBs entirely. ITLB 4 / DTLB 8 entries, round-robin.
- **I34 (missing features):** no PMP (pmpcfg/pmpaddr read zero, `rv64mi-p-pmpaddr`
  excluded), no Sstc (S-mode timers go through M: the `boot.S` capstone forwards MTIP as
  STIP), no debug mode or triggers (tselect/tdata read zero), no Svnapot/Svpbmt/Svadu
  controls, no `mstatus.FS` Clean tracking (any FP write makes it Dirty). Misaligned loads and
  stores trap (ADR 0016; `rv64ui-*-ma_data` excluded) for M-mode firmware to emulate.
- **I35 (verification gap):** as I26, interrupt timing comes from the RTL: the co-sim checks
  that every interrupt the RTL takes was pending and enabled (the ISS then takes the
  highest-priority one, and later retires compare), not that it was taken at the earliest legal
  retire. Time-sensitive programs (cycle reads, timer
  deltas) are only exact in co-sim; on the ISS alone time is the step count (`issplat`).
- **I36 (verification gap):** the constrained-random RV64GC programs (`verif/crv/rvgen_gc.py`)
  run one hart against combinational memory with stall bursts; there is no multi-hart LR/SC or
  AMO contention, no self-modifying code beyond `fence.i` pulses, and the decoder fuzz never
  emits FP load/store encodings with random fields.
