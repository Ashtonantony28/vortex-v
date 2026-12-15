# 0018. The PRIV=1 hart: M/S/U, Sv39, A and C on the in-order core, with a stall contract

- **Status:** Proposed (to be Accepted when branch `vx-priv` merges)
- **Date:** 2026-12-15

## Context

Hart 0 of the CX-1 computer must boot a standard RISC-V operating system (OpenSBI + Linux, or
the project's own kernel). That needs, beyond the M1 machine-mode RV64IM + Xmlacc core
(ADR 0014-0017): supervisor and user modes, trap delegation, Sv39 virtual memory with hardware
A/D updates, the A extension (LR/SC, AMOs), the C extension (Linux user space is RV64GC), and a
memory interface that caches and a real bus can stall and fault. F and D follow in ADR 0019.

Options weighed:

- **Add privilege to the out-of-order core (M4-M8).** Precise traps on a speculative core,
  speculative page walks and A/D updates, and AMOs in the LSQ are each a project. CLAUDE.md
  directive 3 (and ADR 0005) puts correctness on the simple machine first.
- **Extend `vortex_core` (in-order) in place.** Every M1 suite and the board configuration
  depend on its exact behaviour and interface; churning it risks all of them.
- **A second in-order build behind a parameter.** `vortex_core` keeps its interface and gains
  `PRIV`; `PRIV = 0` instantiates the M1 core unchanged, `PRIV = 1` a new hart. Costs one more
  core file and a superset port list.

## Decision

We will add `PRIV` (default 0) to `vortex_core`.

1. **Builds.** `PRIV = 0` instantiates `vortex_core_m` (the M1 core, moved verbatim): every
   existing configuration is bit-for-bit what it was; the new ports are ignored or tied off
   (`imem_req = 1`, `fencei = 0`, `dbg_priv = M`). `PRIV = 1` instantiates `vortex_core_priv`.
   `FPU = 1` (ADR 0019) is valid only with `PRIV = 1`.
2. **ISA.** RV64IMAC + Zicsr + Zifencei + Xmlacc, privileged spec 1.12: M, S and U modes;
   `medeleg`/`mideleg`; direct and vectored `mtvec`/`stvec`; `mstatus` MPRV, SUM, MXR, TVM, TW,
   TSR; `satp` Bare or Sv39 (ASID read-only zero); counters with `mcounteren`/`scounteren`;
   `time` from the `mtime` input. Read-zero/write-ignored: `menvcfg`, `senvcfg`,
   `mcountinhibit`, hpm counters and events, `pmpcfg*`/`pmpaddr*` (no PMP), `tselect`/
   `tdata1-3` (no triggers). Misaligned loads/stores trap (ADR 0016) for M-mode emulation.
3. **Microarchitecture.** Single-cycle in-order datapath like M1; extra cycles only for a
   32-bit instruction straddling a word (two fetches, each translated), TLB misses (a hardware
   walker reading one PTE per cycle over the data port, then writing A/D back), stores to a
   page whose cached D = 0 (re-walk), AMOs (read cycle, then write cycle) and the divider.
   ITLB and DTLB are small fully-associative TLBs (`ITLB_ENTRIES = 4`, `DTLB_ENTRIES = 8`,
   round-robin) holding 4 KiB, 2 MiB and 1 GiB entries; every `sfence.vma` and every `satp`
   write flushes both entirely.
4. **Interrupts only between instructions.** Once an instruction has made a memory request
   that did not end it, it completes; so A/D updates are never speculative, a device read is
   never repeated, and AMOs are atomic. `wfi` sleeps until an enabled interrupt is pending.
5. **The M2 memory contract** (`docs/M2-INTERFACE.md`): `stall` holds the whole hart for a
   cycle with the request outputs stable; `imem_err`/`dmem_err` are access faults; `imem_req`
   says the core uses this cycle's fetch word; `fencei` pulses after a `fence.i` retires so an
   I-cache can invalidate.
6. **Golden model.** `model/iss/priv.py` (`PrivHart`) implements the same architecture and is
   the authority: every PRIV=1 RTL run is a lockstep co-sim against it (each retire: pc, x or
   f write-back, fflags, privilege; final memory regions including page tables), with and
   without random stall bursts.

## Consequences

- Verification (all lockstep with the ISS, `pytest verif/ -q`): directed tests in
  `verif/priv/tests/` (delegation and CSR rules, paging and A/D, interrupts, A, C, access
  faults, F/D, and the `boot.S` capstone: M boots, builds Sv39 tables, S takes timer
  interrupts forwarded by M, U makes system calls, console output checked); upstream
  riscv-tests `-p` and `-v` (`verif/conformance/test_conformance_priv.py`, exclusions listed
  with reasons); constrained-random RV64GC programs across M/S/U with faults, interrupts,
  stalls and FP in every rounding mode (`verif/crv/test_random_gc.py`).
- CPI is above 1 wherever the cycles above apply; the in-order hart is a correctness
  baseline, not the fast path. Moving privilege to the OoO core is a later ADR.
- Global TLB flush on any `sfence.vma` and no ASIDs: correct, but a context switch costs a full
  refill. No PMP, no Sstc (`stimecmp`): S-mode timers go through M (SBI `set_timer`), as
  `boot.S` shows. No debug mode or triggers. No Svnapot/Svpbmt.
- The harness memory is combinational; real latency comes only through `stall`. Caches and the
  SoC bus must honour the contract in `docs/M2-INTERFACE.md`.
