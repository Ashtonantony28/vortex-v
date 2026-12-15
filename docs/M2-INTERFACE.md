# M2 memory interface: the PRIV=1 hart's stall contract (v1)

`vortex_core` with `PRIV = 1` (ADR 0018) keeps every port of
[M1-INTERFACE-v1.md](M1-INTERFACE-v1.md) and adds the ones below. With `PRIV = 0` the added
inputs are ignored and the added outputs are constant (`imem_req = 1`, `fencei = 0`,
`dbg_priv = 3`, `dbg_wb_fp = 0`, `dbg_fflags = 0`). The harness that enforces this contract
is `verif/core/harness.py::_mem_model_m2`.

## Ports added

| Port | Dir | Meaning |
|---|---|---|
| `imem_req` | out | the core uses `imem_rdata` this cycle (low during a page walk, on an ITLB miss or fetch page fault, in the interrupt-entry cycle and during `wfi` sleep) |
| `imem_err` | in | fetch access fault for `imem_addr` (valid with `imem_req` and `stall = 0`) |
| `dmem_err` | in | load/store/PTE access fault for the current data request (with `stall = 0`) |
| `stall` | in | hold: nothing architectural or microarchitectural changes this cycle |
| `fencei` | out | one-cycle pulse after a `fence.i` retires (I-cache invalidate) |
| `mtime` | in | 64-bit value of the `time` CSR |
| `irq_msip`, `irq_mtip`, `irq_meip`, `irq_seip` | in | level interrupt pins (mip.MSIP/MTIP/MEIP, SEIP OR'd with the software bit); `irq_timer`/`irq_ext` are OR'd into MTIP/MEIP |
| `dbg_priv` | out | current privilege (0 U, 1 S, 3 M) |
| `dbg_wb_fp`, `dbg_fflags` | out | FPU = 1: the reported write-back is to f[rd]; `fcsr.fflags` |

## Timing

Memory is combinational from the core's point of view: in a cycle with `stall = 0`,
`imem_rdata` must be the word at `imem_addr` and `dmem_rdata` the data at `dmem_addr`, and a
store (`dmem_req & dmem_we`) takes effect at the clock edge. `imem_addr` is always 4-byte
aligned; data requests are always naturally aligned (misaligned accesses trap before the
bus, ADR 0016). `dmem_wdata` carries the value in its low `1 << dmem_size` bytes (not shifted
into byte lanes). A cache or bus that cannot answer in time raises `stall`.

## The stall contract

1. While `stall` is high the hart does nothing: no retire, no register, CSR, TLB, walker or
   FPU-handshake change, no interrupt taken. `mcycle` still counts (it counts clock cycles).
2. **Fetch.** `imem_addr` and `imem_req` hold for the whole stall. The memory may present
   garbage on `imem_rdata` for any number of leading stall cycles (an I-cache miss).
3. **Data.** Once a data request is visible during a stall with a valid instruction word, it
   (`dmem_req`, `dmem_we`, `dmem_addr`, `dmem_size`, `dmem_wdata`) holds until the cycle
   `stall` drops. That cycle is the only one in which the access happens: a store is written,
   a load's `dmem_rdata` is used, `dmem_err` is sampled. `dmem_rdata` is ignored during a stall.
   (While the instruction word is still garbage the data outputs may be garbage too; the memory
   must not act on them.)
4. **No replay.** Each memory access an instruction makes happens exactly once: interrupts are
   taken only between instructions, never after an instruction has made a request that did
   not end it. Device reads with side effects, AMOs and page-table A/D write-backs are
   therefore never repeated or speculative.
5. **Faults.** `imem_err`/`dmem_err` raise instruction/load/store access faults (causes 1, 5,
   7; a PTE read during a walk faults as the access that caused the walk). A faulting store
   must not write.

## Checked by

- every PRIV=1 lockstep co-sim with stall injection (`stall=(seed, p, max_len)` in
  `cosim_lockstep`): `verif/priv/test_priv.py` (all directed tests with and without stalls),
  `verif/conformance/test_conformance_priv.py::test_rtl_stalled`, and odd seeds of
  `verif/crv/test_random_gc.py`; the harness asserts items 2 and 3 every cycle, and the
  lockstep comparison catches any violation of 1, 4 and 5.
