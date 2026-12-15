"""cocotb run harness for Vortex-V cores: memory model, program runner, co-sim.

Any core with the docs/M1-INTERFACE-v1.md ports (vortex_core, and later
vortex_ooo_core) can be driven by these helpers.
"""
import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, Timer

from rvasm import CONSOLE_ADDR, EXTIRQ_ADDR, MASK64, MTIMECMP_ADDR, RESET_PC, TOHOST_ADDR

IRQ_MSIP_BIT, IRQ_MTIP_BIT, IRQ_SEIP_BIT, IRQ_MEIP_BIT = 3, 7, 9, 11


def _priv():
    """Is the toplevel a PRIV=1 build (ADR 0018)? Set by cores.build_and_test."""
    return os.environ.get("VORTEX_PRIV") == "1"


def _fpu():
    """Is the toplevel a PRIV=1 FPU=1 build (ADR 0019)?"""
    return os.environ.get("VORTEX_FPU") == "1"


from issplat import bus_error  # noqa: E402,F401  (the access-fault region, shared with the ISS)

# ===========================================================================
# Memory model + run harness
# ===========================================================================
def _safe_int(sig, default=None):
    try:
        return int(sig.value)
    except Exception:
        return default


def _rd_word(mem, addr):
    """Read a 32-bit little-endian instruction word."""
    return (mem.get(addr, 0) | (mem.get(addr + 1, 0) << 8)
            | (mem.get(addr + 2, 0) << 16) | (mem.get(addr + 3, 0) << 24))


def _rd_bytes(mem, addr, n):
    v = 0
    for i in range(n):
        v |= mem.get(addr + i, 0) << (8 * i)
    return v & MASK64


def _wr_bytes(mem, addr, n, data):
    for i in range(n):
        mem[addr + i] = (data >> (8 * i)) & 0xFF


def _load_program(words, base=RESET_PC, data=None):
    mem = {}
    addr = base
    for w in words:
        _wr_bytes(mem, addr, 4, w & 0xFFFF_FFFF)
        addr += 4
    # `data` seeds the data region: list of (addr, nbytes, value) tuples.
    if data:
        for a, n, v in data:
            _wr_bytes(mem, a, n, v & MASK64)
    return mem


def _check_bus(dut, iaddr, daddr=None, nbytes=1):
    """Bus-level property (ADR 0016): the cores never fetch from a pc that is not
    4-byte aligned, and never put a misaligned load/store on the data port (it
    traps instead)."""
    assert iaddr % 4 == 0, f"fetch from misaligned pc {iaddr:#x}"
    if daddr is not None:
        assert daddr % nbytes == 0, f"misaligned {nbytes}-byte data access at {daddr:#x}"


def _mmio_store(state, addr, data):
    """Side effects of a store: tohost ends the run, MTIMECMP sets the timer, a store to
    CONSOLE_ADDR appends its low byte to state["console"]."""
    if addr == state.get("tohost_addr", TOHOST_ADDR):
        state["tohost"] = data & MASK64
        state["halt"] = True
    elif addr == MTIMECMP_ADDR:
        state["mtimecmp"] = data & MASK64
    elif addr == CONSOLE_ADDR:
        state["console"].append(data & 0xFF)
    elif addr == EXTIRQ_ADDR:
        # bit 0 = the level now; bits 63:8 = n > 0 raises it again n cycles later,
        # like a device that interrupts on its own (the random programs use this)
        state["ext"] = data & 1
        state["pins"] = (data >> 1) & 7          # PRIV=1: meip, seip, msip
        delay = (data & MASK64) >> 8
        state["ext_at"] = state["cycles"] + delay if delay else None


async def _mem_model(dut, mem, state):
    """Serve imem combinationally and handle the dmem port each cycle."""
    if os.environ.get("VORTEX_SYNC_MEM") == "1":
        await _mem_model_sync(dut, mem, state)
        return
    if _priv():
        await _mem_model_m2(dut, mem, state)
        return
    dual_fetch = hasattr(dut, "imem_addr1")
    while not state["stop"]:
        await Timer(1, units="ns")                 # let pc / comb settle
        iaddr = _safe_int(dut.imem_addr, RESET_PC)
        if _safe_int(dut.rst_n, 0) == 1:
            _check_bus(dut, iaddr)
        dut.imem_rdata.value = _rd_word(mem, iaddr)
        if dual_fetch:                             # M1-INTERFACE v1.1 second fetch port
            dut.imem_rdata1.value = _rd_word(mem, _safe_int(dut.imem_addr1, RESET_PC + 4))
        await Timer(1, units="ns")                 # let decode -> dmem_addr settle
        if _safe_int(dut.rst_n, 0) == 1 and _safe_int(dut.dmem_req, 0) == 1:
            daddr = _safe_int(dut.dmem_addr, 0)
            size = _safe_int(dut.dmem_size, 0)
            nbytes = 1 << size
            _check_bus(dut, 0, daddr, nbytes)
            if _safe_int(dut.dmem_we, 0) == 1:
                data = _safe_int(dut.dmem_wdata, 0)
                _wr_bytes(mem, daddr, nbytes, data)
                _mmio_store(state, daddr, data)
            else:
                dut.dmem_rdata.value = _rd_bytes(mem, daddr, nbytes)
        await RisingEdge(dut.clk)


def _dmem_snapshot(dut):
    req = _safe_int(dut.dmem_req, 0)
    if not req:
        return (0,)
    we = _safe_int(dut.dmem_we, 0)
    return (1, we, _safe_int(dut.dmem_addr, 0), _safe_int(dut.dmem_size, 0),
            _safe_int(dut.dmem_wdata, 0) if we else None)


async def _mem_model_m2(dut, mem, state):
    """Combinational memory with the M2 contract (docs/M2-INTERFACE.md, ADR 0018).

    Accesses in the bus-error region answer imem_err / dmem_err (no write happens).
    With state["stall_cfg"] = (seed, probability, max_len), random stall bursts of
    1..max_len cycles start in any cycle. During a burst the instruction word is
    garbage for a random number of leading cycles (an I-cache miss), then valid; the
    data read data is garbage throughout; nothing is written. The harness checks the
    contract: imem_addr/imem_req hold for the whole burst, and the data request,
    once present with a valid instruction word, holds until the cycle stall drops,
    which is the only cycle the access takes effect.
    """
    cfg = state.get("stall_cfg")
    rng = random.Random(cfg[0]) if cfg else None
    left = 0                 # stall cycles left in the current burst
    garbage_i = 0            # leading cycles of the burst with a garbage instruction word
    in_burst = False
    snap_i = snap_d = None
    while not state["stop"]:
        await Timer(1, units="ns")
        live = _safe_int(dut.rst_n, 0) == 1
        iaddr = _safe_int(dut.imem_addr, RESET_PC)
        ireq = _safe_int(dut.imem_req, 1)
        if live:
            _check_bus(dut, iaddr)
        if live and rng is not None and not in_burst and rng.random() < cfg[1]:
            left = rng.randint(1, cfg[2])
            garbage_i = rng.randint(0, left)
            in_burst = True
            snap_i, snap_d = (iaddr, ireq), None
            state["stall_cycles"] = state.get("stall_cycles", 0) + left
        stalling = in_burst and left > 0
        if in_burst:
            if snap_i[1]:
                assert (iaddr, ireq) == snap_i, \
                    f"imem request changed during a stall: {snap_i} -> {(iaddr, ireq)}"
            else:
                snap_i = (iaddr, ireq)
        word_ok = not (stalling and garbage_i > 0)
        dut.imem_rdata.value = _rd_word(mem, iaddr) if word_ok else rng.getrandbits(32)
        dut.imem_err.value = int(bool(live and ireq and not stalling and bus_error(iaddr)))
        dut.stall.value = int(stalling)
        await Timer(1, units="ns")
        dsnap = _dmem_snapshot(dut)
        if in_burst and word_ok:
            if snap_d is None or not snap_d[0]:
                snap_d = dsnap
            else:
                assert dsnap == snap_d, f"dmem request changed during a stall: {snap_d} -> {dsnap}"
        dut.dmem_err.value = 0
        if stalling:
            dut.dmem_rdata.value = rng.getrandbits(64)
            left -= 1
            garbage_i = max(0, garbage_i - 1)
        else:
            in_burst = False
            if live and dsnap[0]:
                _, we, daddr, size, data = dsnap
                nbytes = 1 << size
                _check_bus(dut, 0, daddr, nbytes)
                if bus_error(daddr):
                    dut.dmem_err.value = 1
                    dut.dmem_rdata.value = 0
                elif we:
                    _wr_bytes(mem, daddr, nbytes, data)
                    _mmio_store(state, daddr, data)
                else:
                    dut.dmem_rdata.value = _rd_bytes(mem, daddr, nbytes)
        await RisingEdge(dut.clk)


async def _mem_model_sync(dut, mem, state):
    """Block-RAM-style memory (ADR 0012): every read returns one cycle after its
    address. The address and request are sampled just after the falling edge,
    once the core's combinational outputs have settled; the data is driven just
    after the next rising edge. Writes take effect at the sample point. In reset
    the core fetches RESET_PC, so that word is on the bus when reset is released."""
    dual_fetch = hasattr(dut, "imem_addr1")
    dut.imem_rdata.value = _rd_word(mem, RESET_PC)
    if dual_fetch:
        dut.imem_rdata1.value = _rd_word(mem, RESET_PC + 4)
    while not state["stop"]:
        await FallingEdge(dut.clk)
        await Timer(1, units="ns")
        iaddr = _safe_int(dut.imem_addr, RESET_PC)
        if _safe_int(dut.rst_n, 0) == 1:
            _check_bus(dut, iaddr)
        cur = {"i0": _rd_word(mem, iaddr)}
        if dual_fetch:
            cur["i1"] = _rd_word(mem, _safe_int(dut.imem_addr1, RESET_PC + 4))
        if _safe_int(dut.rst_n, 0) == 1 and _safe_int(dut.dmem_req, 0) == 1:
            daddr = _safe_int(dut.dmem_addr, 0)
            nbytes = 1 << _safe_int(dut.dmem_size, 0)
            _check_bus(dut, 0, daddr, nbytes)
            if _safe_int(dut.dmem_we, 0) == 1:
                data = _safe_int(dut.dmem_wdata, 0)
                _wr_bytes(mem, daddr, nbytes, data)
                _mmio_store(state, daddr, data)
            else:
                cur["d"] = _rd_bytes(mem, daddr, nbytes)
        nxt = cur
        await RisingEdge(dut.clk)
        await Timer(1, units="ns")
        dut.imem_rdata.value = nxt["i0"]
        if dual_fetch:
            dut.imem_rdata1.value = nxt["i1"]
        if "d" in nxt:
            dut.dmem_rdata.value = nxt["d"]


async def run_program(dut, words, max_cycles=2000, debug=False, data=None, stall=None,
                      tohost_addr=TOHOST_ADDR):
    """Reset, load `words` at RESET_PC, run until tohost halt. Returns (retires, mem, state).

    `data` optionally seeds the data region: list of (addr, nbytes, value).
    state["mlstat_sat"] holds the final Xmlacc SAT sticky (dbg_mlstat_sat).
    state["cycles"] counts clock cycles from reset release to the end of the run.

    Timer interrupt (ADR 0015): the harness models MTIMECMP at MTIMECMP_ADDR
    (all ones after reset, so no interrupt unless a program writes it) and drives
    irq_timer high, registered like the SoC, while the cycle count >= it. Each
    External interrupt (ADR 0017): irq_ext follows bit 0 of the last store to
    EXTIRQ_ADDR, registered the same way; a store with bits 63:8 = n > 0 also
    raises it again n cycles later.
    dbg_irq pulse is recorded in state["irqs"] as (the number of instructions
    retired before it, the mip levels the core saw), so a co-sim can take the same
    interrupt in the ISS at the same point.

    A fresh clock is started per call: cocotb cleans up scheduled coroutines
    between tests, so a shared clock would stop after the first test.

    PRIV=1 builds (ADR 0018): mtime follows the cycle count; the timer drives
    irq_mtip (irq_timer stays 0), bits 1-3 of the last EXTIRQ_ADDR store drive
    irq_meip, irq_seip and irq_msip, and state["irqs"] records the mip pin bits.
    `stall=(seed, probability, max_len)` injects random stall bursts (_mem_model_m2).
    state["fencei"] counts fencei pulses.

    `tohost_addr`: an image whose tohost is not at the core's TOHOST_ADDR parameter
    (riscv-tests with a large .text.init). The core does not halt on that store, so
    the run ends with the retire of the store itself.
    """
    clk_task = cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    mem = _load_program(words, data=data)
    state = {"halt": False, "tohost": None, "stop": False, "mlstat_sat": 0, "cycles": 0,
             "mtimecmp": MASK64, "ext": 0, "ext_at": None, "irqs": [], "pins": 0,
             "stall_cfg": stall, "fencei": 0, "stall_cycles": 0, "tohost_addr": tohost_addr,
             "console": bytearray()}
    has_irq = hasattr(dut, "irq_timer")
    has_m2 = hasattr(dut, "stall")              # docs/M2-INTERFACE.md ports
    priv = _priv()
    fpu = _fpu()
    assert stall is None or priv, "stall injection needs a PRIV=1 build"

    # Assert reset and initialise memory inputs
    dut.rst_n.value = 0
    dut.imem_rdata.value = 0
    dut.dmem_rdata.value = 0
    if has_irq:
        dut.irq_timer.value = 0
        dut.irq_ext.value = 0
    if has_m2:
        for sig in ("stall", "imem_err", "dmem_err", "mtime", "irq_msip", "irq_mtip",
                    "irq_meip", "irq_seip"):
            getattr(dut, sig).value = 0
    levels = (0, 0)                                  # (timer, ext) driven for this edge
    pin_mip = 0                                      # PRIV=1: mip pin bits for this edge
    two_slots = hasattr(dut, "dbg1_retire_valid")    # M1-INTERFACE v1.1 second retire slot
    if two_slots:
        dut.imem_rdata1.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)                  # reset branch sets pc <- RESET_PC

    mem_task = cocotb.start_soon(_mem_model(dut, mem, state))
    await RisingEdge(dut.clk)                       # mem serves inst0 while still in reset
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1                             # release reset

    retires = []
    for cyc in range(max_cycles):
        await RisingEdge(dut.clk)
        await Timer(1, units="ns")
        state["cycles"] = cyc + 1
        if has_irq:
            if _safe_int(dut.dbg_irq, 0) == 1:     # taken before this cycle's retires
                mip = pin_mip if priv else (levels[0] << 7) | (levels[1] << 11)
                state["irqs"].append((len(retires), mip))
                if debug:
                    dut._log.info("interrupt taken after %d retires", len(retires))
            if state["ext_at"] is not None and cyc >= state["ext_at"]:
                state["ext"], state["ext_at"] = 1, None
            # The levels for the next edge: the SoC registers cycle >= mtimecmp.
            levels = (int(cyc >= state["mtimecmp"]), state["ext"])
            if priv:
                pins = state["pins"]
                pin_mip = (levels[0] << IRQ_MTIP_BIT) | ((levels[1] | (pins & 1)) << IRQ_MEIP_BIT) \
                    | (((pins >> 1) & 1) << IRQ_SEIP_BIT) | (((pins >> 2) & 1) << IRQ_MSIP_BIT)
                dut.irq_mtip.value = levels[0]
                dut.irq_ext.value = levels[1]
                dut.irq_meip.value = pins & 1
                dut.irq_seip.value = (pins >> 1) & 1
                dut.irq_msip.value = (pins >> 2) & 1
                dut.mtime.value = cyc
            else:
                dut.irq_timer.value = levels[0]
                dut.irq_ext.value = levels[1]
        if has_m2:
            state["fencei"] += _safe_int(dut.fencei, 0)
        rv = _safe_int(dut.dbg_retire_valid, 0)
        if rv == 1:
            retires.append({
                "pc":   _safe_int(dut.dbg_retire_pc, 0) & MASK64,
                "wbv":  _safe_int(dut.dbg_wb_valid, 0),
                "rd":   _safe_int(dut.dbg_wb_rd, 0),
                "data": _safe_int(dut.dbg_wb_data, 0) & MASK64,
            })
            if fpu:                                 # ADR 0019: f-register writes, fflags
                retires[-1]["fp"] = _safe_int(dut.dbg_wb_fp, 0)
                retires[-1]["fflags"] = _safe_int(dut.dbg_fflags, 0)
        rv1 = _safe_int(dut.dbg1_retire_valid, 0) if two_slots else 0
        if rv1 == 1:                                # slot 1 is younger than slot 0
            assert rv == 1, "dbg1_retire_valid without dbg_retire_valid"
            retires.append({
                "pc":   _safe_int(dut.dbg1_retire_pc, 0) & MASK64,
                "wbv":  _safe_int(dut.dbg1_wb_valid, 0),
                "rd":   _safe_int(dut.dbg1_wb_rd, 0),
                "data": _safe_int(dut.dbg1_wb_data, 0) & MASK64,
            })
        if debug and rv == 1:
            for r in retires[-(1 + rv1):]:
                dut._log.info("retire pc=%016x wbv=%d rd=%d data=%016x",
                              r["pc"], r["wbv"], r["rd"], r["data"])
        state["mlstat_sat"] = _safe_int(dut.dbg_mlstat_sat, 0)
        if state["halt"] and len(retires) > 0 and (rv == 0 or tohost_addr != TOHOST_ADDR):
            break

    state["stop"] = True
    mem_task.kill()
    clk_task.kill()
    return retires, mem, state


def final_regs(retires):
    """Replay the dbg retire stream into a 32-entry architectural register model."""
    regs = [0] * 32
    for r in retires:
        if r["wbv"] and r["rd"] != 0:
            regs[r["rd"]] = r["data"]
    return regs


def sext(val, bits):
    val &= (1 << bits) - 1
    if val & (1 << (bits - 1)):
        val -= (1 << bits)
    return val


# ===========================================================================
# Lockstep co-simulation against the golden ISS
# ===========================================================================
def _iss_module():
    """Import model/iss/rv64i.py from the repo root (a hard dependency)."""
    import sys
    from pathlib import Path
    root = str(Path(__file__).resolve().parents[2])
    if root not in sys.path:
        sys.path.insert(0, root)
    from model.iss import rv64i
    return rv64i


def _iss_take_irq(iss, name, i, mip):
    """Take the RTL's interrupt in the ISS. With the levels the core saw, the ISS
    must find one enabled (mstatus.MIE and mie); it takes the highest-priority
    one, so the RTL's mcause is checked by every later read of it."""
    code = iss.pending_interrupt(mip)
    assert code is not None, \
        f"{name}[{i}]: RTL took an interrupt the ISS finds disabled (mip={mip:#x}, " \
        f"mie={iss.mie:#x}, mstatus={iss.mstatus:#x})"
    iss.take_interrupt(code)


async def cosim_lockstep(dut, name, words, data=None, max_cycles=2000, mem_check=None,
                         stall=None, iss_mem_size=1 << 20, tohost_addr=TOHOST_ADDR):
    """Run `words` on the RTL and compare every retired instruction with the ISS.

    Each RTL retire is matched by one ISS step on (pc, writeback-valid, rd, value).
    The run must end with a tohost PASS on both, with the same mlstat.SAT. If `mem_check=(base, nbytes)` is
    given, that memory region must also match byte-for-byte at the end, so wrong
    stores are caught even if nothing reads them back. A list of such regions is
    also accepted.

    Returns (retires, state, iss) for callers that want extra checks.

    PRIV=1 builds are checked against the privileged ISS (model/iss/priv.py, ADR 0018),
    which shares the harness's bus-error region; `stall` is passed to run_program.
    """
    iss_mod = _iss_module()
    mem_iss = iss_mod.Memory(base=RESET_PC, size=iss_mem_size)
    mem_iss.load_words(words, base=RESET_PC)
    if data:
        for addr, nbytes, val in data:
            mem_iss.store(addr, nbytes, val)
    if _priv():
        from model.iss.priv import PrivHart
        iss = PrivHart(mem=mem_iss, reset_pc=RESET_PC, tohost_addr=tohost_addr,
                       bus_error=bus_error, fpu=_fpu())
    else:
        iss = iss_mod.Hart(mem=mem_iss, reset_pc=RESET_PC, tohost_addr=TOHOST_ADDR, traps=True)

    retires, mem_rtl, state = await run_program(dut, words, max_cycles=max_cycles, data=data,
                                                stall=stall, tohost_addr=tohost_addr)

    irqs = list(state["irqs"])
    for i, rtl_rec in enumerate(retires):
        while irqs and irqs[0][0] == i:
            _iss_take_irq(iss, name, i, irqs.pop(0)[1])
        assert not iss.halted, \
            f"{name}[{i}]: RTL retired pc={rtl_rec['pc']:#x} after the tohost store"
        # mcycle/cycle/mip reads are taken from the RTL; the ISS cannot predict
        # them (ADR 0014/0015). Only an instruction that reads them uses it.
        iss.read_override = rtl_rec["data"]
        rec = iss.step()
        iss_pc = rec["pc"] & MASK64
        iss_rd = rec.get("rd")
        iss_fp = bool(rec.get("rd_fp"))              # the write-back is to f[rd] (ADR 0019)
        iss_wb = (iss_rd is not None) and (iss_rd != 0 or iss_fp)
        iss_val = (rec.get("rd_val", 0) or 0) & MASK64
        assert rtl_rec["pc"] == iss_pc, \
            f"{name}[{i}] pc RTL={rtl_rec['pc']:#x} ISS={iss_pc:#x}"
        assert bool(rtl_rec["wbv"]) == iss_wb, \
            f"{name}[{i}] pc={iss_pc:#x} wb-valid RTL={rtl_rec['wbv']} ISS={iss_wb}"
        if "fp" in rtl_rec:
            assert bool(rtl_rec["fp"]) == iss_fp, \
                f"{name}[{i}] pc={iss_pc:#x} f-register write RTL={rtl_rec['fp']} ISS={iss_fp}"
            assert rtl_rec["fflags"] == iss.fcsr & 0x1F, \
                f"{name}[{i}] pc={iss_pc:#x} fflags RTL={rtl_rec['fflags']:#x} " \
                f"ISS={iss.fcsr & 0x1F:#x}"
        if iss_wb:
            assert rtl_rec["rd"] == iss_rd, \
                f"{name}[{i}] pc={iss_pc:#x} rd RTL=x{rtl_rec['rd']} ISS=x{iss_rd}"
            assert rtl_rec["data"] == iss_val, \
                f"{name}[{i}] pc={iss_pc:#x} x{iss_rd} RTL={rtl_rec['data']:#x} ISS={iss_val:#x}"
    # Checked after the walk, so a divergence is reported where it starts.
    assert state["tohost"] == 1, \
        f"{name}: RTL tohost={state['tohost']} (expected PASS=1); last retired pcs " \
        f"{[hex(r['pc']) for r in retires[-12:]]}"
    assert not irqs, f"{name}: interrupt taken after the last retire"
    assert iss.halted, f"{name}: ISS did not reach the tohost store after {len(retires)} retires"
    assert iss.halt_code == (True, 0), f"{name}: ISS halt_code={iss.halt_code}"
    assert bool(state["mlstat_sat"]) == bool(iss.mlstat & 1), \
        f"{name}: mlstat.SAT RTL={state['mlstat_sat']} ISS={iss.mlstat & 1}"

    if mem_check is not None:
        regions = [mem_check] if isinstance(mem_check, tuple) else list(mem_check)
        for base, nbytes in regions:
            for off in range(nbytes):
                a = base + off
                r = mem_rtl.get(a, 0)
                s = mem_iss.load(a, 1) & 0xFF
                assert r == s, f"{name}: memory @{a:#x} RTL={r:#04x} ISS={s:#04x}"
    return retires, state, iss
