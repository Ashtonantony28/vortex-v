"""The harness "platform" around the privileged ISS, without a simulator (ADR 0018).

harness.run_program gives the RTL a timer (MTIMECMP_ADDR, compared with the cycle
count), interrupt pins (EXTIRQ_ADDR) and a bus-error region. `run_iss` gives
model/iss/priv.py the same devices so a test image that uses them (interrupts, the
S-mode boot capstone, riscv-tests) can run on the ISS alone. Time is the ISS step
count (hart.mcycle), one instruction per "cycle": programs that only wait for an
interrupt behave the same, cycle-exact programs do not (those need the co-sim).
"""
from rvasm import (BUSERR_BASE, BUSERR_SIZE, CONSOLE_ADDR, EXTIRQ_ADDR, MASK64, MTIMECMP_ADDR, RESET_PC,
                   TOHOST_ADDR)

INST_WFI = 0x10500073
MTIP, MEIP, SEIP, MSIP = 1 << 7, 1 << 11, 1 << 9, 1 << 3


def bus_error(paddr):
    """The harness bus's access-fault region (shared by the RTL memory model and the ISS)."""
    return BUSERR_BASE <= paddr < BUSERR_BASE + BUSERR_SIZE


def make_hart(image=None, words=None, data=None, fpu=False, mem_size=1 << 20,
              tohost_addr=TOHOST_ADDR):
    """A PrivHart over a fresh memory holding `image` (bytes) or `words` at RESET_PC."""
    from model.iss.priv import PrivHart
    from model.iss.rv64i import Memory
    mem = Memory(base=RESET_PC, size=mem_size)
    if image is not None:
        mem.load_image(bytearray(image), base=RESET_PC)
    if words is not None:
        mem.load_words(words, base=RESET_PC)
    for addr, n, v in data or ():
        mem.store(addr, n, v)
    return PrivHart(mem=mem, reset_pc=RESET_PC, tohost_addr=tohost_addr, bus_error=bus_error,
                    fpu=fpu)


def run_iss(hart, max_steps):
    """Run `hart` with the harness devices until the tohost store or `max_steps`.
    Returns the same summary dict as Hart.run plus the console bytes in "console"."""
    mtimecmp, ext = MASK64, 0
    console = bytearray()
    steps = 0
    while not hart.halted and steps < max_steps:
        pins = (MTIP if hart.mcycle >= mtimecmp else 0) | (MEIP if ext & 3 else 0) \
            | (SEIP if ext & 4 else 0) | (MSIP if ext & 8 else 0)
        hart.pins = pins
        code = hart.pending_interrupt(pins)
        if code is not None:
            hart.take_interrupt(code)
        hart.read_override = None
        rec = hart.step()
        steps += 1
        mw = rec.get("mem_write")
        if mw is not None:
            if mw[0] == MTIMECMP_ADDR:
                mtimecmp = mw[2] & MASK64
            elif mw[0] == EXTIRQ_ADDR:
                ext = mw[2] & 0xF
            elif mw[0] == CONSOLE_ADDR:
                console.append(mw[2] & 0xFF)
        if rec.get("inst") == INST_WFI and "trap" not in rec \
                and not (hart.mip(pins) & hart.mie) and mtimecmp != MASK64:
            hart.mcycle = max(hart.mcycle, mtimecmp)      # sleep until the timer
    return {"steps": steps, "halted": hart.halted, "halt_code": hart.halt_code, "pc": hart.pc,
            "console": bytes(console)}
