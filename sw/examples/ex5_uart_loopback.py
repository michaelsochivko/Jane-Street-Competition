"""Example 5: lanes and core working together without the host.
Lane 1 transmits UART (Raspberry Pi's uart_tx.pio), lane 0 receives it (uart_rx.pio) over a wire
from uo4 to ui3, and the core is their host (programs/rv/pump.s): it feeds the transmitter from
its memory and stores what the receiver delivers. The external host only loads and looks.
Run:  cd sw && python3 examples/ex5_uart_loopback.py"""
import copy
import os
import sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from kairos.sim import Sim


def cfg(p, **kw):
    p = copy.deepcopy(p)
    p.config.update(kw)
    return p


if __name__ == "__main__":
    sim = Sim(clock_hz=60e6, host_timing="fast")
    pico = {}
    for f in ("uart_tx.pio", "uart_rx.pio"):
        pico.update(sim.assemble(open(os.path.join(HERE, "..", "programs", "pico", f)).read()))
    div = dict(clkdiv_int=7, clkdiv_frac=128, ddr=1)               # 60 MHz / (8 ticks * 1 Mbaud) = 7.5
    sim.load(cfg(pico["uart_tx"], out_base=12, out_count=1, side_base=12, out_right=1, **div), lane=1)
    sim.load(cfg(pico["uart_rx"], in_base=19, jmp_pin=19, in_right=1, **div), lane=0)
    msg = b"Hello, lanes!"
    pump = sim.assemble_rv(open(os.path.join(HERE, "..", "programs", "rv", "pump.s")).read(),
                           TXL=1, RXL=0, NTX=len(msg), NRX=len(msg))
    sim.core_load(pump)
    sim.k.mem_write(0x700 // 4, list(msg))                        # one character per word

    def wire(sim):                                                # uo4 (pin 12) -> ui3 (pin 19)
        while True:
            sim.drive(19, sim.pin(12))
            yield 0.5
    sim.drive(19, 1)
    sim.k.start(1)                                                # the transmitter first: line goes high
    sim.run(100)
    sim.spawn(wire(sim))
    sim.trace_on()
    sim.k.start([0, 2])                                           # the receiver and the core
    sim.run_until(lambda: sim.chip.irq & 0x80, 200000)            # pump.s sets IRQ flag 7 when done
    print(sim.trace_text(lane="core", last=14))
    print("received:", bytes(w >> 24 for w in sim.mem(0x780, len(msg))))
    print("clocks between waits of the core:\n" + sim.profile_report())
