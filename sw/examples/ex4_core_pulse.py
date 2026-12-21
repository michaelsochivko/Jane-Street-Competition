"""Example 4: the core measures pulse widths with the hardware time stamp EVT and leaves the
results in its memory, where the host reads them while the program runs.
Run:  cd sw && python3 examples/ex4_core_pulse.py"""
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from kairos.sim import Sim
from kairos import devices as D

SOURCE = """
.equ INPIN, 16 + 7                      # ui_in[7] = pin 23
.equ COUNT, 0x700                       # number of pulses measured so far
.equ TABLE, 0x704                       # their widths in clocks
        li      gp, 1 << INPIN
        mv      EVMASK, gp              # only this pin wakes WAITCHG and updates EVT
        li      a1, 0
wait0:  mv      WAITCHG, gp             # wake when the pin is not high (make sure it is low first)
rise:   mv      WAITCHG, zero           # sleep until the pin is high
        mv      s0, EVT                 # time of the rising edge
        mv      WAITCHG, gp             # sleep until the pin is low again
        sub     a0, EVT, s0             # falling edge - rising edge, in 1/16 clocks
        srli    a0, a0, 4               # in clocks
        slli    t0, a1, 2
        sw      a0, TABLE(t0)
        addi    a1, a1, 1
        sw      a1, COUNT(zero)
        j       rise
"""

if __name__ == "__main__":
    sim = Sim(clock_hz=60e6)
    sim.drive(23, 0)
    sim.core_load(sim.assemble_rv(SOURCE))
    sim.k.core_start()
    sim.spawn(D.play(sim, 23, [(0, 500), (1, 17 * sim.cycle_ns), (0, 400), (1, 5 * sim.cycle_ns), (0, 700),
                               (1, 2 * sim.cycle_ns), (0, 300)]))
    sim.trace_on()
    sim.run_ns(3000)
    print(sim.trace_text(lane="core", last=12))
    n = sim.k.mem_read(0x700 // 4)[0]             # the host reads the memory while the core sleeps in a wait
    print("pulses:", n, "widths in clocks:", sim.k.mem_read(0x704 // 4, n))
    print("core:", {k: v for k, v in sim.core_state().items() if k in ("pc", "halted", "late", "waiting")},
          "memory errors:", sim.k.core_status()["mem_error"])
