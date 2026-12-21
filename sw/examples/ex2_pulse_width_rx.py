"""Example 2: a protocol the chip was not designed for, in 10 instructions.
Bits arrive as high pulses on ui6 (pin 22): 1 us = "0", 3 us = "1", with 2 us
low gaps. The receiver uses a WAIT with a timeout as a branch: if the pulse
ends within 2 us it was a 0, otherwise the timeout vector records a 1.
Run:  cd sw && python3 examples/ex2_pulse_width_rx.py"""
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from kairos.sim import Sim
from kairos import devices as D

SOURCE = """
.program pulse_rx
.pins in=ui6                    ; IN pin 0 = ui6
.clkdiv 6                       ; lane tick = 0.1 us at 60 MHz
.shift in=left autopush=8       ; first bit ends up as the MSB of the byte
.timeout ticks=20 vector=long   ; 2 us
.wrap_target
    set x, 1                    ; (a constant 1 to shift in)
    wait 1 pin 0                ; pulse starts
    wait 0 pin 0 timeout        ; pulse ends within 2 us ...
    in null, 1                  ; ... a 0
    jmp next
long:
    in x, 1                     ; timed out: a 1
    wait 0 pin 0                ; wait for the long pulse to end
next:
    nop
.wrap
"""

sim = Sim()
prog = sim.assemble(SOURCE)["pulse_rx"]
sim.drive(22, 0)
sim.load(prog, 1)                       # any lane will do: lane 1
sim.k.start(1)
message = b"\x5A\xC3"
steps = []
for byte in message:
    for i in range(7, -1, -1):
        steps += [(1, 3000 if byte >> i & 1 else 1000), (0, 2000)]
sim.trace_on()
sim.spawn(D.play(sim, 22, steps))
sim.run_ns(sum(d for _, d in steps) + 5000)
words = sim.rx_words(1)
print(sim.trace_text(lane=1, last=8))
print("received:", [hex(w) for w in words])
assert bytes(w & 0xFF for w in words) == message
