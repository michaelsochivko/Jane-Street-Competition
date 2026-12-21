"""Example 1: write a UART transmitter, assemble it, run it on the model with a
trace, and decode what came out.   Run:  cd sw && python3 examples/ex1_uart_tx.py"""
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from kairos.sim import Sim
from kairos import devices as D

SOURCE = """
.program my_uart_tx
.side_set 1 opt              ; one side-set pin, used only where "side" is written
.pins out=uo4,1 side=uo4     ; OUT and side-set both drive uo4 (pin 12)
.shift out=right             ; least significant bit first
.clkdiv 65.104               ; 60 MHz / (8 ticks per bit * 115200 baud)
.wrap_target
    pull       side 1 [7]    ; wait for a byte with the line idle (high); this is also the stop bit
    set x, 7   side 0 [7]    ; start bit, 8 ticks
bitloop:
    out pins, 1              ; one data bit ...
    jmp x-- bitloop   [6]    ; ... 8 ticks each
.wrap
"""

sim = Sim(clock_hz=60e6)
prog = sim.assemble(SOURCE)["my_uart_tx"]
sim.load(prog, lane=0)                 # program store of lane 0, lane configured from the directives
for byte in b"Hi!":
    sim.k.put(0, byte)                 # TX FIFO (4 words deep)
sim.trace_on()
sim.k.start(0)
sim.run_ns(3 * 10 * 8681 + 20000)      # three characters
print(sim.trace_text(last=12))
data, framing_errors = D.uart_decode(sim, pin=12, baud=115200)
print("decoded:", data, "framing errors:", framing_errors)
assert data == b"Hi!"
sim.write_vcd("ex1_uart_tx.vcd")
