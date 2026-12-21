"""Example 8: drive the chip from a host of your own, without the test folder.

A host needs only two things: the list of register writes that sets the chip up,
and the SPI framing of section 15.3 of docs/ARCHITECTURE.md.

1. `kairos.export.record()` runs the normal host driver against a transport that
   only records writes, and returns them as (address, value) pairs. This happens on
   a computer; the board never needs the assembler.
2. `spi_write_frames()` turns those pairs into SPI transfers (one per run of
   consecutive addresses). Send each one with CS_N low, SPI mode 0, MSB first.
3. To check the list before any hardware exists, this script replays the same
   writes into the Python model and decodes the UART line the chip produces.

Run from sw/:  python3 examples/ex8_host_writes.py
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from kairos import devices as D                     # noqa: E402
from kairos.export import record                    # noqa: E402
from kairos.sim import Sim                          # noqa: E402

SOURCE = """
.program my_uart_tx
.side_set 1 opt
.pins out=uo4,1 side=uo4
.shift out=right
.clkdiv 65.104
.wrap_target
    pull       side 1 [7]
    set x, 7   side 0 [7]
bitloop:
    out pins, 1
    jmp x-- bitloop   [6]
.wrap
"""


def spi_write_frames(ops, max_words=32):
    """SPI write transfers for (addr, value) pairs: 0x02, address (2 bytes), words (MSB first).

    Consecutive addresses are merged into one burst. A host sends each frame with CS_N low.
    """
    frames, i = [], 0
    while i < len(ops):
        a0, j = ops[i][0], i + 1
        while j < len(ops) and ops[j][0] == a0 + (j - i) and j - i < max_words:
            j += 1
        buf = bytearray([0x02, a0 >> 8 & 0xFF, a0 & 0xFF])
        for _, w in ops[i:j]:
            buf += w.to_bytes(4, "big")
        frames.append(bytes(buf))
        i = j
    return frames


def spi_read_frame(addr, n=1):
    """The bytes a host clocks out for a read of n words: 0x03, address, one dummy byte, then 4*n bytes."""
    return bytes([0x03, addr >> 8 & 0xFF, addr & 0xFF, 0]) + bytes(4 * n)


def main():
    sim = Sim(clock_hz=60e6)
    prog = sim.assemble(SOURCE)["my_uart_tx"]

    # 1. Record the set-up: load the program into lane 0, queue three bytes, start the lane.
    ops = record(lambda k: (k.load(prog, 0), [k.put(0, b) for b in b"Hi!"], k.start(0)))
    frames = spi_write_frames(ops)
    print(f"{len(ops)} register writes in {len(frames)} SPI transfers, {sum(map(len, frames))} bytes")
    for f in frames[:3]:
        print("  ", f.hex(" "))
    print("   ...")
    print("ID read transfer:", spi_read_frame(0x000).hex(" "), "-> expect 4b 41 49 52 in the last 4 bytes")

    # 2. Check the same writes on the model before using them on hardware.
    for addr, value in ops:
        sim.k.write(addr, value)
    sim.run_ns(3 * 10 * 8681 + 20000)
    data, framing_errors = D.uart_decode(sim, pin=12, baud=115200)
    print("model decodes:", data, "framing errors:", framing_errors)
    assert data == b"Hi!" and framing_errors == 0


if __name__ == "__main__":
    main()
