"""Example 7: lane + core react inside one protocol byte, without the host.
The chip plays an SPI sensor with 128 registers. Lane 0 (spi_dev in programs/p4.pio) moves the
bits; the core (programs/rv/spi_regs.s) reads the command byte and puts the addressed register
into the lane's TX FIFO before the next byte starts.
Run:  cd sw && python3 examples/ex7_spi_sensor.py"""
import os
import sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from kairos import devices as D
from kairos import model as K
from kairos.sim import Sim

REGS = 0x700
CS, SCK, MOSI, MISO = 19, 20, 21, 3


def build(sim, regs):
    prog = sim.assemble(open(os.path.join(HERE, "..", "programs", "p4.pio")).read())["spi_dev"]
    core = sim.assemble_rv(open(os.path.join(HERE, "..", "programs", "rv", "spi_regs.s")).read())
    k = sim.k
    sim.drive(CS, 1)
    sim.drive(SCK, 0)
    sim.drive(MOSI, 0)
    k.cell(0, [SCK, CS], lambda a, b, c, d: a or b)              # v0 = SCK or CS_N
    k.cell(1, [SCK, CS], lambda a, b, c, d: a and not b)         # v1 = SCK and not CS_N
    off = sim.load(prog, lane=0)
    k.lw(0, K.L_ADDR, off + prog.public["entry"])
    sim.core_load(core)
    k.mem_write(0x6FC // 4, [0])
    k.mem_write(REGS // 4, [int.from_bytes(regs[i:i + 4], "little") for i in range(0, 128, 4)])
    k.start([0, 2])
    sim.run(50)


def transfer(sim, data, freq_hz):
    got = []
    sim.spawn(D.spi_controller(sim, sck=SCK, mosi=MOSI, miso=MISO, cs=CS, data=data, freq_hz=freq_hz, result=got))
    sim.run_until(lambda: len(got) == len(data) and sim.pin(CS), 400000)
    sim.run(200)
    return bytes(got)


if __name__ == "__main__":
    sim = Sim(clock_hz=60e6, host_timing="fast")
    regs = bytes((37 * i + 11) & 0xFF for i in range(128))
    build(sim, regs)
    sim.trace_on()
    got = transfer(sim, bytes([0x80 | 0x10, 0, 0, 0]), 1e6)      # read registers 0x10, 0x11, 0x12
    print(sim.trace_text(lane="core", last=28))
    print("read 3 registers from 0x10:", got[1:].hex(), " expected:", regs[0x10:0x13].hex())
    assert got == b"\0" + regs[0x10:0x13]
    transfer(sim, bytes([0x20, 0xDE, 0xAD]), 1e6)                # write registers 0x20, 0x21
    got = transfer(sim, bytes([0x80 | 0x1F, 0, 0, 0]), 2e6)      # read them back at 2 MHz
    print("read back around 0x20:", got[1:].hex())
    assert got[1:] == bytes([regs[0x1F], 0xDE, 0xAD])
    assert sim.k.mem_read(0x6FC // 4)[0] == 2
