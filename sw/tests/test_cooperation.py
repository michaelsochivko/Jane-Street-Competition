"""Model-level tests of lane + core co-operation (no Verilog needed).

    cd sw && python3 tests/test_cooperation.py

1. uart_loopback: lane 1 transmits UART, lane 0 receives it (pin 12 wired to pin 19 outside the
   chip), and the core is their host: it feeds the transmitter from its memory and stores what
   the receiver delivers (programs/rv/pump.s). The external host only loads and reads memory.
2. eth_loopback: a 10BASE-T station (programs/rv/eth_host.s): the core computes the FCS, lane 1
   sends the frame, lane 0 receives it from the same wire and checks the FCS in hardware.
3. eth_autoreply: a frame addressed to the station is sent back to its sender by the core alone.
4. spi_sensor: an SPI register file; the core picks the reply between two bytes of a transfer.
"""
import copy
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from kairos.asm import assemble                       # noqa: E402
from kairos.host import Kairos, ModelTransport        # noqa: E402
from kairos.rv.asm import assemble as rv_assemble     # noqa: E402

PROGRAMS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "programs")


def cfg(p, **kw):
    p = copy.deepcopy(p)
    p.config.update(kw)
    return p


def uart_loopback(msg=b"P4 pump!", baud=1e6, clock_hz=60e6):
    pico = {}
    for f in ("uart_tx.pio", "uart_rx.pio"):
        pico.update(assemble(open(os.path.join(PROGRAMS, "pico", f)).read()))

    def pins(outs):                      # pin 12 (uo4) is wired to pin 19 (ui3)
        return ((outs[1][0] >> 4 & 1) << 3, 0)
    t = ModelTransport(pins=pins)
    k = Kairos(t)
    div = clock_hz / (8 * baud)
    d = dict(clkdiv_int=int(div), clkdiv_frac=int(round((div % 1) * 256)), ddr=1)
    k.load(cfg(pico["uart_tx"], out_base=12, out_count=1, side_base=12, out_right=1, **d), 1)
    k.load(cfg(pico["uart_rx"], in_base=19, jmp_pin=19, in_right=1, **d), 0)
    prog = rv_assemble(open(os.path.join(PROGRAMS, "rv", "pump.s")).read(),
                       defines={"NTX": len(msg), "NRX": len(msg)})
    k.core_load(prog)
    k.mem_write(0x700 // 4, list(msg))
    k.start(1)                           # the transmitter first: its line goes to idle (high)
    t.run(200)
    k.start([0, 2])
    for _ in range(100):
        t.run(500)
        if k.irq() & 0x80:
            break
    st = k.core_status()
    got = bytes(w >> 24 for w in k.mem_read(0x780 // 4, len(msg)))
    assert got == msg, got
    assert st["halted"] and not st["mem_error"] and not st["late"], st
    return f"{len(msg)} bytes through lane 1 -> wire -> lane 0, moved by the core ({prog.size_words} words)"


def crc32_eth(data):
    crc = 0xFFFFFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if crc & 1 else 0)
    return crc ^ 0xFFFFFFFF


def eth_station(autoreply=0):
    """A 10BASE-T station: lane 0 receives, lane 1 transmits, the core is their host
    (programs/rv/eth_host.s). TD+ (pin 8) is wired to RD (pin 20) outside the chip, so the station
    hears its own frames. Returns (transport, driver, helper functions)."""
    p1 = assemble(open(os.path.join(PROGRAMS, "p1.pio")).read())
    kp = assemble(open(os.path.join(PROGRAMS, "kairos.pio")).read())

    def pins(outs):                      # pin 8 (uo0) is wired to pin 20 (ui4)
        return ((outs[1][0] & 1) << 4, 0)
    t = ModelTransport(pins=pins)
    k = Kairos(t)
    k.load(cfg(p1["eth_rx_fcs"], man_t=12, tmo=9), 0)
    k.load(cfg(kp["eth_tx"], clkdiv_int=3, join=1), 1)
    core = rv_assemble(open(os.path.join(PROGRAMS, "rv", "eth_host.s")).read(), defines={"AUTOREPLY": autoreply})
    CB, mac = 0x7C0, bytes.fromhex("024b41495204")
    k.core_load(core)
    m = mac + b"\0\0"
    k.mem_write(CB // 4, [int.from_bytes(m[0:4], "little"), int.from_bytes(m[4:8], "little"), 0, 0, 0, 0, 0, 0x500])
    k.start([0, 1, 2])

    def send(frame):
        data = frame + b"\0" * (-len(frame) % 4)
        k.mem_write(0x400 // 4, [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)])
        k.mem_write((CB + 8) // 4, [len(frame), 0x400])
        k.irq_set(0x10)

    def recv(max_cycles=60000):
        for _ in range(max_cycles // 500):
            if k.irq() & 4:
                bits, stat, count = k.mem_read((CB + 16) // 4, 3)
                words = k.mem_read(0x500 // 4, (bits // 8 + 3) // 4)
                k.irq_clear(4)
                return b"".join(w.to_bytes(4, "little") for w in words)[:bits // 8], stat, count
            t.run(500)
        return None
    return t, k, mac, core, send, recv


def eth_loopback():
    t, k, mac, core, send, recv = eth_station()
    frame = bytes(range(60))
    send(frame)
    got = recv()
    assert got is not None, "no frame came back"
    data, stat, count = got
    assert data[:-4] == frame, data.hex()
    assert int.from_bytes(data[-4:], "little") == crc32_eth(frame), "the FCS made by the core is wrong"
    assert stat == 1 and count == 1, (stat, count)       # FCS checked by lane 0, not addressed to us
    st = k.core_status()
    assert not st["halted"] and not st["mem_error"], st
    return f"64-byte frame: FCS by the core, Manchester by lane 1, decoded and checked by lane 0 ({core.size_words} core words)"


def eth_autoreply():
    t, k, mac, core, send, recv = eth_station(autoreply=1)
    src = bytes.fromhex("0a0b0c0d0e0f")
    frame = mac + src + b"\x88\xb5" + b"ping to the core" + bytes(30)
    send(frame)
    first = recv()
    assert first is not None and first[1] == 3 and first[2] == 1, first    # good and for us
    # (the reply is prepared in the receive buffer itself, so the host may already see the
    # addresses swapped when it reads this first record)
    second = recv()                      # the reply the core sent by itself, heard on the same wire
    assert second is not None, "no automatic reply"
    data, stat, count = second
    assert data[:6] == src and data[6:12] == mac and data[12:-4] == frame[12:], data.hex()
    assert int.from_bytes(data[-4:], "little") == crc32_eth(data[:-4])
    assert stat == 1 and count == 2, (stat, count)       # good, addressed to the other station
    assert recv(20000) is None, "a third frame appeared"
    return "a frame for MYMAC is answered by the core alone: addresses swapped, new FCS, sent by lane 1"


def spi_sensor():
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "examples"))
    import ex7_spi_sensor as E
    from kairos.sim import Sim
    import random
    rng = random.Random(4)
    n = 0
    for freq in (1e6, 2e6):
        sim = Sim(host_timing="fast")
        regs = bytearray(rng.randrange(256) for _ in range(128))
        E.build(sim, bytes(regs))
        for _ in range(12):
            sim.run(rng.randrange(100))
            a, ln = rng.randrange(128), rng.randrange(1, 9)
            if rng.random() < 0.5:
                got = E.transfer(sim, bytes([0x80 | a]) + bytes(ln), freq)
                assert got == b"\0" + bytes(regs[(a + i) % 128] for i in range(ln)), (freq, a, got.hex())
            else:
                data = bytes(rng.randrange(256) for _ in range(ln))
                E.transfer(sim, bytes([a]) + data, freq)
                for i, b in enumerate(data):
                    regs[(a + i) % 128] = b
            n += 1
        words = sim.k.mem_read(E.REGS // 4, 32)
        assert b"".join(w.to_bytes(4, "little") for w in words) == bytes(regs)
    return f"{n} random reads and writes at 1 and 2 MHz: the reply follows the command byte directly"


TESTS = [("uart_loopback", uart_loopback), ("eth_loopback", eth_loopback), ("eth_autoreply", eth_autoreply),
         ("spi_sensor", spi_sensor)]

if __name__ == "__main__":
    bad = 0
    for name, fn in TESTS:
        try:
            print(f"{name}: PASS  {fn()}")
        except Exception as e:           # noqa: BLE001
            bad += 1
            print(f"{name}: FAIL  {type(e).__name__}: {e}")
    print(f"{len(TESTS) - bad}/{len(TESTS)} passed")
    sys.exit(1 if bad else 0)
