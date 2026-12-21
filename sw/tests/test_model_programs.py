"""Model-level tests of the P4 programs (no HDL simulator).

    cd sw && python3 tests/test_model_programs.py [test names...]

Each test loads programs into the Python model through the normal host driver,
attaches the small device models of kairos.devices and checks the traffic.
Lanes: uart_duplex, spi_tgt (fed by the core program pipes.s). Core alone: the I2C target and
the USB low-speed device.
"""
import copy
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from kairos import devices as D          # noqa: E402
from kairos import model as K            # noqa: E402
from kairos.asm import assemble          # noqa: E402
from kairos.sim import Sim               # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
P1 = assemble(open(os.path.join(HERE, "..", "programs", "p1.pio")).read())


def cfg(prog, **kw):
    p = copy.deepcopy(prog)
    p.config.update(kw)
    return p


def div_cfg(div):
    i = int(div)
    return {"clkdiv_int": i, "clkdiv_frac": int(round((div - i) * 256)) & 0xFF}


def test_uart_duplex(baud=115200, n=40, offset_pct=0.0, clock_hz=60e6, K_loops=8):
    sim = Sim(clock_hz, host_timing="fast")
    rng = random.Random(1)
    prog = cfg(P1["uart_duplex"], **div_cfg(clock_hz / (baud * 12 * K_loops)))
    sim.drive(19, 1)
    sim.k.set_pins(0, [12], 1)
    sim.load(prog, 0)
    sim.k.start(0)
    sim.run(200)
    tx = bytes(rng.getrandbits(8) for _ in range(n))
    rx = bytes(rng.getrandbits(8) for _ in range(n))
    sim.spawn(D.uart_send(sim, 19, rx, baud * (1 + offset_pct / 100)))
    got = bytearray()
    sent = 0
    for _ in range(n * 14):
        txl, rxl = sim.k.levels(0)
        while sent < n and txl < 4:
            sim.k.put(0, 0x200 | tx[sent] << 1)
            sent += 1
            txl += 1
        for _ in range(rxl):
            w = sim.k.get(0)
            assert w >> 31, "stop bit low"
            got.append(w >> 23 & 0xFF)
        sim.run_ns(1e9 / baud)
    out, errs = D.uart_decode(sim, 12, baud)
    assert out == tx, (out.hex(), tx.hex())
    assert not errs
    assert bytes(got) == rx, (bytes(got).hex(), rx.hex())
    return f"{n} bytes each way at {baud} baud, sender {offset_pct:+.1f}%"


def load_core(sim, name, **defines):
    prog = sim.assemble_rv(open(os.path.join(HERE, "..", "programs", "rv", name)).read(), **defines)
    sim.core_load(prog)
    return prog


CTLB, TXR, RXR = 0x100, 0x200, 0x400       # pipes.s: counters, TX ring (128 words), RX ring (256 words)


def setup_spi_tgt(sim, lane=0):
    k = sim.k
    k.cell(0, [20, 19], lambda a, b, c, d: a or b)          # v0 = SCK or CS_N
    k.cell(1, [20, 19], lambda a, b, c, d: a and not b)     # v1 = SCK and not CS_N
    prog = P1["spi_tgt"]
    off = sim.load(prog, lane)
    k.lw(lane, K.L_ADDR, off + prog.public["entry"])
    load_core(sim, "pipes.s", TXL=lane, RXL=lane, CTLB=CTLB, TXRING=TXR, RXRING=RXR)
    k.mem_write(CTLB // 4, [0, 0, 0])
    k.start([lane, 2])
    sim.wr = sim.rd = 0
    return prog


def ring_put(sim, words):
    for w in words:
        sim.k.mem_write((TXR + 4 * (sim.wr % 128)) // 4, [w])
        sim.wr += 1
    sim.k.mem_write(CTLB // 4, [sim.wr])
    sim.k.irq_set(0x40)


def ring_get(sim):
    n = sim.k.mem_read(CTLB // 4 + 2)[0]
    out = [sim.k.mem_read((RXR + 4 * (i % 256)) // 4)[0] for i in range(sim.rd, n)]
    sim.rd = n
    return out


def test_spi_tgt(freq_hz=1e6):
    sim = Sim(host_timing="fast")
    rng = random.Random(2)
    sim.drive(19, 1)
    sim.drive(20, 0)
    setup_spi_tgt(sim)
    k = sim.k
    for trial in range(12):
        n = rng.randint(1, 16)
        reply = bytes(rng.getrandbits(8) for _ in range(n))
        data = bytes(rng.getrandbits(8) for _ in range(n))
        abort = rng.randint(1, 8 * n - 1) if trial % 4 == 3 else None
        ring_put(sim, [b << 24 for b in reply])
        sim.run(100)
        got = []
        sim.spawn(D.spi_controller(sim, 20, 21, 3, 19, data, freq_hz, got, abort_bits=abort))
        sim.run_ns((n * 8 + 6) * 1e9 / freq_hz)
        assert sim.chip.pad_state(sim.chip.pin_out, sim.chip.pin_oe)[2] & 8 == 0, "MISO still driven"
        rx = bytes(w & 0xFF for w in ring_get(sim))
        if abort is None:
            assert bytes(got) == reply, (trial, bytes(got).hex(), reply.hex())
            assert rx == data, (trial, rx.hex(), data.hex())
        else:
            whole = abort // 8
            assert bytes(got) == reply[:whole], (trial, "abort", bytes(got).hex(), reply.hex())
            assert rx == data[:whole], (trial, "abort", rx.hex(), data[:whole].hex())
            # flush: stop the core, clear the FIFOs and the OSR, start the core with empty rings
            k.core_stop()
            sh = k.shift_word(P1["spi_tgt"])
            k.lw(0, K.L_SHIFTCTRL, sh | 1 << 30)
            k.lw(0, K.L_SHIFTCTRL, sh)
            k.exec(0, 0x6060)                 # out null, 32: empty the OSR
            k.mem_write(CTLB // 4, [0, 0, 0])
            k.core_start()
            sim.wr = sim.rd = 0
            sim.run(4)
    assert not sim.contention, sim.contention
    return "12 transactions (3 cut short mid-byte)"


def test_spi_tgt_prefetch():
    """A reply byte that was fetched but never clocked must not be lost."""
    sim = Sim(host_timing="fast")
    sim.drive(19, 1)
    sim.drive(20, 0)
    setup_spi_tgt(sim)
    ring_put(sim, [b << 24 for b in (0x11, 0x22, 0x33, 0x44)])
    sim.run(100)
    got = []
    sim.spawn(D.spi_controller(sim, 20, 21, 3, 19, b"\xAA\xBB", 1e6, got))
    sim.run_ns(22e3)
    sim.spawn(D.spi_controller(sim, 20, 21, 3, 19, b"\xCC\xDD\xEE", 1e6, got))
    sim.run_ns(30e3)
    assert bytes(got) == bytes([0x11, 0x22, 0x33, 0x44, 0x00]), bytes(got).hex()
    return "reply bytes 3 and 4 survive the end of transaction 1"


def test_i2c_tgt(freq_hz=400e3, n=30):
    sim = Sim(host_timing="fast")
    rng = random.Random(3)
    addr = 0x42
    load_core(sim, "i2c_target.s", ADDR=addr, SCL=1)         # SDA = uio0, SCL = uio1
    k = sim.k
    k.core_start()
    sim.run(50)
    res = {}

    def txn(kind, wdata, nr, other):
        bus = D.I2cBus(sim, 1, 0, freq_hz)
        yield from bus.start()
        a = other if kind.startswith("wrong") else addr
        if kind in ("write", "write_read", "wrong_write", "stop_mid"):
            acks = [(yield from bus.write(a << 1))]
            whole = len(wdata) if kind != "stop_mid" else rng.randint(0, len(wdata) - 1)
            for b in wdata[:whole]:
                acks.append((yield from bus.write(b)))
            if kind == "stop_mid":
                yield from bus.write(wdata[whole], nbits=rng.randint(1, 7))
            res["acks"], res["whole"] = acks, whole
        if kind == "write_read":
            yield from bus.start()
        if kind in ("read", "write_read", "wrong_read"):
            res["rack"] = yield from bus.write((a << 1) | 1)
            rd = bytearray()
            if res["rack"] or kind == "wrong_read":
                for i in range(nr):
                    rd.append((yield from bus.read(ack=i < nr - 1)))
            res["rdata"] = bytes(rd)
        yield from bus.stop()
        res["done"] = True

    rd_ptr = 0
    kinds = ["write", "read", "write_read", "wrong_write", "wrong_read", "stop_mid"]
    for t in range(n):
        kind = kinds[t % len(kinds)]
        wdata = bytes(rng.getrandbits(8) for _ in range(rng.randint(1, 16)))
        nr = rng.randint(1, 16)
        rdata = bytes(rng.getrandbits(8) for _ in range(nr))
        other = rng.choice([x for x in range(8, 0x78) if x != addr])
        if kind in ("read", "write_read"):
            pad = rdata + bytes(-nr % 4)
            k.mem_write(0x7C8 // 4, [int.from_bytes(pad[i:i + 4], "little") for i in range(0, len(pad), 4)])
            k.mem_write(0x7C4 // 4, [nr])
        res.clear()
        sim.spawn(txn(kind, wdata, nr, other))
        assert sim.run_until(lambda: res.get("done"), 400000), (t, kind, "hang")
        sim.run(300)
        cnt = k.mem_read(0x7C0 // 4)[0]
        ring = b"".join(w.to_bytes(4, "little") for w in k.mem_read(0x780 // 4, 16))
        got = bytes(ring[i % 64] for i in range(rd_ptr, cnt))
        rd_ptr = cnt
        if kind == "write" or kind == "write_read":
            assert all(res["acks"]), (t, kind, res)
            assert got == wdata, (t, kind, got.hex(), wdata.hex())
        elif kind == "stop_mid":
            assert all(res["acks"]), (t, kind, res)
            assert got == wdata[:res["whole"]], (t, kind, got.hex(), wdata.hex(), res["whole"])
        else:
            assert got == b"", (t, kind, got.hex())
        if kind == "wrong_write":
            assert not any(res["acks"]), (t, kind, res)
        if kind == "wrong_read":
            assert not res["rack"] and res["rdata"] == b"\xff" * nr, (t, kind, res)
        if kind in ("read", "write_read"):
            assert res["rack"] and res["rdata"] == rdata, (t, kind, res["rdata"].hex(), rdata.hex())
    assert not sim.contention
    return f"{n} transactions at {freq_hz / 1e3:g} kHz"


def test_usb_device(n=6, offsets=(0.0, 1.5, -1.5), clock_hz=60e6):
    sim = Sim(clock_hz, host_timing="fast")
    rng = random.Random(4)
    addr, endp = 0x35, 0
    sim.pull(0, up=False)                                    # low speed: D+ pulled down, D- pulled up
    load_core(sim, "usb_ls_device.s", ADDR=addr, EP=endp, T=int(round(clock_hz / 1.5e6 * 16)))
    k = sim.k
    k.core_start()
    sim.run(400)
    rd = 0
    turn = []

    def send(pid, payload=b"", token=None, bit_ns=D.USB_BIT_NS, flip=None):
        bits = D.usb_packet_bits(pid, payload, token)
        if flip is not None:
            bits[flip] ^= 1
        nstates = len(D.usb_line_states(bits))
        sim.spawn(D.usb_host_send(sim, 0, 1, bits, bit_ns))
        sim.run_ns(nstates * bit_ns)
        return sim.now_ns - bit_ns                           # SE0 -> J time of this packet

    def records():
        nonlocal rd
        cnt = k.mem_read(0x7EC // 4)[0]                      # the device program counts accepted packets
        out = []
        while rd < cnt:
            w = k.mem_read((0x7A0 + 8 * (rd % 4)) // 4, 2)
            out.append(w[0].to_bytes(4, "little") + w[1].to_bytes(4, "little"))
            rd += 1
        return out

    for t in range(n):
        bit_ns = D.USB_BIT_NS / (1 + offsets[t % len(offsets)] / 100)
        out_p = bytes(rng.getrandbits(8) for _ in range(8))
        in_p = bytes(rng.getrandbits(8) for _ in range(8))
        k.mem_write(0x7E0 // 4, [int.from_bytes(in_p[0:4], "little"), int.from_bytes(in_p[4:8], "little"), 1])
        kind = [None, "token_crc5", "data_crc16", "wrong_addr", "in_crc5", "in_wrong"][t % 6]
        if kind in ("token_crc5", "data_crc16", "wrong_addr"):
            send("SETUP", token=(addr ^ 1 if kind == "wrong_addr" else addr, endp), bit_ns=bit_ns,
                 flip=31 if kind == "token_crc5" else None)
            sim.run_ns(3 * bit_ns)
            t_eop = send("DATA0", out_p, bit_ns=bit_ns, flip=40 if kind == "data_crc16" else None)
            sim.run_ns(20 * bit_ns)
            assert D.usb_decode(sim, 0, 1, t_eop + bit_ns * 1.2) is None, (t, kind, "chip answered")
            assert not records(), (t, kind, "a damaged packet was delivered")
        send("SETUP", token=(addr, endp), bit_ns=bit_ns)
        sim.run_ns(3 * bit_ns)
        t_eop = send("DATA0", out_p, bit_ns=bit_ns)
        sim.run_ns(40 * bit_ns)
        r = D.usb_decode(sim, 0, 1, t_eop + bit_ns * 1.2)
        assert r and r["pid"] == "ACK", (t, kind, r)
        turn.append((r["t_start_ns"] - t_eop) / D.USB_BIT_NS)
        w = records()
        assert w == [out_p], (t, [x.hex() for x in w], out_p.hex())
        if kind in ("in_crc5", "in_wrong"):
            t_eop = send("IN", token=(addr ^ 2 if kind == "in_wrong" else addr, endp), bit_ns=bit_ns,
                         flip=31 if kind == "in_crc5" else None)
            sim.run_ns(20 * bit_ns)
            assert D.usb_decode(sim, 0, 1, t_eop + bit_ns * 1.2) is None, (t, kind, "chip answered")
        t_eop = send("IN", token=(addr, endp), bit_ns=bit_ns)
        sim.run_ns(120 * bit_ns)
        r = D.usb_decode(sim, 0, 1, t_eop + bit_ns * 1.2)
        assert r and r["pid"] == "DATA1" and r["crc_ok"] and r["data"] == in_p, (t, kind, r, in_p.hex())
        turn.append((r["t_start_ns"] - t_eop) / D.USB_BIT_NS)
        send("ACK", bit_ns=bit_ns)
        sim.run_ns(10 * bit_ns)
        assert not records()
    assert all(2.0 <= x <= 6.5 for x in turn), turn
    assert not sim.contention, sim.contention
    return f"{n} exchanges with corrupted attempts; turnaround {min(turn):.2f}-{max(turn):.2f} bit times"


TESTS = {
    "uart_duplex": test_uart_duplex,
    "uart_duplex_fast_sender": lambda: test_uart_duplex(offset_pct=2.5),
    "uart_duplex_slow_sender": lambda: test_uart_duplex(offset_pct=-2.5),
    "spi_tgt": test_spi_tgt,
    "spi_tgt_prefetch": test_spi_tgt_prefetch,
    "i2c_tgt_400k": test_i2c_tgt,
    "i2c_tgt_100k": lambda: test_i2c_tgt(100e3, 12),
    "i2c_tgt_1M": lambda: test_i2c_tgt(1e6, 18),
    "usb_device": test_usb_device,
    "usb_device_50MHz": lambda: test_usb_device(clock_hz=50e6),
}

if __name__ == "__main__":
    names = sys.argv[1:] or list(TESTS)
    bad = 0
    for nm in names:
        try:
            print(f"PASS {nm}: {TESTS[nm]()}")
        except AssertionError as e:
            bad += 1
            print(f"FAIL {nm}: {str(e)[:400]}")
    print(f"{len(names) - bad}/{len(names)} passed")
    sys.exit(1 if bad else 0)
