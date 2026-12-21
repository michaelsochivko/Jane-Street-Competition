"""Small device models for kairos.sim (pure Python, no HDL simulator needed).

Each active model is a generator to pass to `sim.spawn(...)`. Models that
return data take a list (or dict) and fill it in. Decoders work on the
recorded wave after the run.

    from kairos.sim import Sim
    from kairos import devices as D
    got = []
    sim.spawn(D.uart_send(sim, pin=19, data=b"hi", baud=115200))
    sim.run_ns(300e3)
    print(D.uart_decode(sim, pin=12, baud=115200))
"""


# ------------------------------------------------------------------------------ UART
def uart_send(sim, pin, data, baud, gap_bits=0):
    """Drive 8N1 characters into a chip input pin (idle high)."""
    bit = 1e9 / baud
    sim.drive(pin, 1)
    yield sim.ns(bit)
    for byte in data:
        for b in [0] + [(byte >> i) & 1 for i in range(8)] + [1]:
            sim.drive(pin, b)
            yield sim.ns(bit)
        if gap_bits:
            yield sim.ns(bit * gap_bits)


def uart_decode(sim, pin, baud):
    """Bytes found on a pin in the recorded wave (8N1, sampled at bit centres).
    Returns (data, framing_errors)."""
    bit = 1e9 / baud
    k = 0.5e9 / sim.clock_hz
    samples = [(h * k, lv >> pin & 1) for h, lv, _ in sim.wave]

    def level(t, start):
        i = start
        while i + 1 < len(samples) and samples[i + 1][0] <= t:
            i += 1
        return samples[i][1], i
    out, errs, i = bytearray(), 0, 0
    prev = 0                    # a line that starts low is not a start bit: wait for idle first
    while i < len(samples):
        t, v = samples[i]
        if prev == 1 and v == 0:
            byte, j = 0, i
            for n in range(8):
                b, j = level(t + bit * (1.5 + n), j)
                byte |= b << n
            stop, j = level(t + bit * 9.5, j)
            if t + bit * 9.5 > samples[-1][0]:
                break
            if stop:
                out.append(byte)
            else:
                errs += 1
            i = j
            prev = 1
            continue
        prev = v
        i += 1
    return bytes(out), errs


# ------------------------------------------------------------------------------ SPI
def spi_controller(sim, sck, mosi, miso, cs, data, freq_hz, result, mode=0, abort_bits=None):
    """One chip-select-framed transfer, MSB first, modes 0 and 3. `result`
    (a list) receives the MISO bytes."""
    half = 0.5e9 / freq_hz
    cpol = (mode >> 1) & 1
    sim.drive(sck, cpol)
    sim.drive(cs, 0)
    yield sim.ns(half * 2)
    nbits = 0
    for byte in data:
        v = 0
        for i in range(7, -1, -1):
            if mode == 3:
                sim.drive(sck, 0)
            sim.drive(mosi, (byte >> i) & 1)
            yield sim.ns(half)
            v = (v << 1) | sim.pin(miso)
            sim.drive(sck, 1)
            yield sim.ns(half)
            if mode == 0:
                sim.drive(sck, 0)
            nbits += 1
            if abort_bits is not None and nbits >= abort_bits:
                break
        else:
            result.append(v)
            continue
        break
    yield sim.ns(half)
    sim.drive(cs, 1)
    sim.drive(sck, cpol)
    yield sim.ns(half * 2)


def spi_target(sim, sck, mosi, miso, cs, reply, received):
    """A mode-0 SPI device on chip pins: shifts out `reply` bytes on `miso`
    (a chip input) and appends what it received to `received`. Runs for ever."""
    rep = list(reply)
    while True:
        while sim.pin(cs):
            yield 0.5
        cur = rep.pop(0) if rep else 0
        bit, val = 7, 0
        sim.drive(miso, cur >> 7 & 1)
        prev = sim.pin(sck)
        while not sim.pin(cs):
            s = sim.pin(sck)
            if s and not prev:
                val = (val << 1) | sim.pin(mosi)
                bit -= 1
                if bit < 0:
                    received.append(val)
                    val, bit = 0, 7
                    cur = rep.pop(0) if rep else 0
            if not s and prev:
                sim.drive(miso, cur >> bit & 1)
            prev = s
            yield 0.5


# ------------------------------------------------------------------------------ I2C
class I2cBus:
    """An I2C controller on two open-drain uio pins. Use its methods with
    `yield from` inside a generator:
        def script(sim):
            bus = D.I2cBus(sim, scl=1, sda=0, freq_hz=400e3)
            yield from bus.start()
            ack = yield from bus.write(0xA0)
            byte = yield from bus.read(ack=False)
            yield from bus.stop()
    """

    def __init__(self, sim, scl, sda, freq_hz=100e3):
        self.sim, self.scl, self.sda = sim, scl, sda
        self.q = 0.25e9 / freq_hz
        sim.od(scl, 1)
        sim.od(sda, 1)

    def _w(self, quarters=1):
        yield self.sim.ns(self.q * quarters)

    def _scl_high(self):
        self.sim.od(self.scl, 1)
        n = 0
        while not self.sim.pin(self.scl):        # clock stretching
            yield 0.5
            n += 1
            if n > 400000:
                raise RuntimeError("I2C: SCL held low for too long")
        yield from self._w(2)

    def start(self):
        s = self.sim
        s.od(self.sda, 1)
        yield from self._w()
        yield from self._scl_high()
        s.od(self.sda, 0)
        yield from self._w(2)
        s.od(self.scl, 0)
        yield from self._w()

    def stop(self):
        s = self.sim
        s.od(self.sda, 0)
        yield from self._w()
        yield from self._scl_high()
        s.od(self.sda, 1)
        yield from self._w(4)

    def bit(self, value=1):
        s = self.sim
        s.od(self.sda, value)
        yield from self._w()
        yield from self._scl_high()
        v = s.pin(self.sda)
        s.od(self.scl, 0)
        yield from self._w()
        return v

    def write(self, byte, nbits=8):
        """Send a byte (or its first nbits bits). Returns True if acknowledged."""
        for i in range(7, 7 - nbits, -1):
            yield from self.bit(byte >> i & 1)
        if nbits < 8:
            return None
        nack = yield from self.bit(1)
        return not nack

    def read(self, ack=True):
        v = 0
        for _ in range(8):
            b = yield from self.bit(1)
            v = (v << 1) | b
        yield from self.bit(0 if ack else 1)
        return v


# ------------------------------------------------------------------------------ generic
def play(sim, pin, steps, open_drain=False):
    """Drive a list of (level, duration_ns) onto a pin."""
    for level, dur in steps:
        if open_drain:
            sim.od(pin, level)
        else:
            sim.drive(pin, level)
        yield sim.ns(dur)


# ------------------------------------------------------------------------------ USB low speed
USB_BIT_NS = 1e9 / 1.5e6
USB_PID = {"OUT": 0x1, "IN": 0x9, "SETUP": 0xD, "DATA0": 0x3, "DATA1": 0xB, "ACK": 0x2, "NAK": 0xA, "STALL": 0xE}


def usb_crc5(bits):
    crc = 0x1F
    for b in bits:
        fb = (crc ^ b) & 1
        crc >>= 1
        if fb:
            crc ^= 0x14
    return crc ^ 0x1F


def usb_crc16(data):
    crc = 0xFFFF
    for byte in data:
        for i in range(8):
            fb = (crc ^ (byte >> i)) & 1
            crc >>= 1
            if fb:
                crc ^= 0xA001
    return crc ^ 0xFFFF


def usb_token_bits(addr, endp):
    """The 16 bits that follow a token's PID: address, endpoint, CRC5 (in wire order)."""
    tb = [(addr >> i) & 1 for i in range(7)] + [(endp >> i) & 1 for i in range(4)]
    crc = usb_crc5(tb)
    return tb + [(crc >> i) & 1 for i in range(5)]


def usb_packet_bits(pid_name, payload=b"", token=None):
    p = USB_PID[pid_name]
    pid = p | ((~p & 0xF) << 4)
    bits = [0, 0, 0, 0, 0, 0, 0, 1] + [(pid >> i) & 1 for i in range(8)]
    if token is not None:
        bits += usb_token_bits(*token)
    elif pid_name.startswith("DATA"):
        crc = usb_crc16(payload)
        for byte in payload:
            bits += [(byte >> i) & 1 for i in range(8)]
        bits += [(crc >> i) & 1 for i in range(16)]
    return bits


def usb_line_states(bits):
    """Bit stuffing, NRZI and the end-of-packet: a string of J, K and 0 (SE0)."""
    out, run, cur = [], 0, "J"
    stuffed = []
    for b in bits:
        stuffed.append(b)
        run = run + 1 if b else 0
        if run == 6:
            stuffed.append(0)
            run = 0
    for b in stuffed:
        if b == 0:
            cur = "K" if cur == "J" else "J"
        out.append(cur)
    return "".join(out) + "00J"


def usb_host_send(sim, dp, dm, bits, bit_ns=USB_BIT_NS):
    """Drive one packet (low speed: J = D+ low, D- high) and release the bus."""
    for s in usb_line_states(bits):
        sim.drive(dp, 1 if s == "K" else 0)
        sim.drive(dm, 1 if s == "J" else 0)
        yield sim.ns(bit_ns)
    sim.release(dp)
    sim.release(dm)


def usb_decode(sim, dp, dm, since_ns=0.0):
    """Decode the first packet on the bus after since_ns from the recorded wave.
    Returns None, or {"pid", "data", "crc_ok", "t_start_ns", "bits"}."""
    k = 0.5e9 / sim.clock_hz
    samples = [(h * k, lv >> dp & 1, lv >> dm & 1) for h, lv, _ in sim.wave if h * k >= since_ns]
    i = 0
    while i < len(samples) and not (samples[i][1] == 1 and samples[i][2] == 0):
        i += 1
    if i >= len(samples):
        return None
    t0 = samples[i][0]
    states, t_next, prev = [], t0 + USB_BIT_NS / 2, (1, 0)
    for t, p, m in samples[i:]:
        if (p, m) != prev:
            t_next = t + USB_BIT_NS / 2            # re-align on every transition
            prev = (p, m)
        if t >= t_next:
            states.append("K" if (p, m) == (1, 0) else "J" if (p, m) == (0, 1) else "0")
            t_next += USB_BIT_NS
            if states[-1] == "0":
                break
    bits, run, last = [], 0, "J"
    for s in states:
        if s == "0":
            break
        b = 1 if s == last else 0
        last = s
        if run == 6:
            run = 0
            continue
        bits.append(b)
        run = run + 1 if b else 0
    if len(bits) < 16:
        return {"pid": None, "bits": bits, "t_start_ns": t0, "data": b"", "crc_ok": False}
    pid = sum(bits[8 + i] << i for i in range(4))
    body = bits[16:]
    data = bytes(sum(body[8 * j + i] << i for i in range(8)) for j in range(len(body) // 8))
    name = {v: n for n, v in USB_PID.items()}.get(pid, "?")
    crc_ok = len(data) >= 2 and usb_crc16(data[:-2]) == int.from_bytes(data[-2:], "little") if name.startswith("DATA") else True
    return {"pid": name, "bits": bits, "t_start_ns": t0, "data": data[:-2] if name.startswith("DATA") else data,
            "crc_ok": crc_ok}
