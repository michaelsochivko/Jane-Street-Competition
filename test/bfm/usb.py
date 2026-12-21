"""USB low-speed (1.5 Mbit/s) line model and packet codec.

Low-speed line states: J = (D+ 0, D- 1) is idle, K = (D+ 1, D- 0),
SE0 = both low. NRZI: a 0 bit toggles the line, a 1 bit keeps it.
A 0 is stuffed after six 1s in a row (counting from the SYNC pattern).
"""
import cocotb
from cocotb.triggers import First, ValueChange

from .board import delay, now_ns
from .crc import bits_to_int_lsb, bytes_to_bits_lsb, crc5_usb, crc16_usb

BIT_NS = 1e9 / 1.5e6

PID = {"OUT": 0x1, "IN": 0x9, "SOF": 0x5, "SETUP": 0xD,
       "DATA0": 0x3, "DATA1": 0xB, "ACK": 0x2, "NAK": 0xA, "STALL": 0xE}
PID_NAME = {v: k for k, v in PID.items()}


def pid_byte(name):
    p = PID[name]
    return p | ((~p & 0xF) << 4)


def packet_bits(pid_name, payload=b"", token=None):
    """Data bits of a packet (SYNC included), before stuffing and NRZI.
    token=(addr, endp) builds a token packet with CRC5; DATA packets get
    a CRC16 appended to the payload."""
    bits = [0, 0, 0, 0, 0, 0, 0, 1]  # SYNC
    bits += bytes_to_bits_lsb([pid_byte(pid_name)])
    if token is not None:
        addr, endp = token
        tb = [(addr >> i) & 1 for i in range(7)] + [(endp >> i) & 1 for i in range(4)]
        crc = crc5_usb(tb)
        bits += tb + [(crc >> i) & 1 for i in range(5)]
    elif pid_name.startswith("DATA"):
        crc = crc16_usb(payload)
        bits += bytes_to_bits_lsb(payload) + [(crc >> i) & 1 for i in range(16)]
    return bits


def stuff(bits):
    out, run = [], 0
    for b in bits:
        out.append(b)
        run = run + 1 if b else 0
        if run == 6:
            out.append(0)
            run = 0
    return out


def nrzi_states(bits, start="J"):
    states, cur = [], start
    for b in bits:
        if b == 0:
            cur = "K" if cur == "J" else "J"
        states.append(cur)
    return states


def encode_packet(pid_name, payload=b"", token=None):
    """Line states for a whole packet, including the EOP."""
    return nrzi_states(stuff(packet_bits(pid_name, payload, token))) + ["0", "0", "J"]


def decode_states(states):
    """Decode sampled line states (SYNC first, ending at SE0).
    Returns a dict with pid, name, data, crc_ok and errors."""
    res = {"pid": None, "name": None, "data": b"", "crc_ok": False, "errors": []}
    prev, bits, run = "J", [], 0
    for s in states:
        if s == "0":
            break
        b = 1 if s == prev else 0
        prev = s
        if run == 6:
            if b != 0:
                res["errors"].append("stuff")
            run = 0
            continue
        bits.append(b)
        run = run + 1 if b else 0
    if bits[:8] != [0, 0, 0, 0, 0, 0, 0, 1]:
        res["errors"].append("sync")
        return res
    body = bits[8:]
    if len(body) < 8:
        res["errors"].append("short")
        return res
    pb = bits_to_int_lsb(body[:8])
    if ((pb >> 4) ^ 0xF) != (pb & 0xF):
        res["errors"].append("pid-check")
    pid = pb & 0xF
    res["pid"], res["name"] = pid, PID_NAME.get(pid, "?")
    rest = body[8:]
    if res["name"] in ("OUT", "IN", "SETUP", "SOF"):
        if len(rest) == 16:
            res["data"] = bytes([bits_to_int_lsb(rest[0:8]), bits_to_int_lsb(rest[8:16])])
            res["crc_ok"] = crc5_usb(rest[:11]) == bits_to_int_lsb(rest[11:16])
            res["addr"] = bits_to_int_lsb(rest[0:7])
            res["endp"] = bits_to_int_lsb(rest[7:11])
        else:
            res["errors"].append("token-length")
    elif res["name"].startswith("DATA"):
        if len(rest) % 8 or len(rest) < 16:
            res["errors"].append("data-length")
        else:
            data = bytes(bits_to_int_lsb(rest[i:i + 8]) for i in range(0, len(rest) - 16, 8))
            res["data"] = data
            res["crc_ok"] = crc16_usb(data) == bits_to_int_lsb(rest[-16:])
    else:
        res["crc_ok"] = len(rest) == 0
    return res


class UsbLine:
    """Drives and receives low-speed packets on a D+/D- pair of uio pins.
    The pull-ups model a low-speed device attached to a host: D- has the
    device's 1.5k pull-up and D+ the host's pull-down."""

    def __init__(self, board, dp, dm, bit_ns=BIT_NS):
        self.board, self.dp, self.dm = board, dp, dm
        self.bit_ns = bit_ns
        board.set_pull(dp, up=False)
        board.set_pull(dm, up=True)

    def state(self):
        p, m = self.board.read(self.dp), self.board.read(self.dm)
        if p == 1 and m == 0:
            return "K"
        if p == 0 and m == 1:
            return "J"
        if p == 0 and m == 0:
            return "0"
        return "1"  # SE1, illegal

    async def send(self, states):
        b = self.board
        for s in states:
            b.drive(self.dp, 1 if s == "K" else 0)
            b.drive(self.dm, 1 if s == "J" else 0)
            await delay(self.bit_ns)
        b.release(self.dp)
        b.release(self.dm)

    async def send_packet(self, pid_name, payload=b"", token=None):
        await self.send(encode_packet(pid_name, payload, token))

    async def receive(self, timeout_ns):
        """Wait for a packet (start of SYNC = first K) and return its decoded
        form, or None on timeout. Sampling re-aligns on every transition."""
        b = self.board
        dp_sig, dm_sig = b.net(self.dp), b.net(self.dm)
        if not await b.wait_level(self.dp, 1, timeout_ns):
            return None
        t = now_ns()
        next_sample = t + self.bit_ns / 2
        states = []
        while True:
            timer = delay(max(1e-3, next_sample - now_ns()))
            r = await First(ValueChange(dp_sig), ValueChange(dm_sig), timer)
            if r is timer:
                s = self.state()
                states.append(s)
                next_sample += self.bit_ns
                if s == "0" or len(states) > 1200:
                    break
            else:
                next_sample = now_ns() + self.bit_ns / 2
        await delay(self.bit_ns * 2)  # rest of the EOP
        res = decode_states(states)
        res["states"] = "".join(states)
        return res
