"""10BASE-T Manchester models.

IEEE 802.3 Manchester: each bit cell holds the complement of the bit in its
first half and the bit itself in the second half, so a 1 is a rising edge
at mid-bit and a 0 a falling edge. Frames start with 7 bytes of 0x55 and
the start-of-frame delimiter 0xD5, bytes go least-significant bit first,
and the frame check sequence is a CRC-32.
"""
import cocotb
from cocotb.triggers import First, ValueChange

from .board import delay, now_ns
from .crc import bytes_to_bits_lsb, crc32_eth

BIT_NS = 100.0
PREAMBLE = bytes([0x55] * 7 + [0xD5])


def with_fcs(payload):
    fcs = crc32_eth(payload)
    return bytes(payload) + fcs.to_bytes(4, "little")


def decode_edges(edges, bit_ns=BIT_NS):
    """Decode a list of (time_ns, new_level) edges of one burst into bits."""
    bits = []
    if not edges:
        return bits
    t_mid, level = edges[0]
    bits.append(level)          # the first edge is a mid-bit edge
    i = 1
    while i < len(edges):
        t, lv = edges[i]
        dt = t - t_mid
        if dt < bit_ns * 0.75:      # boundary edge: the mid-bit edge follows
            i += 1
            if i >= len(edges):
                break
            t, lv = edges[i]
            dt = t - t_mid
        if dt > bit_ns * 1.5:
            break
        bits.append(lv)
        t_mid = t
        i += 1
    return bits


def parse_frame(bits):
    """Strip preamble/SFD, return (payload_with_fcs, fcs_ok) or None."""
    # find SFD: ...1 0 1 0 1 0 1 1 (0xD5 LSB first = 1,0,1,0,1,0,1,1)
    for k in range(len(bits) - 8):
        if bits[k:k + 8] == [1, 0, 1, 0, 1, 0, 1, 1] and k >= 8:
            body = bits[k + 8:]
            n = len(body) // 8
            data = bytes(sum(body[8 * j + i] << i for i in range(8)) for j in range(n))
            ok = len(data) >= 4 and crc32_eth(data[:-4]).to_bytes(4, "little") == data[-4:]
            return data, ok
    return None


class ManchesterSink:
    """Collects frames and link pulses that the chip sends on `pin`.
    If `pin_n` is given, it must always be the complement while active."""

    def __init__(self, board, pin, pin_n=None, bit_ns=BIT_NS):
        self.board, self.pin, self.pin_n = board, pin, pin_n
        self.bit_ns = bit_ns
        self.frames = []
        self.link_pulses = 0
        self.errors = []
        self._task = cocotb.start_soon(self._run())

    async def _run(self):
        b, sig = self.board, self.board.net(self.pin)
        while True:
            await b.wait_level(self.pin, 1)
            edges = [(now_ns(), 1)]
            while True:
                t = delay(self.bit_ns * 3)
                r = await First(ValueChange(sig), t)
                if r is t:
                    break
                edges.append((now_ns(), b.read(self.pin)))
                if self.pin_n is not None:
                    await delay(1.0)
                    if b.read(self.pin_n) == 1 and b.read(self.pin) == 1:
                        self.errors.append(("both-high", now_ns()))
            if len(edges) <= 2:
                self.link_pulses += 1
                continue
            # The burst starts with the first preamble bit (a 1): a rising edge
            # at mid-bit, which is edges[0].
            bits = decode_edges(edges, self.bit_ns)
            fr = parse_frame(bits)
            if fr is None:
                self.errors.append(("no-sfd", len(bits)))
            else:
                self.frames.append(fr)


class ManchesterSource:
    """Sends Manchester frames into a chip input pin."""

    def __init__(self, board, pin, bit_ns=BIT_NS):
        self.board, self.pin, self.bit_ns = board, pin, bit_ns
        board.drive(pin, 0)

    async def send_frame(self, payload, add_fcs=True):
        data = PREAMBLE + (with_fcs(payload) if add_fcs else bytes(payload))
        h = self.bit_ns / 2
        for bit in bytes_to_bits_lsb(data):
            self.board.drive(self.pin, 1 - bit)
            await delay(h)
            self.board.drive(self.pin, bit)
            await delay(h)
        self.board.drive(self.pin, 1)    # end of frame: high for 2 bit times
        await delay(self.bit_ns * 2)
        self.board.drive(self.pin, 0)
        await delay(self.bit_ns * 2)
