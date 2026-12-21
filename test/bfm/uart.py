"""UART models: a receiver that listens to a chip output and a transmitter
that drives a chip input."""
import cocotb
from cocotb.triggers import FallingEdge, First, RisingEdge, ValueChange

from .board import delay


def _parity_bit(value, bits, parity):
    ones = bin(value & ((1 << bits) - 1)).count("1")
    return (ones & 1) if parity == "even" else (~ones & 1)


class UartSink:
    """Receives the bytes the chip transmits on `pin`. Runs in the background."""

    def __init__(self, board, pin, baud, data_bits=8, parity=None, stop_bits=1, invert=False):
        self.board, self.pin = board, pin
        self.bit_ns = 1e9 / baud
        self.data_bits, self.parity, self.stop_bits = data_bits, parity, stop_bits
        self.invert = int(invert)
        self.rx = []
        self.errors = []
        self._task = cocotb.start_soon(self._run())

    async def _run(self):
        b, sig = self.board, self.board.net(self.pin)
        idle = 1 ^ self.invert
        while True:
            while b.read(self.pin) != idle:
                await ValueChange(sig)
            await (FallingEdge(sig) if idle else RisingEdge(sig))
            await delay(self.bit_ns / 2)
            if b.read(self.pin) == idle:
                continue  # a glitch, not a start bit
            value = 0
            for i in range(self.data_bits):
                await delay(self.bit_ns)
                value |= ((b.read(self.pin) or 0) ^ self.invert) << i
            if self.parity:
                await delay(self.bit_ns)
                p = (b.read(self.pin) or 0) ^ self.invert
                if p != _parity_bit(value, self.data_bits, self.parity):
                    self.errors.append(("parity", len(self.rx)))
            for _ in range(self.stop_bits):
                await delay(self.bit_ns)
                if b.read(self.pin) != idle:
                    self.errors.append(("framing", len(self.rx)))
            self.rx.append(value)

    async def wait_bytes(self, n, timeout_ns):
        """Wait until at least n bytes have arrived. Returns them."""
        step = self.bit_ns * 2
        waited = 0.0
        while len(self.rx) < n and waited < timeout_ns:
            await delay(step)
            waited += step
        return bytes(self.rx[:n])

    def stop(self):
        self._task.cancel()


class UartSource:
    """Sends bytes into a chip input pin."""

    def __init__(self, board, pin, baud, data_bits=8, parity=None, stop_bits=1, invert=False):
        self.board, self.pin = board, pin
        self.bit_ns = 1e9 / baud
        self.data_bits, self.parity, self.stop_bits = data_bits, parity, stop_bits
        self.invert = int(invert)
        board.drive(pin, 1 ^ self.invert)

    async def send(self, data, gap_bits=0):
        b, inv = self.board, self.invert
        for value in data:
            bits = [0] + [(value >> i) & 1 for i in range(self.data_bits)]
            if self.parity:
                bits.append(_parity_bit(value, self.data_bits, self.parity))
            bits += [1] * self.stop_bits
            for bit in bits:
                b.drive(self.pin, bit ^ inv)
                await delay(self.bit_ns)
            if gap_bits:
                await delay(self.bit_ns * gap_bits)

    async def send_break(self, bits=13):
        self.board.drive(self.pin, 0 ^ self.invert)
        await delay(self.bit_ns * bits)
        self.board.drive(self.pin, 1 ^ self.invert)
        await delay(self.bit_ns * 2)
