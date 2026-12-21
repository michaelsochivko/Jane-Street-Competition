"""CAN 2.0A bus model: a wired-AND bus joining the chip's TX output and RX
input with model nodes that can send, receive and acknowledge frames.

The bus is dominant (0) if any node drives 0. Nodes sample at 75% of the
bit and re-synchronise on every recessive-to-dominant edge.
"""
import cocotb
from cocotb.triggers import First, FallingEdge, ValueChange

from .board import delay, now_ns
from .crc import crc15_can


def frame_bits(ident, data, rtr=False):
    """Unstuffed bits of a standard data frame from SOF to the end of the CRC."""
    bits = [0]
    bits += [(ident >> (10 - i)) & 1 for i in range(11)]
    bits += [1 if rtr else 0, 0, 0]  # RTR, IDE, r0
    dlc = len(data)
    bits += [(dlc >> (3 - i)) & 1 for i in range(4)]
    for byte in data:
        bits += [(byte >> (7 - i)) & 1 for i in range(8)]
    crc = crc15_can(bits)
    bits += [(crc >> (14 - i)) & 1 for i in range(15)]
    return bits


def stuff(bits):
    out, run, last = [], 0, None
    for b in bits:
        out.append(b)
        run = run + 1 if b == last else 1
        last = b
        if run == 5:
            out.append(1 - b)
            last, run = 1 - b, 1
    return out


def wire_bits(ident, data):
    """Everything a transmitter puts on the bus, ACK slot recessive."""
    return stuff(frame_bits(ident, data)) + [1, 1, 1] + [1] * 7


class CanBus:
    """Joins chip TX (an output pin) and chip RX (an input pin) with the
    drives of model nodes."""

    def __init__(self, board, chip_tx, chip_rx):
        self.board, self.chip_tx, self.chip_rx = board, chip_tx, chip_rx
        self.drives = {}
        self.board.drive(chip_rx, 1)
        self._task = cocotb.start_soon(self._run())

    def level(self):
        v = self.board.read(self.chip_tx)
        v = 1 if v is None else v
        for d in self.drives.values():
            v &= d
        return v

    def update(self):
        self.board.drive(self.chip_rx, self.level())

    async def _run(self):
        while True:
            self.update()
            await ValueChange(self.board.net(self.chip_tx))


class CanNode:
    """A CAN controller model. `send()` queues a frame; received frames
    (from any transmitter, including itself) land in `frames`."""

    def __init__(self, bus, name, bitrate, ack=True):
        self.bus, self.name = bus, name
        self.bit_ns = 1e9 / bitrate
        self.ack = ack
        self.frames = []        # (ident, data, crc_ok)
        self.events = []
        self.tx_queue = []
        self.tx_result = []     # (ident, "ok"|"lost"|"no-ack"|"bit-error")
        bus.drives[name] = 1
        self._task = cocotb.start_soon(self._run())

    def _drive(self, v):
        self.bus.drives[self.name] = v
        self.bus.update()

    def send(self, ident, data):
        self.tx_queue.append((ident, bytes(data)))

    async def _wait_idle(self, nbits=11):
        """Wait for nbits recessive bit times, or a falling edge (SOF)."""
        rx = self.bus.board.net(self.bus.chip_rx)
        while True:
            if self.bus.level() == 0:
                await ValueChange(rx)
                continue
            t = delay(self.bit_ns * nbits)
            r = await First(FallingEdge(rx), t)
            if r is t:
                return True
            return False  # someone started a frame

    async def _run(self):
        rx = self.bus.board.net(self.bus.chip_rx)
        await self._wait_idle()
        while True:
            transmitting = False
            tx_bits = []
            if self.tx_queue and self.bus.level() == 1:
                ident, data = self.tx_queue[0]
                tx_bits = wire_bits(ident, data)
                transmitting = True
                self._drive(0)  # SOF
                bit_start = now_ns()
            else:
                await FallingEdge(rx)
                bit_start = now_ns()
                if self.tx_queue:   # join in with our own SOF (synchronised start)
                    ident, data = self.tx_queue[0]
                    tx_bits = wire_bits(ident, data)
                    transmitting = True
                    self._drive(0)
            await self._frame(bit_start, transmitting, tx_bits)
            self._drive(1)
            await self._wait_idle(3)

    async def _frame(self, bit_start, transmitting, tx_bits):
        rx = self.bus.board.net(self.bus.chip_rx)
        T, sp = self.bit_ns, self.bit_ns * 0.75
        raw = []                 # destuffed bits from SOF
        run, last = 0, None
        stuffing = True
        dlc = None
        need = None              # number of destuffed bits up to the end of the CRC
        crc_ok = None
        stage = "body"           # body, crc_delim, ack, ack_delim, eof
        eof_count = 0
        idx = 0
        ack_drive = False
        arbitration_lost = False
        while True:
            # Our bit for this bit time.
            if transmitting and idx < len(tx_bits):
                self._drive(tx_bits[idx])
            elif ack_drive:
                self._drive(0)
            else:
                self._drive(1)
            # Wait for the sample point; a falling edge before it re-synchronises.
            while True:
                t = delay(max(1e-3, bit_start + sp - now_ns()))
                r = await First(FallingEdge(rx), t)
                if r is t:
                    break
                if now_ns() - bit_start > T * 0.1:
                    bit_start = now_ns()
            level = self.bus.level()
            # Transmitter checks.
            if transmitting and idx < len(tx_bits):
                sent = tx_bits[idx]
                in_arbitration = len(raw) < 13
                if sent == 1 and level == 0:
                    if in_arbitration and stuffing:
                        arbitration_lost = True
                        transmitting = False
                        self.tx_result.append((self.tx_queue[0][0], "lost"))
                        self.events.append(("lost-arbitration", len(raw)))
                    elif stage == "ack":
                        pass  # someone acknowledged us
                    else:
                        transmitting = False
                        self.tx_result.append((self.tx_queue.pop(0)[0], "bit-error"))
                elif sent == 0 and level == 1:
                    transmitting = False
                    self.tx_result.append((self.tx_queue.pop(0)[0], "bit-error"))
            idx += 1
            # Receiver.
            if stage == "body":
                if run == 5 and stuffing:
                    if level == last:
                        self.events.append(("stuff-error", len(raw)))
                        return
                    run, last = 1, level
                else:
                    raw.append(level)
                    run = run + 1 if level == last else 1
                    last = level
                    if len(raw) == 19:
                        dlc = min(8, int("".join(map(str, raw[15:19])), 2))
                        need = 19 + 8 * dlc + 15
                    if need is not None and len(raw) == need:
                        body, crc = raw[:need - 15], raw[need - 15:need]
                        crc_ok = crc15_can(body) == int("".join(map(str, crc)), 2)
                        # Five equal bits at the end of the CRC are followed by a stuff bit.
                        stage = "crc_stuff" if run == 5 else "crc_delim"
            elif stage == "crc_stuff":
                if level == last:
                    self.events.append(("stuff-error", len(raw)))
                    return
                stage = "crc_delim"
            elif stage == "crc_delim":
                stage = "ack"
                if not transmitting and not arbitration_lost and self.ack and crc_ok:
                    ack_drive = True
                elif arbitration_lost and self.ack and crc_ok:
                    ack_drive = True
            elif stage == "ack":
                ack_drive = False
                if transmitting:
                    ident = self.tx_queue.pop(0)[0]
                    self.tx_result.append((ident, "ok" if level == 0 else "no-ack"))
                    transmitting = False
                stage = "ack_delim"
            elif stage == "ack_delim":
                stage = "eof"
            elif stage == "eof":
                eof_count += 1
                if eof_count == 7:
                    ident = int("".join(map(str, raw[1:12])), 2)
                    data = bytes(int("".join(map(str, raw[19 + 8 * i:27 + 8 * i])), 2)
                                 for i in range(dlc))
                    self.frames.append((ident, data, crc_ok))
                    return
            # Wait for the end of the bit.
            t = delay(max(1e-3, bit_start + T - now_ns()))
            r = await First(FallingEdge(rx), t)
            bit_start = now_ns() if r is not t else bit_start + T
