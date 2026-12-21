"""I2C models on an open-drain bus with pull-ups (see tb.v).

I2cTarget      - an EEPROM-like device; the chip is the controller.
I2cController  - a controller; the chip is the target.
"""
import cocotb
from cocotb.triggers import First, ValueChange

from .board import delay


class I2cTarget:
    """A 256-byte memory at a 7-bit address. Writes set a pointer with the
    first data byte and store the rest; reads return memory from the
    pointer. Optional clock stretching after every ACK bit. All bus events
    are logged in `log`."""

    def __init__(self, board, scl, sda, address=0x50, stretch_ns=0):
        self.board, self.scl, self.sda = board, scl, sda
        self.address = address
        self.stretch_ns = stretch_ns
        self.mem = bytearray(range(256))
        self.ptr = 0
        self.log = []
        self._task = cocotb.start_soon(self._run())

    async def _stretch(self):
        self.board.od(self.scl, 0)
        await delay(self.stretch_ns)
        self.board.od(self.scl, 1)

    async def _run(self):
        b = self.board
        scl_sig, sda_sig = b.net(self.scl), b.net(self.sda)
        state = "idle"            # idle, addr, rx, tx, ignore
        bitn = 0                  # bits seen in the current 9-bit slot
        shreg = 0
        reading = False
        first_rx = True
        tx_byte = 0
        last_sda = b.read(self.sda)
        while True:
            t_scl, t_sda = ValueChange(scl_sig), ValueChange(sda_sig)
            r = await First(t_scl, t_sda)
            scl, sda = b.read(self.scl), b.read(self.sda)
            if r is t_sda:
                if scl == 1 and last_sda is not None and sda != last_sda:
                    if sda == 0:
                        self.log.append("S")
                        state, bitn, shreg = "addr", 0, 0
                    else:
                        self.log.append("P")
                        state = "idle"
                    b.od(self.sda, 1)
                last_sda = sda
                continue
            last_sda = sda
            if state in ("idle", "ignore"):
                continue
            if scl == 1:  # rising edge: sample
                bitn += 1
                if bitn <= 8:
                    shreg = ((shreg << 1) | (sda or 0)) & 0xFF
                elif state == "tx":  # 9th bit: controller's ACK/NACK
                    ack = sda == 0
                    self.log.append("A" if ack else "N")
                    if not ack:
                        state = "ignore"
            else:  # falling edge: drive the next bit
                if bitn == 8 and state in ("addr", "rx"):
                    byte = shreg
                    if state == "addr":
                        if (byte >> 1) == self.address:
                            reading = bool(byte & 1)
                            self.log.append(("addr", byte >> 1, "R" if reading else "W"))
                            b.od(self.sda, 0)  # ACK
                            first_rx = True
                        else:
                            self.log.append(("addr-miss", byte >> 1))
                            state = "ignore"
                    else:
                        if first_rx:
                            self.ptr = byte
                            first_rx = False
                        else:
                            self.mem[self.ptr] = byte
                            self.ptr = (self.ptr + 1) & 0xFF
                        self.log.append(("w", byte))
                        b.od(self.sda, 0)  # ACK
                elif bitn == 9:
                    bitn = 0
                    b.od(self.sda, 1)
                    if state == "addr":
                        state = "tx" if reading else "rx"
                    if state == "tx":
                        tx_byte = self.mem[self.ptr]
                        self.log.append(("r", tx_byte))
                        self.ptr = (self.ptr + 1) & 0xFF
                        b.od(self.sda, (tx_byte >> 7) & 1)
                    if self.stretch_ns:
                        await self._stretch()
                elif state == "tx" and bitn < 8:
                    b.od(self.sda, (tx_byte >> (7 - bitn)) & 1)
                elif state == "tx" and bitn == 8:
                    b.od(self.sda, 1)  # release for the controller's ACK


class I2cController:
    """Drives SCL/SDA open-drain and waits out clock stretching."""

    def __init__(self, board, scl, sda, freq_hz=100e3):
        self.board, self.scl, self.sda = board, scl, sda
        self.q = 1e9 / freq_hz / 4
        board.od(scl, 1)
        board.od(sda, 1)

    async def _scl_high(self):
        self.board.od(self.scl, 1)
        await self.board.wait_level(self.scl, 1, timeout_ns=1e7)
        await delay(self.q)

    async def _bit(self, bit):
        b = self.board
        b.od(self.sda, bit)
        await delay(self.q)
        await self._scl_high()
        v = b.read(self.sda)
        await delay(self.q)
        b.od(self.scl, 0)
        await delay(self.q)
        return v

    async def start(self):
        b = self.board
        b.od(self.sda, 1)
        await self._scl_high()
        b.od(self.sda, 0)
        await delay(self.q)
        b.od(self.scl, 0)
        await delay(self.q)

    async def stop(self):
        b = self.board
        b.od(self.sda, 0)
        await delay(self.q)
        await self._scl_high()
        b.od(self.sda, 1)
        await delay(self.q * 2)

    async def write_byte(self, byte):
        for i in range(7, -1, -1):
            await self._bit((byte >> i) & 1)
        return (await self._bit(1)) == 0   # True = ACK

    async def read_byte(self, ack):
        v = 0
        for _ in range(8):
            v = (v << 1) | (await self._bit(1) or 0)
        await self._bit(0 if ack else 1)
        return v

    async def write(self, addr, data):
        await self.start()
        acks = [await self.write_byte(addr << 1)]
        for byte in data:
            acks.append(await self.write_byte(byte))
        await self.stop()
        return acks

    async def read(self, addr, n):
        await self.start()
        ok = await self.write_byte((addr << 1) | 1)
        out = []
        if ok:
            for i in range(n):
                out.append(await self.read_byte(ack=(i < n - 1)))
        await self.stop()
        return ok, bytes(out)
