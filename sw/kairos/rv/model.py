"""Cycle model of the RV32E core of prototype P4 (the P3 core with its ports connected to the
chip: shared pins, lane FIFOs, flags). This file is the executable specification of the core;
kairos/model.py (class Chip) connects it to the lanes, the pins and the memory port.

The model does NOT copy the RTL pipeline. It executes whole instructions and
uses the cycle table to decide in which clock cycle each one executes:

    class of instruction                              cycles until the next one executes
    ALU, shift, compare, lui, auipc, fence, port write            1
    branch not taken                                              1
    branch taken                                                  3
    jal                                                           2
    jalr                                                          3
    load                                                          2
    store                                                         2
    wait (write to DL/x16, CHG/x26, CHGT/x27)                     1 + n   (n >= 1 wait cycles)
    blocked on a lane FIFO (read RX0/RX1, write TX0/TX1)          + cycles blocked
    ebreak, ecall, illegal instruction                            halt

Timing rules the model implements (and the RTL is checked against, cycle by cycle):

  R1  An instruction that executes in cycle s reads its operands at the end of cycle s-1:
      registers include every earlier instruction's result; ports show their value during
      cycle s-1.
  R2  A port write by an instruction executing in cycle s is visible from cycle s+1, so the
      instruction right after a 1-cycle port write still reads the old value of ports that
      depend on it. Exceptions that are forwarded: DL (x16) after a write to x17, and the
      LATE flag.
  R3  TIME (x17) reads 16 * s, where s is the cycle in which the reading instruction executes.
  R4  Pins are read through the chip's pin unit (two flip-flops for pads): an instruction
      executing in cycle s sees the pad level that was sampled by the clock edge at the start
      of cycle s-2, and a virtual pin as it was during cycle s-1.
  R4b EVT (x27) reads the TIME at which the last change of an EVMASK-selected pin became visible
      to PIN reads (the TIME of the first instruction that could have read the new level).
  R5  A wait whose instruction executes in cycle s occupies cycles s+1 ... s+n. A deadline
      wait ends so that the next instruction executes in cycle DL/16 exactly; if DL/16 < s+2
      the deadline was missed: LATE is set and the next instruction executes in cycle s+2.
  R6  The two instructions after the one executing have already been fetched. A store does
      not change them, even when it writes their memory words (unless a taken branch or a
      jump refetches them).
  R7  The core uses the memory port in a cycle ("busy") when an instruction moves from decode
      to execute in it, when a load or store executes its first cycle, when a taken branch or
      jalr executes, and while the pipeline refills after a jump or a start. In every other
      cycle (waits, blocked on a FIFO, halted) the port is free for the host.

Ports (x16..x31), read / write:
   16 DL / DL (set and sleep)        17 TIME / DLSET            18 PIN / OUT
   19 FLAGS / SET                    20 RX0 / CLR               21 RX1 / TGL
   22 0 / TX0                        23 0 / TX1                 24 INA / BIT
   25 INB / ODB                      26 CHG / WAITCHG           27 EVT / WAITCHGT
   28 0 / PINSEL                     29 0 / EVMASK              30 0 / FMASK
   31 0 / CTL
The output word that OUT, SET, CLR, TGL, BIT and ODB write is
{virtual pins 31:24, output enables of pins 7..0 in bits 23:16, levels of pins 15..0}.
"""
from . import isa
from .isa import MASK32, decode, sext

MEM_WORDS = 512
M32 = 0xFFFFFFFF


def _u32(v):
    return v & MASK32


class Core:
    """The core alone. step() advances one clock cycle."""

    def __init__(self, mem=None, share=False, nlane=2, p5=False):
        self.nlane, self.p5 = nlane, p5
        self.rxp = tuple(range(20, 20 + nlane))     # the read ports RX0, RX1 (, RX2)
        self.peek = lambda lane, sel: 0             # set by the chip: lane state for `pget`
        self.fmask_bits = 0xF0FFFF if nlane > 2 else 0xFFFF
        if share:
            self.mem = mem             # the chip's memory list itself (the host writes it too)
        else:
            self.mem = list(mem) + [0] * (MEM_WORDS - len(mem)) if mem is not None else [0] * MEM_WORDS
        self.regs = [0] * 16
        self.pprev = 0                 # PIN as it was one cycle earlier (keeps running while stopped)
        self.reset()

    def reset(self):
        """What run = 0 does. Registers and memory keep their values."""
        self.cycle = 0                 # index of the cycle step() will simulate next
        self.tcnt = 1                  # TIME / 16 as visible during the current cycle
        self.dl = 0
        self.snap = 0
        self.evmask = 0
        self.fmask = 0
        self.insel_a = self.insel_b = 0
        self.osel = self.odsel = 0
        self.late = 0
        self.halted = False
        self.illegal = False
        self.evt = 0                   # TIME/16 of the last change of a pin selected by EVMASK
        # control
        self.pc = 0                    # word address of the instruction in D (next to execute)
        self.w0 = self.mem[0]          # its word, and the word after it (rule R6)
        self.w1 = self.mem[1]
        self.d_ready_at = 2            # first cycle in which the instruction in D can be evaluated
        self.x = None                  # instruction that executes in the current cycle
        self.xs = "idle"               # idle, mem2, wait, halt
        self.wait_kind = 0
        self.wait_first = False
        self.ld = None                 # pending load: (rd, value)
        self.last_exec_pc = 0

    # ---- helpers ---------------------------------------------------------------------------
    def _evdiff(self):
        return (self._pins ^ self.snap) & self.evmask

    def _port_read(self, idx):
        if idx == 16:
            return self.dl
        if idx == 17:
            return _u32(self.tcnt << 4)
        if idx == 18:
            return self._pins
        if idx == 19:
            return (self.late << 16) | self._flags
        if idx == 20:
            return self._rxd[0]
        if idx == 21:
            return self._rxd[1]
        if idx == 22 and self.nlane > 2:
            return self._rxd[2]                     # P5: RX2
        if idx == 24:
            return (self._pins >> self.insel_a) & 1
        if idx == 25:
            return (self._pins >> self.insel_b) & 1
        if idx == 26:
            return self._evdiff()
        if idx == 27:
            chg = (self._pins ^ self.pprev) & self.evmask
            return _u32((self.tcnt if chg else self.evt) << 4)
        return 0

    def _rs(self, r):
        if r >= 16:
            return self._port_read(r)
        return self.regs[r]

    def idle(self, pins):
        """One cycle with run = 0: only the copy of last cycle's pins moves."""
        self.pprev = pins & M32

    # ---- one clock cycle --------------------------------------------------------------------
    def step(self, pins=0, flags=0, rx_valid=(False, False), rx_data=(0, 0),
             tx_full=(False, False), tx_afull=(False, False), outw=0):
        """Simulate one cycle. The inputs are what the chip shows during this cycle: the 32 pins,
        FLAGS[15:0], the lane FIFO flags and heads, and the output word.
        Returns a dict of what happened (keys only present when they happen):
          exec: pc (word address) of the instruction executing this cycle
          reg: (rd, value)   mem: (word address, strobe, data)
          pop: [lanes whose RX FIFO is popped]   push: (lane, value)
          pw: (mask, value) write to the output word   irq: (set, clear)
          busy: True when the core uses the memory port in this cycle (rule R7)"""
        ev = {}
        t = self.cycle
        self._pins, self._flags, self._rxd = pins & M32, flags & self.fmask_bits, rx_data
        pins_now, evmask_now = self._pins, self.evmask        # as visible during this cycle
        pend = []                       # port writes that land at the end of this cycle
        x_done = True
        x_redirect = False
        x_push = None
        busy = t < self.d_ready_at      # the pipeline is refilling

        # ---------------- X ----------------
        if self.xs == "halt":
            x_done = False
        elif self.xs == "mem2":
            if self.ld is not None:
                rd, val = self.ld
                if 0 < rd < 16:
                    self.regs[rd] = val
                    ev["reg"] = (rd, val)
                self.ld = None
            self.xs = "idle"
        elif self.xs == "wait":
            tdiff = (self.tcnt - (self.dl >> 4)) & 0xFFFFFFF
            reached = tdiff < (1 << 27)
            evt = self._evdiff() != 0 or (self._flags & self.fmask) != 0
            k = self.wait_kind
            if k == 16 and self.wait_first and reached and tdiff != 0:
                self.late = 1           # forwarded: visible to the instruction evaluated this cycle
            self.wait_first = False
            done = reached if k == 16 else evt if k == 26 else (evt or reached)
            if done:
                self.xs = "idle"
            else:
                x_done = False
        elif self.x is not None:
            d, a, b, pc = self.x
            self.x = None
            self.last_exec_pc = pc
            ev["exec"] = pc
            k = d.kind
            res = None
            if k == "lui":
                res = d.imm
            elif k == "auipc":
                res = _u32(pc * 4 + d.imm)
            elif k in ("jal", "jalr"):
                res = ((pc + 1) % MEM_WORDS) * 4
                if k == "jalr":
                    x_redirect = True
                    self._redirect(((a + d.imm) >> 2) % MEM_WORDS, t + 2)
            elif k == "branch":
                sa, sb = sext(a, 32), sext(b, 32)
                taken = {"beq": a == b, "bne": a != b, "blt": sa < sb, "bge": sa >= sb,
                         "bltu": a < b, "bgeu": a >= b}[d.name]
                if taken:
                    x_redirect = True
                    self._redirect((pc + (d.imm >> 2)) % MEM_WORDS, t + 2)
            elif k == "load":
                addr = (a + d.imm) & 0x7FF
                w = self.mem[addr >> 2]
                if d.name in ("lb", "lbu"):
                    v = (w >> (8 * (addr & 3))) & 0xFF
                    v = _u32(sext(v, 8)) if d.name == "lb" else v
                elif d.name in ("lh", "lhu"):
                    v = (w >> (16 * ((addr >> 1) & 1))) & 0xFFFF
                    v = _u32(sext(v, 16)) if d.name == "lh" else v
                else:
                    v = w
                self.ld = (d.rd, v)     # a load into a port register is discarded
                self.xs = "mem2"
                x_done = False
                busy = True
            elif k == "store":
                addr = (a + d.imm) & 0x7FF
                wa = addr >> 2
                if d.name == "sb":
                    sh = 8 * (addr & 3)
                    strobe, data = 1 << (addr & 3), (b & 0xFF) * 0x01010101
                    self.mem[wa] = (self.mem[wa] & ~(0xFF << sh)) | ((b & 0xFF) << sh)
                elif d.name == "sh":
                    sh = 16 * ((addr >> 1) & 1)
                    strobe, data = (0xC if addr & 2 else 0x3), (b & 0xFFFF) * 0x00010001
                    self.mem[wa] = (self.mem[wa] & ~(0xFFFF << sh)) | ((b & 0xFFFF) << sh)
                else:
                    strobe, data = 0xF, b
                    self.mem[wa] = b
                ev["mem"] = (wa, strobe, data)
                self.xs = "mem2"
                x_done = False
                busy = True
            elif k in ("opimm", "op"):
                if k == "opimm":
                    b = _u32(d.imm)
                n = d.name.rstrip("i") if d.name not in ("sltiu",) else "sltu"
                if d.name == "sltiu":
                    n = "sltu"
                sh = b & 31
                if n == "add":
                    res = _u32(a + b)
                elif n == "sub":
                    res = _u32(a - b)
                elif n == "sll":
                    res = _u32(a << sh)
                elif n == "slt":
                    res = int(sext(a, 32) < sext(b, 32))
                elif n == "sltu":
                    res = int(a < b)
                elif n == "xor":
                    res = a ^ b
                elif n == "srl":
                    res = a >> sh
                elif n == "sra":
                    res = _u32(sext(a, 32) >> sh)
                elif n == "or":
                    res = a | b
                elif n == "and":
                    res = a & b
                else:
                    raise AssertionError(d.name)
            elif k == "fence":
                pass
            elif k == "pget":           # P5: a lane register, read one cycle earlier like a port
                res = a
            elif k == "pput":           # P5: write a lane register (lands at the end of this cycle)
                if d.sel == 8:
                    x_push = d.lane
                    ev["push"] = (d.lane, a)
                else:
                    ev["pput"] = (d.lane, d.sel, a)
            elif k == "pio":            # P5: one instruction for a lane, as the host's exec
                ev["pio"] = (d.lane, a)
            else:                       # ebreak, ecall, illegal
                self.xs = "halt"
                self.halted = True
                self.illegal = (k == "illegal")
                x_done = False

            if res is not None and d.wr:
                if d.rd >= 16:
                    r = d.rd
                    if r in (16, 17):
                        self.dl = res                  # forwarded to a read of x16 in the next instruction
                    else:
                        pend.append((r, res))
                    if r in (22, 23):
                        x_push = r - 22
                        ev["push"] = (r - 22, res)
                    if r in (16, 26, 27):
                        self.xs = "wait"
                        self.wait_kind = r
                        self.wait_first = True
                        x_done = False
                elif d.rd != 0:
                    self.regs[d.rd] = res
                    ev["reg"] = (d.rd, res)

        # ---------------- D ----------------
        if x_redirect:
            busy = True
        if x_done and not x_redirect and t >= self.d_ready_at and not self.halted:
            d = decode(self.w0, self.p5)
            rxp = self.rxp
            rd_rx = [(d.use1 and d.rs1 == r) or (d.use2 and d.rs2 == r) for r in rxp]
            wr_port = d.wr and d.kind != "load" and d.rd >= 16
            block = False
            for k in (0, 1):
                if rd_rx[k] and not rx_valid[k]:
                    block = True
                if wr_port and d.rd == 22 + k and (tx_full[k] or (tx_afull[k] and x_push == k)):
                    block = True
            if self.p5:
                if len(rxp) > 2 and rd_rx[2] and not rx_valid[2]:
                    block = True
                if d.kind in ("pget", "pput") and d.sel == 8 and d.lane < self.nlane:
                    k = d.lane
                    if d.kind == "pget":                # take a word from the lane's RX FIFO
                        rd_rx[k] = True
                        if not rx_valid[k]:
                            block = True
                    elif tx_full[k] or (tx_afull[k] and x_push == k):
                        block = True                    # give a word to the lane's TX FIFO
            if not block:
                busy = True
                a = self._rs(d.rs1) if d.use1 else 0
                b = self._rs(d.rs2) if d.use2 else 0
                if d.kind == "pget":
                    a = self.peek(d.lane, d.sel) & M32
                elif d.kind == "pio" and not d.use1:
                    a = d.imm
                if True in rd_rx:
                    ev["pop"] = [k for k in range(len(rxp)) if rd_rx[k]]
                pc = self.pc
                self.x = (d, a, b, pc)
                ev["sent"] = pc
                if d.kind == "jal":
                    self._redirect((pc + (d.imm >> 2)) % MEM_WORDS, t + 2)
                else:
                    self.pc = (pc + 1) % MEM_WORDS
                    self.w0 = self.w1
                    self.w1 = self.mem[(pc + 2) % MEM_WORDS]     # rule R6: read before this instruction's store
                    self.d_ready_at = t + 1

        # ---------------- end of cycle ----------------
        for r, v in pend:
            v &= M32
            if r == 18:
                ev["pw"] = (M32, v)
            elif r == 19:
                ev["pw"] = (v, M32)
            elif r == 20:
                ev["pw"] = (v, 0)
            elif r == 21:
                ev["pw"] = (v, ~outw & M32)
            elif r == 24:
                ev["pw"] = (1 << self.osel, M32 if v & 1 else 0)
            elif r == 25:
                ev["pw"] = (1 << (16 + self.odsel), 0 if v & 1 else M32)
            elif r in (26, 27):
                self.snap = v
            elif r == 28:
                self.insel_a, self.insel_b = v & 31, (v >> 8) & 31
                self.osel, self.odsel = (v >> 16) & 31, (v >> 24) & 7
            elif r == 29:
                self.evmask = v
            elif r == 30:
                self.fmask = v & self.fmask_bits
            elif r == 31:
                ev["irq"] = (v & 0xFF, (v >> 8) & 0xFF)
                if v & 0x10000:
                    self.late = 0
        if busy:
            ev["busy"] = True
        if (pins_now ^ self.pprev) & evmask_now:
            self.evt = self.tcnt
        self.pprev = pins_now
        self.tcnt = (self.tcnt + 1) & 0xFFFFFFF
        self.cycle += 1
        return ev

    def _redirect(self, target, ready_at):
        self.pc = target
        self.w0 = self.mem[target]
        self.w1 = self.mem[(target + 1) % MEM_WORDS]
        self.d_ready_at = ready_at
