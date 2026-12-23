"""Cycle-accurate reference model of the Kairos P4 chip (two lanes, one RV32E
core, shared pins): the executable spec.

USER_GUIDE.md describes the behaviour in words; this file pins it down. The
RTL (src/kairos_core.v) is checked against it cycle by cycle (test/diff).

What the chip is:
  * two lanes (PIO-compatible state machines with extensions), each with a
    private program store of 256 x 32-bit words read synchronously (Lane.ir
    is the memory's output register). Lane 0 has a FIFO of 4 + 4 words and
    every extension unit; lane 1 has 2 + 2 words, the line coder and timeouts
    only (LANE_CFG);
    a unit a lane does not have keeps its reset state and ignores writes;
  * one RV32E core (rv/model.py) with 512 x 32 bits of memory. It reads the
    same 32 pins as the lanes, writes the same output word, pops and pushes
    the lanes' FIFOs through ports and sees FIFO and IRQ flags;
  * pin priority inside one clock: lane 0, lane 1, core, logic cells (the
    later writer wins);
  * the host reaches the core's memory while the core runs: a request waits
    until a clock in which the core does not use the memory port;
  * pad outputs come from toggle flip-flops (pad0 = first-half value);
  * logic cells are always registered;
  * the OUT, SET and side-set pin masks are registers written by the host.

Conventions (identical in the RTL):
  * cycle() is one clock period followed by its rising edge. Everything a
    lane does in a cycle is based on the state at the start of the cycle.
  * TIME counts half-cycles. During a cycle TIME == T; the pin writes made
    in that cycle land at T+2 (or T+3 when the write is half-cycle late).
  * During a cycle with TIME == T the synchronised samples are
    p2 = pad(T-2) (rising-edge sample) and n3 = pad(T-3) (falling edge).
"""

import os as _os

M32 = 0xFFFFFFFF
PMEM_WORDS = 256        # program (and, in P5, data) words per lane
MEM_WORDS = 512         # words of the core's memory
NCELL = 2
ID_VALUE = 0x4B414952   # "KAIR"
VERSION = 0x00040000
HELPERS = ("crc", "edge", "slot", "manrx", "match")     # the units of the helper bank, in HOWN field order


class Config:
    """A build of the chip.
      nlane   number of lanes (the core is engine number nlane: CTRL bit nlane)
      lh      per lane, log2 of the FIFO words per direction
      p5      the P5 additions exist: extended-class instructions (word bit 31), XCTRL2 (resynchronising
              divider, event latches, OUT_STICKY, INLINE_OUT_EN), LR, the helper-owner register HOWN,
              output-enable inversion, host read-back of a lane's memory, and in the core the opcodes
              pget / pput / pio and the port RX2
      conform two PIO conformance fixes are on (default: with p5): `mov pc` / `out pc` keep the 32-word
              page when the lane runs with a 5-bit PC (XCTRL.PC5), and a non-blocking PUSH to a full
              RX FIFO sets the RXSTALL flag
    With p5 = False and nlane = 2, lh = [2, 1] the model is the P4 model, cycle for cycle."""

    def __init__(self, nlane=3, lh=None, p5=True, name="p5", conform=None):
        self.nlane, self.p5, self.name = nlane, p5, name
        self.conform = p5 if conform is None else conform
        self.lh = list(lh) if lh is not None else [2] * nlane
        assert 1 <= nlane <= 3 and len(self.lh) == nlane

    def __repr__(self):
        return f"<Config {self.name}: {self.nlane} lanes, fifo lh {self.lh}, p5={self.p5}>"


P5 = Config(3, [2, 2, 2], True, "p5")                # the candidate
P5_TWO = Config(2, [2, 2], True, "p5two")            # its two-lane fallback
P4_COMPAT = Config(2, [2, 1], False, "p4")           # exactly P4
P4_ON_P5 = Config(2, [2, 1], True, "p4onp5", conform=False)   # P4's shape, the P5 mechanisms present but unused
P4_ON_P5_C = Config(2, [2, 1], True, "p4onp5c")      # the same with the two conformance fixes on
P5_FIFO21 = Config(3, [2, 1, 2], True, "p5fifo21")    # three lanes, lane 1 with P4's 2 + 2-word FIFO (for comparisons)
CONFIGS = {c.name: c for c in (P5, P5_TWO, P4_COMPAT, P4_ON_P5, P4_ON_P5_C, P5_FIFO21)}


def default_config():
    """The configuration a Chip gets when none is given: environment variable KAIROS_CONFIG
    (p5, p5two, p4, p4onp5), default p5."""
    return CONFIGS[_os.environ.get("KAIROS_CONFIG", "p5")]


NLANES = default_config().nlane      # of the default configuration (kept for old code; prefer chip.cfg.nlane)
# What each lane has in the default configuration at reset (lane 0 owns every helper unit).
LANE_CFG = [dict(lh=default_config().lh[i], crc=int(i == 0), edge=int(i == 0), slot=int(i == 0),
                 manrx=int(i == 0), match=int(i == 0), adopt=int(i == 0)) for i in range(NLANES)]
PINMASK = 0xFF00FFFF    # pins a lane can write: 0-15 (pads) and 24-31 (virtual)

R_ID, R_CTRL, R_FSTAT, R_FDEBUG, R_FLEVEL, R_IRQ, R_IRQ_FORCE, R_INTE = range(8)
R_TIME, R_PADS_IN, R_PADS_OUT, R_PADS_OE, R_VERSION, R_CSTAT = 8, 9, 10, 11, 12, 13
R_PINCFG, R_CELL, R_LANE, LANE_STRIDE, R_IMEM, R_MEM = 0x010, 0x020, 0x040, 0x20, 0x100, 0x400
# Shadow-execution monitor (see CHANGES.md / docs/SHADOW.md)
R_SHMASK, R_SHCTRL, R_ADOPT, R_SHSTAT, R_SHTIME, R_SHPINS, R_SHPC = range(0x014, 0x01B)
R_HOWN = 0x01C          # P5: owner lane of each helper unit, 2 bits each: [1:0] crc [3:2] edge [5:4] slot
#                         [7:6] manrx [9:8] match. A field written with a lane number that does not exist
#                         keeps its old value. Reset 0: lane 0 owns everything.
CTRL_CORE = 1 << NLANES # CTRL bit nlane of the default configuration: the core runs (prefer chip.ctrl_core)
# CSTAT: [0] run [1] halted [2] illegal instruction [3] LATE [4] MEMERR (write 1 to clear)
#        [5] a host memory access is waiting [6] the read-ahead word is there [24:16] pc (word)
CS_RUN, CS_HALTED, CS_ILLEGAL, CS_LATE, CS_MEMERR, CS_PENDING, CS_RDVALID = 1, 2, 4, 8, 16, 32, 64

L_TXF, L_RXF, L_CLKDIV, L_EXECCTRL, L_SHIFTCTRL, L_ADDR, L_INSTR, L_PINCTRL = range(8)
L_XCTRL, L_STATUS, L_X, L_Y, L_ISR, L_OSR, L_EDGE = range(8, 15)
L_CRC, L_POLY, L_CRCCFG, L_CHECK, L_MASK, L_MATCH, L_TMO, L_ALARM, L_CODER, L_CODERCFG = \
    range(0x10, 0x1A)
L_OUTMASK, L_SETMASK, L_SSMASK = 0x1A, 0x1B, 0x1C
# P5 lane registers. 0x1D bits 22:0 are those of the RTL prototype (lean_lane_rtl V4):
L_XCTRL2 = 0x1D         # [4:0] resync pin [5] rising edge [6] falling edge [7] anchor [8] track
#                         [13:9] ev0 pin [14] rise [15] fall   [20:16] ev1 pin [21] rise [22] fall
#                         model only: [23] OUT_STICKY [24] INLINE_OUT_EN [29:25] OUT_EN_SEL
#                         [30] TRACKX: with track, the experimental rule instead of the plain restart
L_EVVEC = 0x1E          # model only: [7:0] event vector [8] ev0 takes the vector [9] ev1 takes the vector
#                         The link register LR is read in ADDR (0x05) bits 23:16, as in the RTL.
X2_MASK = 0x7FFFFFFF
X2_EVENTS = 0x0060C1E0  # any of: resync edge or mode, ev0 edge, ev1 edge

# condition codes
C_PIO, C_XEQY, C_XLTY, C_MATCH, C_CRCOK, C_NEXTBIT, C_TXEMPTY, C_RXFULL = range(8)
C_ISRFULL, C_STUFFDUE, C_ALARM, C_TIMEOUT, C_STUFFERR, C_BITERR, C_MANIDLE, C_EDGE = range(8, 16)
C_IRQ0, C_PIN0 = 16, 24
C2_SHFAIL = 1           # second condition table (instruction word bit 28): 1 = shfail
C2_EV0, C2_EV1 = 2, 3   # P5: the two sticky event latches (reading clears)

# P5 extended class (instruction word bit 31), the layout of the RTL prototype V4:
#   [30:27] xop  [25:24] r  [23:16] k  [15:13] m  [12:8] side-set / delay  [7:0] a
(X_LD, X_ST, X_LDB, X_STB, X_AND, X_OR, X_XOR, X_SHL, X_SHR, X_LI, X_LIH, X_CALL, X_RET, X_MVLR,
 X_ADD, X_SUB) = range(16)
XREG = ("x", "y", "isr", "osr")


def rev32(v):
    return int(f"{v & M32:032b}"[::-1], 2)


def rotl(v, n):
    n &= 31
    v &= M32
    return ((v << n) | (v >> (32 - n))) & M32 if n else v


def sx32(v):
    v &= M32
    return v - (1 << 32) if v >> 31 else v


def nmask(n):
    return M32 if n >= 32 else (1 << n) - 1


from .rv.model import Core as RvCore  # noqa: E402


class Lane:
    def __init__(self, chip, n, lh=2, p5=True, conform=None):
        self.chip, self.n, self.bank = chip, n, n
        self.p5 = p5
        self.conform = p5 if conform is None else conform
        # the helper units this lane owns now (set_owned); "adopt" (shadow adoption) is lane 0's
        self.feat = dict(lh=lh, crc=0, edge=0, slot=0, manrx=0, match=0, adopt=int(n == 0))
        self.fifo_h = 1 << lh                       # FIFO words per direction
        self.absent = set()
        self.set_owned()
        self.tx, self.rx = [], []
        self.reset()

    def set_owned(self, **units):
        """Record which helper units this lane owns. The registers of a unit the lane does not
        own keep their reset values in this lane and ignore its writes."""
        self.feat.update(units)
        self.absent = set()
        if not self.feat["crc"]:
            self.absent |= {"crc", "check", "poly", "crccfg"}
        if not self.feat["match"]:
            self.absent |= {"mask", "match"}
        if not self.feat["slot"]:
            self.absent |= {"alarm"}

    def reset(self):
        self.clkdiv, self.execctrl, self.shiftctrl, self.pinctrl = 1 << 16, 31 << 12, 3 << 18, 5 << 26
        self.xctrl = 0
        self.outmask = self.setmask = self.ssmask = 0
        self.ir, self.fetch_busy = 0, True
        self.crc, self.poly, self.crccfg, self.check = 0, 0, 31, 0
        self.mask, self.match, self.tmo, self.alarm = M32, 0, 0, 0
        self.coder, self.codercfg = 0, 6
        self.pc, self.x, self.y, self.isr, self.osr, self.isc, self.osc = 0, 0, 0, 0, 0, 0, 32
        self.delay, self.exec_pending, self.exec_instr = 0, False, 0
        self.stalled, self.irq_waiting = False, False
        self.tmo_active, self.tmo_cnt, self.epc = False, 0, 0
        self.f_tmo = self.f_stuff = self.f_bp = self.f_late = self.f_edge = self.f_manovf = False
        self.edge_pol, self.edge_ts, self.edge_prev = 0, 0, 0
        self.bp_skip = False
        self.div_ctr, self.div_frac = 0, 0
        self.slot_valid, self.slot_set, self.slot_val, self.slot_dir = False, False, 0, False
        self.man_t, self.man_prev, self.man_lock, self.man_buf = 0, 0, False, []
        self.tx, self.rx = [], []
        # P5
        self.xctrl2, self.lr = 0, 0
        self.evvec, self.ev_fired = 0, 0            # event vector; latches that have taken it and were not read since
        self.f_ev0 = self.f_ev1 = False             # sticky event latches
        self.ev_hit = 0                             # event edges seen in the clock just simulated
        self.frozen = False                         # resync "anchor": no ticks until the selected edge
        self.m_bub = False                          # the tick after a load or store is an empty one
        self.m_cap = None                           # (register, word): a load's word, written in the next clock
        self.st_pin = self.st_dir = None            # OUT_STICKY: the latest OUT/SET write (mask, value)
        self.n_exec = 0                             # statistics: ticks in which an instruction completed

    def restart(self):
        self.isr, self.osr, self.isc, self.osc, self.delay = 0, 0, 0, 32, 0
        self.exec_pending = self.stalled = self.irq_waiting = self.tmo_active = False
        self.slot_valid = False
        self.coder &= ~(1 << 13)
        self.frozen = False
        self.m_bub = False
        self.st_pin = self.st_dir = None

    # ---- fields -------------------------------------------------------------------
    def caps(self):
        jrx, jtx = self.shiftctrl >> 31 & 1, self.shiftctrl >> 30 & 1
        h = self.fifo_h
        if jtx and not jrx:
            return 2 * h, 0
        if jrx and not jtx:
            return 0, 2 * h
        return h, h

    def thresh(self, pull):
        t = (self.shiftctrl >> (25 if pull else 20)) & 0x1F
        return t or 32

    def crc_mask(self):
        return (M32 << (31 - (self.crccfg & 0x1F))) & M32

    def crc_out(self):
        v = self.crc
        if self.crccfg >> 6 & 1:
            v ^= self.crc_mask()
        return rev32(v) if self.crccfg >> 5 & 1 else v

    def crc_next(self, crc, bit):
        fb = (crc >> 31 & 1) ^ (bit & 1)
        crc = (crc << 1) & M32
        if fb:
            crc ^= self.poly
        return crc & self.crc_mask()

    def run_len(self):
        return self.codercfg & 7 or 8

    def flags(self):
        return (self.f_tmo | self.f_stuff << 1 | self.f_bp << 2 | self.f_edge << 3 |
                self.edge_pol << 4 | self.f_late << 5 | self.slot_valid << 6 | (not self.man_lock) << 7)

    def status_word(self):
        return (self.stalled | self.f_tmo << 1 | self.f_stuff << 2 | self.f_bp << 3 |
                self.exec_pending << 4 | self.f_late << 5 | self.f_edge << 6 | self.edge_pol << 7 |
                self.slot_valid << 8 | self.f_manovf << 9 | self.fetch_busy << 11 | self.frozen << 13 |
                self.f_ev0 << 14 | self.f_ev1 << 15 | self.isc << 16 | self.osc << 24)

    def tmo_vector(self):
        return self.xctrl & 0xFF

    def wrap(self):
        """(top, bottom) as 8-bit addresses."""
        e = self.execctrl
        return (e >> 12 & 0x1F) | (e >> 20 & 7) << 5, (e >> 7 & 0x1F) | (e >> 17 & 7) << 5

    # ---- one tick ----------------------------------------------------------------------
    def tick(self, v, eff):
        """One lane tick. v: start-of-cycle view. eff: effects on shared state."""
        if self.coder >> 13 & 1:                       # Manchester second half
            val = self.coder >> 14 & 1
            eff["man"] = (self.outmask, rotl(val | (val ^ 1) << 1, self.pinctrl & 0x1F) & self.outmask)
            self.coder &= ~(1 << 13)
        if self.m_bub:
            # The tick after a load or store is empty (the program store's output was the data word,
            # not an instruction). A pending delay does not count in it. A breakpoint at the PC halts.
            self.m_bub = False
            if (not self.delay and not self.exec_pending and self.xctrl >> 16 & 1
                    and self.pc == (self.xctrl >> 8 & 0xFF) and not self.bp_skip and not v["step"]):
                eff["halt"] = True
                self.f_bp = True
                return
            self._bg_refill(eff, "mcap" in eff)     # no background refill in the clock a load is written
            return
        if self.delay:
            self.delay -= 1
            self._bg_refill(eff, None)
            return
        from_exec = self.exec_pending
        if (not from_exec and self.xctrl >> 16 & 1 and self.pc == (self.xctrl >> 8 & 0xFF)
                and not self.bp_skip and not v["step"]):
            eff["halt"] = True
            self.f_bp = True
            return
        instr = self.exec_instr if from_exec else self.ir
        E, op, ds, arg = instr >> 16 & 0xFF, instr >> 13 & 7, instr >> 8 & 0x1F, instr & 0xFF
        evv = (self.f_ev0 | self.f_ev1 << 1) & (self.evvec >> 8) & 3     # CHARACTERISATION: the RTL's rule
        F = instr >> 24 & 0xFF
        sscount, side_en = self.pinctrl >> 29 & 7, self.execctrl >> 30 & 1
        delay = ds
        if sscount:
            ssf = ds >> (5 - sscount)
            delay = ds & ((1 << (5 - sscount)) - 1)
            on, val, nss = (ssf >> (sscount - 1) & 1, ssf & ((1 << (sscount - 1)) - 1), sscount - 1) \
                if side_en else (1, ssf, sscount)
            if on and nss:
                base = self.pinctrl >> 10 & 0x1F
                eff["ss"] = (self.ssmask, rotl(val, base) & self.ssmask, self.execctrl >> 29 & 1)
        ex = Exec(self, v, instr, E, op, arg, F)
        xcls = self.p5 and instr >> 31 & 1          # P5 extended class
        if xcls:
            ex.run_ext(instr)
            touches_osr = (instr >> 24 & 3) == 3    # (the RTL's rule: register field = osr)
            stallable = False
        else:
            ex.run()
            touches_osr = op == 3 or (op == 4 and arg & 0x80) or \
                (op == 5 and not E >> 3 & 7 and not F >> 3 & 1 and (arg >> 5 & 7) == 7)
            stallable = op in (1, 2, 3, 4, 5, 6)
        if evv:
            # RTL (chip A) event vector: the instruction about to issue is abandoned, as a stall
            # that ends at once: its side-set is applied (already in eff), a T instruction counts its
            # timeout, a TX/RX stall flag is raised if it would have stalled; PC = EVVEC, EPC = PC;
            # the enabled latches are cleared (an edge in this clock wins).
            if ex.stall:
                for k in ("txstall", "rxstall"):
                    if ex.stall_fx.get(k):
                        eff[k] = True
            if stallable and E >> 7 & 1:
                cnt = (self.tmo_cnt - 1) & 0xFFFF if self.tmo_active else self.tmo & 0xFFFF
                if cnt == 0:
                    self.f_tmo = True
            self.epc = self.pc
            self.pc = self.evvec & 0xFF
            self.tmo_active = self.stalled = self.exec_pending = self.irq_waiting = False
            self.bp_skip = False
            if evv & 1:
                self.f_ev0 = False
            if evv & 2:
                self.f_ev1 = False
            self._bg_refill(eff, touches_osr)
            return
        if ex.stall:
            self.stalled = True
            ex.stall_effects(eff)
            if stallable and E >> 7 & 1:
                if not self.tmo_active:
                    self.tmo_active, self.tmo_cnt = True, self.tmo & 0xFFFF
                else:
                    self.tmo_cnt = (self.tmo_cnt - 1) & 0xFFFF
                if self.tmo_cnt == 0:
                    eff.pop("irq_wait_start", None)
                    eff.pop("irq_set", None)
                    self.f_tmo = True
                    self.epc = self.pc
                    self.pc = self.tmo_vector()
                    self.tmo_active = self.stalled = self.exec_pending = self.irq_waiting = False
                    self.bp_skip = False
            self._bg_refill(eff, touches_osr)
            return
        ex.commit(eff)
        self.n_exec += 1
        if ex.x_mem:
            self.m_bub = True                       # ld/st/ldb/stb: the next tick is empty (one extra tick)
        if ex.pull_loaded and self.xctrl2 >> 7 & 1:
            self.frozen = True                      # resync anchor: a PULL that loads the OSR freezes the lane
        self.stalled = self.tmo_active = False
        self.bp_skip = False
        if ex.new_exec is not None:
            self.exec_pending, self.exec_instr = True, ex.new_exec
        else:
            self.exec_pending = False
            self.delay = delay
        if ex.jump is not None:
            self.pc = ex.jump & 0xFF
        elif not from_exec:
            top, bot = self.wrap()
            if self.pc == top:
                self.pc = bot
            elif self.xctrl >> 25 & 1:      # PC5: count modulo 32 inside the page, as PIO's 5-bit PC does
                self.pc = (self.pc & 0xE0) | ((self.pc + 1) & 0x1F)
            else:
                self.pc = (self.pc + 1) & 0xFF
        self._bg_refill(eff, touches_osr)

    def next_pc(self):
        """The address the PC takes after the instruction at PC (wrap and PC5 included)."""
        top, bot = self.wrap()
        if self.pc == top:
            return bot
        if self.xctrl >> 25 & 1:
            return (self.pc & 0xE0) | ((self.pc + 1) & 0x1F)
        return (self.pc + 1) & 0xFF

    def _bg_refill(self, eff, touches_osr):
        """RP2040 autopull: on ticks that do not execute OUT, PULL or MOV OSR,
        an empty OSR is refilled from the TX FIFO in the background."""
        if touches_osr or not (self.shiftctrl >> 17 & 1) or self.osc < self.thresh(True) or not self.tx:
            return
        self.osr, self.osc = self.tx[0], 0
        eff["pop"] = True


class Exec:
    """Evaluates one instruction. Lane state changes only on commit, so a
    stalled instruction has no effect apart from its side-set."""

    def __init__(self, lane, v, instr, E, op, arg, F=0):
        self.l, self.v, self.E, self.op, self.arg, self.F = lane, v, E, op, arg, F
        self.stall = False
        self.jump = None
        self.new_exec = None
        self.upd = {}
        self.fx = {}
        self.stall_fx = {}
        self.x_mem = False              # a load or store went to the memory
        self.pull_loaded = False        # a PULL wrote the OSR

    # ---- P5 extended class -----------------------------------------------------------------
    def run_ext(self, w):
        """An instruction word with bit 31 set (see ENCODING.md; the layout and the rules are those
        of the RTL prototype V4). Only a load or store can stall: while the host writes the lane's
        memory in the same clock."""
        l = self.l
        xop, reg = w >> 27 & 15, XREG[w >> 24 & 3]
        k, m, a = w >> 16 & 0xFF, w >> 13 & 7, w & 0xFF
        dst = "y" if w >> 24 & 1 else "x"           # destination of the arithmetic and shift group

        def load(val):
            self.put(reg, val & M32)
            if reg == "isr":
                self.put("isc", 0)
            if reg == "osr":
                self.put("osc", 0)

        def operand():
            if m >> 2 & 1:
                return k << 8 | a                   # a 16-bit constant
            return (l.osr if a & 1 else l.isr) if a & 4 else (l.x if a & 1 else l.y)
        if xop <= X_STB:
            if self.v.get("pm_host"):
                self.stall = True                   # the memory's port is the host's in this clock: wait
                return
            byte = xop in (X_LDB, X_STB)
            base = l.x if (m & 3) == 1 else l.y if (m & 3) == 2 else 0
            ea = (base + ((a & 3) << 8 | k)) & 0x3FF if byte else ((base + k) & 0xFF) << 2
            wa, sh = ea >> 2, 8 * (ea & 3) if byte else 0
            self.x_mem = True
            if xop in (X_LD, X_LDB):
                self.fx["memr"] = (wa, byte, sh, reg)       # the word is written to REG in the next clock
            else:
                val = getattr(l, reg)
                self.fx["memw"] = (wa, (val & 0xFF) << sh, 0xFF << sh) if byte else (wa, val, M32)
        elif xop in (X_AND, X_OR, X_XOR, X_ADD, X_SUB):
            cur, src = getattr(l, dst), operand()
            self.put(dst, (cur & src) if xop == X_AND else (cur | src) if xop == X_OR else
                     (cur ^ src) if xop == X_XOR else (cur + src) & M32 if xop == X_ADD else (cur - src) & M32)
        elif xop in (X_SHL, X_SHR):
            cur, n = getattr(l, dst), a & 0x1F
            self.put(dst, 0 if n == 0 else (cur << n) & M32 if xop == X_SHL else cur >> n)   # a count of 0 means 32
        elif xop == X_LI:
            load(k << 8 | a)
        elif xop == X_LIH:
            load((getattr(l, reg) & 0xFFFF) | (k << 8 | a) << 16)
        elif xop == X_CALL:
            self.put("lr", l.pc if l.exec_pending else l.next_pc())
            self.jump = a
        elif xop == X_RET:
            self.jump = l.lr
        elif xop == X_MVLR:
            if m & 1:
                self.put("lr", l.y & 0xFF)
            else:
                self.put("y", l.lr)

    def get(self, k):
        return self.upd.get(k, getattr(self.l, k))

    def put(self, k, val):
        self.upd[k] = val

    def commit(self, eff):
        for k, val in self.upd.items():
            if k not in self.l.absent:
                setattr(self.l, k, val)
        for k, val in self.fx.items():
            if k in ("irq_set", "irq_clr", "clr_flags"):
                eff[k] = eff.get(k, 0) | val
            else:
                eff[k] = val

    def stall_effects(self, eff):
        for k, val in self.stall_fx.items():
            eff[k] = eff.get(k, 0) | val if k == "irq_set" else val

    def run(self):
        (self.op_jmp, self.op_wait, self.op_in, self.op_out, self.op_pushpull,
         self.op_mov, self.op_irq, self.op_set)[self.op]()

    # ---- helpers ------------------------------------------------------------------------
    def cond(self, code):
        l, v = self.l, self.v
        x, y = self.get("x"), self.get("y")
        inb = l.pinctrl >> 15 & 0x1F
        if code == C_XEQY:
            return x == y
        if code == C_XLTY:
            return x < y
        if code == C_MATCH:
            return (l.isr & l.mask) == l.match
        if code == C_CRCOK:
            return l.crc == l.check
        if code == C_NEXTBIT:
            return bool(l.osr & 1) if l.shiftctrl >> 19 & 1 else bool(l.osr >> 31)
        if code == C_TXEMPTY:
            return not l.tx
        if code == C_RXFULL:
            return len(l.rx) >= l.caps()[1]
        if code == C_ISRFULL:
            return l.isc >= l.thresh(False)
        if code == C_STUFFDUE:
            return max(l.coder >> 4 & 0xF, l.coder >> 8 & 0xF) >= l.run_len()
        if code == C_ALARM:
            return sx32(v["time"] - l.alarm) >= 0
        if code == C_TIMEOUT:
            self.fx["clr_flags"] = self.fx.get("clr_flags", 0) | (1 if l.f_tmo else 0)
            return l.f_tmo
        if code == C_STUFFERR:
            self.fx["clr_flags"] = self.fx.get("clr_flags", 0) | (2 if l.f_stuff else 0)
            return l.f_stuff
        if code == C_BITERR:
            return (l.coder >> 12 & 1) != (v["pins"] >> inb & 1)
        if code == C_MANIDLE:
            return not l.man_lock
        if code == C_EDGE:
            self.fx["clr_flags"] = self.fx.get("clr_flags", 0) | (8 if l.f_edge else 0)
            return l.f_edge
        if C_IRQ0 <= code < C_IRQ0 + 8:
            return bool(v["irq"] >> (code - C_IRQ0) & 1)
        if C_PIN0 <= code < C_PIN0 + 8:
            return bool(v["pins"] >> ((inb + code - C_PIN0) & 31) & 1)
        return False

    def cond2(self, code):
        """Second condition table (instruction word bit 28)."""
        l = self.l
        if code == C2_SHFAIL:
            return bool(self.v["shfail"])
        if code == C2_EV0 and l.p5:
            self.fx["clr_flags"] = self.fx.get("clr_flags", 0) | (16 if l.f_ev0 else 0)
            return l.f_ev0
        if code == C2_EV1 and l.p5:
            self.fx["clr_flags"] = self.fx.get("clr_flags", 0) | (32 if l.f_ev1 else 0)
            return l.f_ev1
        return False

    def irq_index(self, idx):
        i = idx & 7
        if (idx >> 3 & 3) == 2:
            i = (i & 4) | ((i + self.l.n) & 3)
        return i

    def pin_write(self, is_set, value, isdir):
        """Immediate write, or a timed write into the slot when AT is set.
        The value is rotated to the OUT (or SET) base and cut by the lane's
        OUTMASK (or SETMASK) register."""
        l = self.l
        base = (l.pinctrl >> 5 if is_set else l.pinctrl) & 0x1F
        m = l.setmask if is_set else l.outmask
        val = rotl(value, base) & PINMASK
        x2 = l.xctrl2
        if x2 >> 23 & 3:                            # P5: OUT_STICKY and/or INLINE_OUT_EN
            sk = "st_dir" if isdir else "st_pin"
            if x2 >> 24 & 1 and not is_set and not value >> (x2 >> 25 & 0x1F) & 1:
                # inline enable is 0: nothing is written; with OUT_STICKY the latest write is let go
                if x2 >> 23 & 1 and not self.E >> 6 & 1:
                    self.put(sk, None)
                return
            if x2 >> 23 & 1 and not self.E >> 6 & 1:
                self.put(sk, (m, val & m))
        if self.E >> 6 & 1 and l.feat["slot"]:     # without the slot `at` is ignored
            if l.slot_valid:
                self.stall = True
                return
            self.put("slot_valid", True)
            self.put("slot_set", bool(is_set))      # the mask is looked up when the slot fires
            self.put("slot_val", val)
            self.put("slot_dir", bool(isdir))
            return
        self.fx["dir" if isdir else "pin"] = (m, val & m)

    def pc_value(self, val):
        """The address a `mov pc` / `out pc` goes to. Conformance fix: with a 5-bit PC (XCTRL.PC5) only
        the low five bits are taken and the 32-word page is kept, as on real PIO."""
        l = self.l
        if l.conform and l.xctrl >> 25 & 1:
            return (l.pc & 0xE0) | (val & 0x1F)
        return val & 0xFF

    def src_pins(self):
        return rotl(self.v["pins"], -(self.l.pinctrl >> 15 & 0x1F))

    def src(self, s):
        return {0: self.src_pins(), 1: self.get("x"), 2: self.get("y"), 3: 0,
                6: self.get("isr"), 7: self.get("osr")}.get(s, 0)

    # ---- opcodes ------------------------------------------------------------------------
    def op_jmp(self):
        l, E, a = self.l, self.E, self.arg
        code = E & 0x1F
        if code == 0:
            c = a >> 5 & 7
            x, y = self.get("x"), self.get("y")
            if c == 0:
                t = True
            elif c == 1:
                t = x == 0
            elif c == 2:
                t = x != 0
                self.put("x", (x - 1) & M32)
            elif c == 3:
                t = y == 0
            elif c == 4:
                t = y != 0
                self.put("y", (y - 1) & M32)
            elif c == 5:
                t = x != y
            elif c == 6:
                t = bool(self.v["pins"] >> (l.execctrl >> 24 & 0x1F) & 1)
            else:
                t = l.osc < l.thresh(True)
        elif self.F >> 4 & 1:
            t = self.cond2(code)
        else:
            t = self.cond(code)
        if t ^ bool(E >> 5 & 1):
            self.jump = (self.F & 7) << 5 | a & 0x1F

    def op_wait(self):
        l, E, a, v = self.l, self.E, self.arg, self.v
        code = E & 0x1F
        if code:
            c = self.cond2(code) if self.F >> 4 & 1 else self.cond(code)
            self.stall = not (c ^ bool(E >> 5 & 1))
            if self.stall:
                self.fx.pop("clr_flags", None)
            return
        pol, s, idx = a >> 7 & 1, a >> 5 & 3, a & 0x1F
        if s == 0:
            ok = (v["pins"] >> idx & 1) == pol
        elif s == 1:
            ok = (v["pins"] >> (((l.pinctrl >> 15) + idx) & 31) & 1) == pol
        elif s == 2:
            f = self.irq_index(idx)
            ok = (v["irq"] >> f & 1) == pol
            if ok and pol:
                self.fx["irq_clr"] = 1 << f
        else:
            ok = (v["pins"] >> (((l.execctrl >> 24) + (idx & 3)) & 31) & 1) == pol
        self.stall = not ok

    def op_in(self):
        l, E, a, v = self.l, self.E, self.arg, self.v
        s, n = a >> 5 & 7, a & 0x1F or 32
        C, N, S, Mn = E >> 5 & 1, E >> 4 & 1, E >> 3 & 1, E >> 2 & 1
        data = v["time"] if s == 4 else l.edge_ts if s == 5 else self.src(s)
        coder = l.coder
        coded = n == 1 and (C or N or S or Mn)
        if n == 1 and Mn:
            if not l.man_buf:
                self.stall = True
                return
            data = l.man_buf[0]
            self.fx["man_pop"] = True
        if n == 1 and N:
            sbit = data & 1
            data = 1 if sbit == (coder >> 1 & 1) else 0
            coder = (coder & ~2) | sbit << 1
        if n == 1 and S:
            d = data & 1
            run, last = coder >> 8 & 0xF, coder >> 3 & 1
            mode = l.codercfg >> 3 & 1
            if run >= l.run_len():
                if d != (0 if mode == 0 else 1 - last):
                    self.put("f_stuff", True)
                run = 0 if mode == 0 else 1
                self.put("coder", (coder & ~0xF08) | run << 8 | d << 3)
                return
            run = (run + 1 if d else 0) if mode == 0 else (run + 1 if d == last else 1)
            coder = (coder & ~0xF08) | min(run, 15) << 8 | d << 3
        new_isc = min(32, l.isc + n)
        autopush = l.shiftctrl >> 16 & 1
        if autopush and new_isc >= l.thresh(False) and len(l.rx) >= l.caps()[1]:
            self.stall = True
            self.fx.pop("man_pop", None)
            self.stall_fx["rxstall"] = True
            return
        d = data & nmask(n)
        if n == 32:
            isr = d
        elif l.shiftctrl >> 18 & 1:
            isr = (l.isr >> n) | (d << (32 - n))
        else:
            isr = ((l.isr << n) | d) & M32
        if coded and C:
            self.put("crc", l.crc_next(l.crc, d))
        if coded:
            self.put("coder", coder)
        if autopush and new_isc >= l.thresh(False):
            self.fx["push"] = isr
            isr, new_isc = 0, 0
        self.put("isr", isr)
        self.put("isc", new_isc)

    def op_out(self):
        l, E, a = self.l, self.E, self.arg
        dest, n = a >> 5 & 7, a & 0x1F or 32
        C, N, S, Mn = E >> 5 & 1, E >> 4 & 1, E >> 3 & 1, E >> 2 & 1
        coded = n == 1 and (C or N or S or Mn)
        coder = l.coder
        osr, osc = l.osr, l.osc
        mode = l.codercfg >> 3 & 1
        stuffed = False
        if n == 1 and S:
            run, last = coder >> 4 & 0xF, coder >> 2 & 1
            if run >= l.run_len():
                stuffed = True
                data = 0 if mode == 0 else 1 - last
                coder = (coder & ~0xF4) | (0 if mode == 0 else 1) << 4 | data << 2
        if not stuffed:
            if l.shiftctrl >> 17 & 1 and osc >= l.thresh(True):
                if not l.tx:
                    self.stall = True
                    self.stall_fx["txstall"] = True
                    return
                osr, osc = l.tx[0], 0
                self.fx["pop"] = True
            if n == 32:
                data, osr = osr, 0
            elif l.shiftctrl >> 19 & 1:
                data, osr = osr & nmask(n), osr >> n
            else:
                data, osr = osr >> (32 - n), (osr << n) & M32
            osc = min(32, osc + n)
            ob = l.pinctrl & 0x1F
            if (l.feat.get("adopt") and dest == 0 and n == 1 and not E >> 1 & 1 and ob < 16
                    and self.v["adopt"] >> ob & 1):
                # shadow adoption: the data bit is the wire's, not the OSR's
                l.chip.n_adopt += (data ^ self.v["pins"] >> ob) & 1    # statistics only
                data = (data & ~1) | (self.v["pins"] >> ob & 1)
            if n == 1 and S:
                run, last = coder >> 4 & 0xF, coder >> 2 & 1
                run = (run + 1 if data else 0) if mode == 0 else (run + 1 if data == last else 1)
                coder = (coder & ~0xF4) | min(run, 15) << 4 | data << 2
            if coded and C:
                self.put("crc", l.crc_next(l.crc, data))
        value = data
        if coded:
            line = data & 1
            if Mn:
                pol = l.codercfg >> 4 & 1
                first = line ^ 1 ^ pol
                coder = (coder & ~(3 << 13)) | 1 << 13 | (first ^ 1) << 14
                line = first
            elif N:
                ltx = coder & 1
                if line == 0:
                    ltx ^= 1
                coder = (coder & ~1) | ltx
                line = ltx
            coder = (coder & ~(1 << 12)) | line << 12
            value = line | (line ^ 1) << 1
            self.put("coder", coder)
        self.put("osr", osr)
        self.put("osc", osc)
        if dest == 0:
            self.pin_write(False, value, False)
        elif dest == 1:
            self.put("x", value)
        elif dest == 2:
            self.put("y", value)
        elif dest == 4:
            self.pin_write(False, value, True)
        elif dest == 5:
            self.jump = self.pc_value(value)
        elif dest == 6:
            self.put("isr", value)
            self.put("isc", n)
        elif dest == 7:
            self.new_exec = value & 0xFFFF
        if self.stall:              # slot busy: undo nothing (nothing committed)
            self.fx.pop("pop", None)

    def op_pushpull(self):
        l, a = self.l, self.arg
        if a & 0x1F:
            return
        txcap, rxcap = l.caps()
        if a & 0x80:
            if a >> 6 & 1 and l.osc < l.thresh(True):
                return
            if l.shiftctrl >> 17 & 1 and l.osc == 0:
                return      # RP2040: with autopull on, PULL is a no-op while the OSR is full
            if not l.tx:
                if a >> 5 & 1:
                    self.stall = True
                    self.stall_fx["txstall"] = True
                    return
                self.put("osr", self.get("x"))
            else:
                self.put("osr", l.tx[0])
                self.fx["pop"] = True
            self.put("osc", 0)
            self.pull_loaded = True
        else:
            if a >> 6 & 1 and l.isc < l.thresh(False):
                return
            if len(l.rx) >= rxcap:
                if a >> 5 & 1:
                    self.stall = True
                    self.stall_fx["rxstall"] = True
                    return
                if l.conform:
                    self.fx["rxstall"] = True       # conformance: a non-blocking push that drops data sets RXSTALL
            else:
                self.fx["push"] = l.isr
            self.put("isr", 0)
            self.put("isc", 0)

    def op_mov(self):
        l, E, a, v = self.l, self.E, self.arg, self.v
        dest, mop, s = a >> 5 & 7, a >> 3 & 3, a & 7
        xd, xs = E >> 3 & 7, E & 7
        if s == 4:
            val = {0: l.crc_out(), 1: v["time"], 2: l.edge_ts, 3: l.check, 4: l.mask,
                   5: l.match, 6: l.alarm, 7: l.flags()}[xs]
        elif s == 5:
            sel, nn = l.execctrl >> 5 & 3, l.execctrl & 0x1F
            if sel == 0:
                val = M32 if len(l.tx) < nn else 0
            elif sel == 1:
                val = M32 if len(l.rx) < nn else 0
            else:
                val = M32 if v["irq"] >> (nn & 7) & 1 else 0
        else:
            val = self.src(s)
        if mop == 1:
            val = ~val & M32
        elif mop == 2:
            val = rev32(val)
        if self.F >> 3 & 1:                 # second destination table: empty, the instruction does nothing
            return
        if xd:
            if xd == 6 and l.slot_valid:
                self.stall = True
                return
            name = {1: "crc", 2: "check", 3: "mask", 4: "match", 5: "tmo", 6: "alarm", 7: "coder"}[xd]
            val &= {"crc": l.crc_mask(), "tmo": 0xFFFF, "coder": 0x7FFF}.get(name, M32)
            self.put(name, val)
            return
        regs = {1: "x", 2: "y"}
        if s != 4 and xs in (1, 2) and dest in regs:
            # ADD / SUB: the operand is X, Y, ISR or OSR as it is (source bits 2 and 0
            # choose; no invert or reverse), so that the adder does not wait for
            # the wide source multiplexer.
            opnd = (l.osr if s & 1 else l.isr) if s & 4 else (l.x if s & 1 else l.y)
            cur = self.get(regs[dest])
            val = (cur + opnd if xs == 1 else cur - opnd) & M32
            self.put(regs[dest], val)
            return
        if dest == 0:
            self.pin_write(False, val, False)
        elif dest in (1, 2):
            self.put(regs[dest], val)
        elif dest == 3:
            self.pin_write(False, val, True)
        elif dest == 4:
            self.new_exec = val & 0xFFFF
        elif dest == 5:
            self.jump = self.pc_value(val)
        elif dest == 6:
            self.put("isr", val)
            self.put("isc", 0)
        else:
            self.put("osr", val)
            self.put("osc", 0)

    def op_irq(self):
        l, a, v = self.l, self.arg, self.v
        f = self.irq_index(a & 0x1F)
        if a >> 6 & 1:
            self.fx["irq_clr"] = 1 << f
            return
        if a >> 5 & 1:
            if not l.irq_waiting:
                self.stall_fx["irq_set"] = 1 << f
                self.stall_fx["irq_wait_start"] = True
                self.stall = True
                return
            if v["irq"] >> f & 1:
                self.stall = True
                return
            self.put("irq_waiting", False)
            return
        self.fx["irq_set"] = 1 << f

    def op_set(self):
        l, E, a = self.l, self.E, self.arg
        dest, data = a >> 5 & 7, a & 0x1F
        if E >> 5 & 1:
            if dest in (1, 2):
                k = "x" if dest == 1 else "y"
                cur = self.get(k)
                self.put(k, (cur - data if E >> 4 & 1 else cur + data) & M32)
            return
        if dest == 0:
            self.pin_write(True, data, False)
        elif dest == 1:
            self.put("x", data)
        elif dest == 2:
            self.put("y", data)
        elif dest == 4:
            self.pin_write(True, data, True)


class Chip:
    def __init__(self, cfg=None):
        self.cfg = cfg = cfg if cfg is not None else default_config()
        self.nlane = NL = cfg.nlane
        self.lmask = (1 << NL) - 1              # one bit per lane
        self.ctrl_core = 1 << NL                # CTRL bit of the core
        self.imem = [[0] * PMEM_WORDS for _ in range(NL)]         # one private memory per lane
        self.mem = [0] * MEM_WORDS                                 # the core's memory
        self.core = RvCore(self.mem, share=True, nlane=NL, p5=cfg.p5)
        self.core.peek = self._core_peek
        self.core_xpc = 0                       # pc (word) of the instruction last sent to execute
        # host access to the core's memory: the waiting request, the read-ahead register
        self.mp_w = self.mp_r = False
        self.mp_addr = 0
        self.mp_take, self.mp_q = False, 0      # a host read was served in the previous cycle; its word
        self.mcap, self.mcap_v, self.memerr = 0, False, False
        self.lanes = [Lane(self, i, cfg.lh[i], cfg.p5, cfg.conform) for i in range(NL)]
        self.owner = {u: 0 for u in HELPERS}    # helper bank: the lane that owns each unit
        self.lanes[0].set_owned(**{u: 1 for u in HELPERS})
        self.pins_prev = 0                      # the pins as the engines saw them one clock earlier
        self.n_clk = 0                          # statistics: clocks simulated
        self.ctrl_en = 0
        self.irq = self.inte = self.time = self.fdebug = 0
        self.pin_out = self.pin_oe = 0          # logical pin registers (32 values, 8 enables)
        self.pad0 = (0, 0, 0)                   # (uo, uio_out, uio_oe) shown in the first half-cycle
        self.pincfg = [0, 0, 0, 0]
        self.cell = [[0, 0] for _ in range(NCELL)]
        self.cell_q = 0
        self.p1 = self.p2 = self.n2 = self.n3 = 0
        self.step_req = 0
        self.last_pins = 0
        # shadow monitor
        self.sh_mask = self.sh_ctrl = self.sh_adopt = 0
        self.sh_fail, self.sh_run = False, 0
        self.sh_time = self.sh_pins = self.sh_who = self.sh_pc = 0
        self.n_adopt = 0                        # statistics: adopted bits that differed from the OSR's
        self.sh_own = [0] * 16                  # last writer of pins 0-15
        self.wq1 = self.wq2 = ((0, 0, 0), (0, 0, 0))   # would-drive pads of the last two cycles
        self.trace = None                       # set to a list to record one line per lane tick

    # ---- helper bank ---------------------------------------------------------------------
    # One physical unit of each kind. Its registers are reached through the lane that owns it;
    # in every other lane they read as after reset and ignore writes (as a P4 lane without the
    # unit). Changing the owner moves the unit, state and all, to the new lane.
    _UNIT_STATE = {
        "crc": ("crc", "poly", "crccfg", "check"),
        "match": ("mask", "match"),
        "slot": ("alarm", "slot_valid", "slot_set", "slot_val", "slot_dir", "f_late"),
        "edge": ("edge_pol", "edge_ts", "edge_prev", "f_edge"),
        "manrx": ("man_t", "man_prev", "man_lock", "man_buf", "f_manovf"),
    }
    _UNIT_RESET = dict(crc=0, poly=0, crccfg=31, check=0, mask=M32, match=0, alarm=0, slot_valid=False,
                       slot_set=False, slot_val=0, slot_dir=False, f_late=False, edge_pol=0, edge_ts=0,
                       edge_prev=0, f_edge=False, man_t=0, man_prev=0, man_lock=False, f_manovf=False)

    def set_owner(self, unit, lane):
        old = self.owner[unit]
        if lane == old or not 0 <= lane < self.nlane:
            return
        a, b = self.lanes[old], self.lanes[lane]
        for k in self._UNIT_STATE[unit]:
            setattr(b, k, getattr(a, k))
            setattr(a, k, [] if k == "man_buf" else self._UNIT_RESET[k])
        if unit == "edge":                      # the unit's pin and edge selection: XCTRL[24:18]
            b.xctrl = (b.xctrl & ~0x01FC0000) | (a.xctrl & 0x01FC0000)
            a.xctrl &= ~0x01FC0000
        if unit == "manrx":                     # decoder enable and bit time: CODERCFG[5], [15:8]
            b.codercfg = (b.codercfg & ~0xFF20) | (a.codercfg & 0xFF20)
            a.codercfg &= ~0xFF20
        a.set_owned(**{unit: 0})
        b.set_owned(**{unit: 1})
        self.owner[unit] = lane

    def hown(self):
        return sum(self.owner[u] << (2 * i) for i, u in enumerate(HELPERS))

    def _core_peek(self, lane, sel):
        """What `pget` reads: lane state as it is during this clock."""
        if not 0 <= lane < self.nlane:
            return 0
        l = self.lanes[lane]
        if sel == 0:
            return l.x
        if sel == 1:
            return l.y
        if sel == 2:
            return l.isr
        if sel == 3:
            return l.osr
        if sel == 4:
            return l.isc | l.osc << 8
        if sel == 5:
            return l.pc
        if sel == 6:
            return l.lr
        if sel == 7:
            return self.ctrl_en >> lane & 1
        if sel == 8:
            return l.rx[0] if l.rx else 0
        if sel == 9:
            return l.status_word()
        return 0

    # ---- pins ----------------------------------------------------------------------------
    def cfg_bits(self, bit):
        m = 0
        for p in range(32):
            if self.pincfg[p >> 3] >> ((p & 7) * 4 + bit) & 1:
                m |= 1 << p
        return m

    def virt(self):
        """Virtual pins 24-31 as the lanes see them. A logic cell with VEN set
        replaces virtual pin 24+k by its (registered) output."""
        v = self.pin_out >> 24 & 0xFF
        for k, (w0, _) in enumerate(self.cell):
            if w0 >> 25 & 1:
                v = (v & ~(1 << k)) | (self.cell_q >> k & 1) << k
        return v ^ (self.cfg_bits(1) >> 24)

    def cells(self, bus):
        """Truth-table outputs of the four logic cells for a 32-bit pin bus."""
        comb = 0
        for k, (w0, w1) in enumerate(self.cell):
            idx = sum((bus >> (w0 >> (6 * j) & 0x1F) & 1) << j for j in range(4))
            comb |= (w1 >> idx & 1) << k
        return comb

    def pad_state(self, val, oe):
        """(uo, uio_out, uio_oe) for logical pin values and enables."""
        v = (val ^ self.cfg_bits(0)) & 0xFFFF
        od = self.cfg_bits(2) & 0xFF
        oe = (oe ^ self.cfg_bits(3)) & 0xFF     # P5: output-enable inversion at the pad (PINCFG bit 3)
        return (v >> 8, v & 0xFF & ~od, (oe & ~od) | (oe & od & ~v & 0xFF))

    def would(self):
        """Pads the engines mean to drive in both halves of the cycle."""
        return [self.pad0, self.pad_state(self.pin_out, self.pin_oe)]

    def outputs(self):
        """Pad outputs for both halves of the cycle: [(uo, uio_out, uio_oe), ...].
        Pins in SHMASK are withheld: a uo pad shows 0, a uio pad is not enabled."""
        m = self.sh_mask
        return [(uo & ~(m >> 8) & 0xFF, uio, oe & ~m & 0xFF) for uo, uio, oe in self.would()]

    def shadow_diff(self, w, s, inv):
        """Pins (0-15) whose wire sample s (24-bit synchronised raw) differs from the would-drive
        pads w = (uo, uio_out, uio_oe): uio k when driven, uo k against ui k."""
        m = self.sh_mask
        uo, uio, oe = w
        wire = s ^ inv
        return (m & 0xFF & oe & (uio ^ wire)) | ((m >> 8) & (uo ^ (wire >> 16)) & 0xFF) << 8

    # ---- host bus ----------------------------------------------------------------------------
    def read(self, addr):
        """Combinational read data for this cycle. Memory addresses return the
        read-ahead register: ask for the word with cycle(pre=True, pre_addr=...) first."""
        a = addr & 0xFFF
        if R_MEM <= a < R_MEM + MEM_WORDS:
            return self.mcap
        if a == R_SHMASK:
            return self.sh_mask
        if a == R_SHCTRL:
            return self.sh_ctrl
        if a == R_ADOPT:
            return self.sh_adopt
        if a == R_SHSTAT:
            return int(self.sh_fail) | self.sh_run << 8 | self.sh_who << 16
        if a == R_SHTIME:
            return self.sh_time
        if a == R_SHPINS:
            return self.sh_pins
        if a == R_SHPC:
            return self.sh_pc
        if a == R_CSTAT:
            c = self.core
            return ((self.ctrl_en >> self.nlane & 1) | c.halted << 1 | c.illegal << 2 | c.late << 3 |
                    self.memerr << 4 | (self.mp_w or self.mp_r) << 5 | self.mcap_v << 6 |
                    self.core_xpc << 16)
        if a == R_ID:
            return ID_VALUE
        if a == R_VERSION:
            return VERSION
        if a == R_CTRL:
            return self.ctrl_en
        if a == R_FSTAT:
            v = 0
            for i, l in enumerate(self.lanes):
                txc, rxc = l.caps()
                v |= (len(l.rx) >= rxc) << i | (not l.rx) << (8 + i)
                v |= (len(l.tx) >= txc) << (16 + i) | (not l.tx) << (24 + i)
            return v
        if a == R_FDEBUG:
            return self.fdebug
        if a == R_FLEVEL:
            return sum((len(l.tx) | len(l.rx) << 4) << (8 * i) for i, l in enumerate(self.lanes))
        if a == R_IRQ:
            return self.irq
        if a == R_INTE:
            return self.inte
        if a == R_TIME:
            return self.time
        if a == R_PADS_IN:
            return (self.p2 & 0xFFFFFF) | self.virt() << 24
        if a == R_PADS_OUT:
            return self.pin_out & PINMASK
        if a == R_PADS_OE:
            return self.pin_oe & 0xFF
        if self.cfg.p5:
            if a == R_HOWN:
                return self.hown()
            if R_IMEM <= a < R_IMEM + self.nlane * PMEM_WORDS:
                # P5 (model only): a lane's memory read back directly. An RTL needs a read-ahead
                # like the core memory's, because the lane uses the same port.
                return self.imem[(a - R_IMEM) // PMEM_WORDS][(a - R_IMEM) % PMEM_WORDS]
        if R_LANE <= a < R_LANE + self.nlane * LANE_STRIDE:
            l = self.lanes[(a - R_LANE) // LANE_STRIDE]
            o = (a - R_LANE) % LANE_STRIDE
            if o == L_RXF:
                return l.rx[0] if l.rx else 0
            if o == L_INSTR:
                return l.exec_instr if l.exec_pending else l.ir
            return {L_ADDR: l.pc | l.epc << 8 | l.lr << 16, L_STATUS: l.status_word(), L_X: l.x, L_Y: l.y,
                    L_ISR: l.isr, L_OSR: l.osr, L_EDGE: l.edge_ts, L_CRC: l.crc}.get(o, 0)
        return 0

    # ---- one clock ---------------------------------------------------------------------------
    def cycle(self, ui_in=0, uio_in=0, ui_in_n=None, uio_in_n=None,
              we=False, addr=0, wdata=0, rack=False, rreq=False, pre=False, pre_addr=0):
        """One clock period. ui_in/uio_in are the pad inputs sampled at the
        rising edge that ends the cycle; *_n are those sampled at the falling
        edge in the middle (default: the same). we/addr/wdata: host register
        write. rack: host finished reading addr (pops RXF). rreq: the host
        samples the read data of addr in the next cycle. pre/pre_addr: read
        ahead (asks for a word of the core's memory). Returns the pad outputs
        of both halves of the cycle."""
        outs = self.outputs()
        NL = self.nlane
        self.n_clk += 1
        if ui_in_n is None:
            ui_in_n = ui_in
        if uio_in_n is None:
            uio_in_n = uio_in
        T = self.time
        inv = self.cfg_bits(1) & 0xFFFFFF
        wd = self.would()
        mh = self.sh_mask >> 8 & 0xFF          # a withheld uo pin k reads ui k
        raw_p = ((uio_in & 0xFF) | (outs[1][0] | ui_in & mh) << 8 | (ui_in & 0xFF) << 16) ^ inv
        raw_n = ((uio_in_n & 0xFF) | (outs[0][0] | ui_in_n & mh) << 8 | (ui_in_n & 0xFF) << 16) ^ inv
        # shadow monitor: compare the samples of two cycles ago with what was meant then
        sh_pc0 = (self.core_xpc & 0x1FF) << 16 | self.lanes[1].pc << 8 | self.lanes[0].pc
        mm_a = self.shadow_diff(self.wq2[0], self.n3, inv)
        mm_b = self.shadow_diff(self.wq2[1], self.p2, inv)
        slack = self.sh_ctrl & 0xF
        run_a = min(self.sh_run + 1, 31) if mm_a else 0
        run_b = min(run_a + 1, 31) if mm_b else 0
        fa, fb = bool(mm_a) and run_a > slack, bool(mm_b) and run_b > slack
        sh_new = not self.sh_fail and (fa or fb)
        sh_irq = 1 << (self.sh_ctrl >> 4 & 7) if sh_new and self.sh_ctrl >> 7 & 1 else 0
        vv = self.virt()
        pins = (self.p2 & 0xFFFFFF) | vv << 24
        n3f = (self.n3 & 0xFFFFFF) | vv << 24
        comb = self.cells(pins)
        self.last_pins = pins
        view = {"pins": pins, "p2": pins, "n3": n3f, "irq": self.irq, "time": T, "step": False,
                "shfail": self.sh_fail, "adopt": self.sh_adopt}
        a = addr & 0xFFF
        in_lane = R_LANE <= a < R_LANE + NL * LANE_STRIDE
        a_lane, a_off = (a - R_LANE) // LANE_STRIDE, (a - R_LANE) % LANE_STRIDE
        in_mem = R_MEM <= a < R_MEM + MEM_WORDS
        # the host writes a lane's memory in this clock: that lane's load or store waits (pm_host)
        pm_host = (a - R_IMEM) // PMEM_WORDS if we and R_IMEM <= a < R_IMEM + NL * PMEM_WORDS else -1
        tx0 = [len(l.tx) for l in self.lanes]          # FIFO levels at the start of the cycle
        rx0 = [len(l.rx) for l in self.lanes]
        rxh0 = [l.rx[0] if l.rx else 0 for l in self.lanes]

        # the core: one cycle, on the state at the start of the cycle (it runs before the lanes
        # in this function only so that `pget` reads the lanes as they are at the start)
        core_run = bool(self.ctrl_en & self.ctrl_core)
        cev = {}
        if core_run:
            caps0 = [l.caps() for l in self.lanes]
            fl = self.irq << 8
            for i in range(NL):
                # FLAGS: lane 0 in bits 3:0, lane 1 in 7:4, lane 2 in 23:20 (15:8 are the IRQ flags, 16 is LATE)
                fl |= ((rx0[i] > 0) | (tx0[i] < caps0[i][0]) << 1 | (tx0[i] == 0) << 2 |
                       (rx0[i] >= caps0[i][1]) << 3) << (20 if i == 2 else 4 * i)
            cev = self.core.step(
                pins=pins, flags=fl,
                rx_valid=[rx0[i] > 0 for i in range(NL)], rx_data=rxh0,
                tx_full=[tx0[i] >= caps0[i][0] for i in range(NL)],
                tx_afull=[tx0[i] + 1 == caps0[i][0] for i in range(NL)],
                outw=(self.pin_out & 0xFF00FFFF) | (self.pin_oe & 0xFF) << 16)
            if "sent" in cev:
                self.core_xpc = cev["sent"]
        else:
            self.core.idle(pins)
        self.last_cev = cev             # for tests and traces

        effs = [{} for _ in self.lanes]
        halts = 0
        for i, l in enumerate(self.lanes):
            eff = effs[i]
            l.frozen0 = l.frozen                    # the anchor flop's value during this cycle
            if l.m_cap is not None:                 # the word a load read in the previous clock
                eff["mcap"], l.m_cap = l.m_cap, None
            # timed-write slot (runs every cycle)
            if l.slot_valid:
                d = sx32(T + 2 - (l.alarm & ~1))
                if d >= 0:
                    m = l.setmask if l.slot_set else l.outmask
                    eff["slot"] = (m, l.slot_val & m, l.slot_dir, l.alarm & 1)
                    if d > 0:
                        eff["late"] = True
            en, step = self.ctrl_en >> i & 1, self.step_req >> i & 1
            run, half = False, 0
            if l.fetch_busy:
                # The program store was written in the previous cycle, so its
                # output is not the instruction at PC: the lane (divider
                # included) holds for this one cycle.
                eff["half"] = 0
                continue
            if en:
                if l.div_ctr == 0:
                    phase = l.div_frac
                    s = l.div_frac + (l.clkdiv >> 8 & 0xFF)
                    l.div_frac = s & 0xFF
                    l.div_ctr = ((l.clkdiv >> 16 & 0xFFFF) or 0x10000) - 1 + (s >> 8)
                    if not l.frozen0:               # a frozen lane (anchor) gets no divider ticks
                        run = True
                        half = int(bool(l.xctrl >> 17 & 1) and phase >= 128)
                else:
                    l.div_ctr -= 1
            if run or step or (not en and l.exec_pending):
                v2 = dict(view)
                v2["step"] = bool(step)
                v2["pm_host"] = pm_host == i
                if self.trace is not None:
                    self.trace.append(self._trace_line(i, l))
                l.tick(v2, eff)
                if eff.get("halt"):
                    halts |= 1 << i
            eff["half"] = half

        # merge pin effects: per lane slot < Manchester < instruction < side-set;
        # then lane 0 < lane 1 < core < logic cells
        po, poe = self.pin_out, self.pin_oe & 0xFF
        hv_w = ho_w = 0                 # pins whose last write this cycle lands half a cycle late
        own = list(self.sh_own)
        irq_set = irq_clr = 0
        fd_events = fd_clear = 0
        for i, eff in enumerate(effs):
            h = eff["half"]
            writes = []
            if "slot" in eff:
                m, val, isdir, sh = eff["slot"]
                writes.append((isdir, m, val, sh))
            if "man" in eff:
                writes.append((False, eff["man"][0], eff["man"][1], h))
            l = self.lanes[i]
            if l.xctrl2 >> 23 & 1:              # OUT_STICKY: the latest OUT/SET write is asserted every clock
                if l.st_pin is not None:
                    writes.append((False, l.st_pin[0], l.st_pin[1], 0))
                if l.st_dir is not None:
                    writes.append((True, l.st_dir[0], l.st_dir[1], 0))
            if "pin" in eff:
                writes.append((False, eff["pin"][0], eff["pin"][1], h))
            if "dir" in eff:
                writes.append((True, eff["dir"][0], eff["dir"][1], h))
            if "ss" in eff:
                m, val, isdir = eff["ss"]
                writes.append((bool(isdir), m, val, h))
            for isdir, m, val, hh in writes:
                for p in range(16):
                    if (m >> p & 1) and (not isdir or p < 8):
                        own[p] = i
                if isdir:
                    m &= 0xFF
                    poe = (poe & ~m) | (val & m)
                    ho_w = (ho_w & ~m) | (m if hh else 0)
                else:
                    m &= PINMASK
                    po = (po & ~m) | (val & m)
                    hv_w = (hv_w & ~m) | (m if hh else 0)
            irq_set |= eff.get("irq_set", 0)
            irq_clr |= eff.get("irq_clr", 0)
            if eff.get("txstall"):
                fd_events |= 1 << (24 + i)
            if eff.get("rxstall"):
                fd_events |= 1 << i
        if "pw" in cev:                 # the core writes whole cycles only
            m, val = cev["pw"]
            for p in range(16):
                if m >> p & 1 or (p < 8 and m >> (16 + p) & 1):
                    own[p] = 2
            mo = (m >> 16) & 0xFF
            poe = (poe & ~mo) | ((val >> 16) & mo)
            ho_w &= ~mo
            m &= PINMASK
            po = (po & ~m) | (val & m)
            hv_w &= ~m
        if "irq" in cev:
            irq_set |= cev["irq"][0]
            irq_clr |= cev["irq"][1]
        # A logic cell that overrides a pad writes its truth-table output to
        # that pin every cycle, with priority over everybody (higher cell wins).
        for k, (w0, _) in enumerate(self.cell):
            if w0 >> 26 & 1 and (w0 >> 27) < 16:
                p = w0 >> 27
                po = (po & ~(1 << p)) | (comb >> k & 1) << p
                hv_w &= ~(1 << p)
                own[p] = 3

        # lane-local state that is updated at the end of the cycle
        for i, (l, eff) in enumerate(zip(self.lanes, effs)):
            if "slot" in eff:
                l.slot_valid = False
            if eff.get("late"):
                l.f_late = True
            if eff.get("irq_wait_start"):
                l.irq_waiting = True
            clr = eff.get("clr_flags", 0)
            if clr & 1:
                l.f_tmo = False
            if clr & 2:
                l.f_stuff = False
            if eff.get("man_pop"):
                l.man_buf.pop(0)
            if eff.get("pop"):
                l.tx.pop(0)
            if "push" in eff:
                l.rx.append(eff["push"])
            if "mcap" in eff:                       # a load: the register is written one clock after its tick
                reg, val = eff["mcap"]
                setattr(l, reg, val)
                if reg == "isr":
                    l.isc = 0
                elif reg == "osr":
                    l.osc = 0
            # edge unit
            self._edge_unit(l, T, pins, n3f, clr & 8)
            # Manchester decoder
            self._man_decoder(l, pins, n3f)
            # P5: event latches and the resynchronising divider
            if clr & 16:
                l.f_ev0 = False
                l.ev_fired &= ~1
            if clr & 32:
                l.f_ev1 = False
                l.ev_fired &= ~2
            if l.xctrl2 & X2_EVENTS:
                self._lane_events(l, i, pins, n3f)
            else:
                l.ev_hit = 0
            if "memw" in eff:                   # the lane's own store (st, stb)
                wa, val, bm = eff["memw"]
                self.imem[i][wa] = (self.imem[i][wa] & ~bm & M32) | (val & bm)
            if "memr" in eff:                   # the lane's own load (ld, ldb): read now, written next clock
                wa, byte, sh, reg = eff["memr"]
                l.m_cap = (reg, (self.imem[i][wa] >> sh) & 0xFF if byte else self.imem[i][wa])

        # the core's FIFO accesses. A push by the core wins over a push by the host in
        # the same cycle; a pop by both takes one word.
        host_rxpop = rack and in_lane and a_off == L_RXF
        host_txpush = we and in_lane and a_off == L_TXF
        core_pushed = [False] * NL
        core_pop = cev.get("pop", [])
        if "push" in cev and cev["push"][0] < NL:
            k, val = cev["push"]
            core_pushed[k] = True
            if tx0[k] < self.lanes[k].caps()[0]:
                self.lanes[k].tx.append(val & M32)
            else:
                fd_events |= 1 << (16 + k)
        for i, l in enumerate(self.lanes):
            if rx0[i] > 0 and (i in core_pop or (host_rxpop and a_lane == i)):
                l.rx.pop(0)
            elif rx0[i] == 0 and host_rxpop and a_lane == i:
                fd_events |= 1 << (8 + i)

        # host access to the core's memory: served in a cycle the core leaves free
        busy = bool(cev.get("busy"))
        g_w, g_r = self.mp_w and not busy, self.mp_r and not busy
        mcap_v0, took = self.mcap_v, self.mp_take
        if took:
            self.mcap, self.mcap_v = self.mp_q, True
        self.mp_take = g_r
        if g_w:
            self.mem[self.mp_addr] = wdata & M32
            self.mp_w = False
        if g_r:
            self.mp_q = self.mem[self.mp_addr]
            self.mp_r = False
        left = self.mp_w or self.mp_r          # a request that is still waiting
        if we and self.mp_w:                    # the data of a waiting write is gone
            self.mp_w = False
            self.memerr = True
        if we and in_mem:
            self.mp_w, self.mp_r, self.mp_addr = True, False, a - R_MEM
            if left:
                self.memerr = True
        elif pre and R_MEM <= (pre_addr & 0xFFF) < R_MEM + MEM_WORDS:
            self.mp_r, self.mp_w, self.mp_addr = True, False, (pre_addr & 0xFFF) - R_MEM
            self.mcap_v = False
            if left:
                self.memerr = True
        if rreq and in_mem and not (took or mcap_v0):      # sampled before the word was there
            self.memerr = True
        if not core_run:
            self.core.reset()                   # run = 0 holds the core in reset

        # host access
        host_set = host_clr = 0
        pmem_written = -1
        new_ctrl = self.ctrl_en & ~halts
        self.step_req = 0
        pincfg_old = list(self.pincfg)
        new_shmask, new_shctrl, new_adopt = self.sh_mask, self.sh_ctrl, self.sh_adopt
        if we:
            if a == R_CTRL:
                newly = wdata & ~self.ctrl_en
                new_ctrl = wdata & (2 * self.ctrl_core - 1)
                for i, l in enumerate(self.lanes):
                    if newly >> i & 1:
                        l.bp_skip = True
                    if wdata >> (4 + i) & 1:
                        keep = "memr" in effs[i] or "memw" in effs[i]
                        l.restart()
                        if keep:        # FIX F1: a load/store in this clock still needs its empty tick
                            l.m_bub = True
                    if wdata >> (8 + i) & 1:
                        l.div_ctr, l.div_frac = 0, 0
                    if wdata >> (12 + i) & 1:
                        l.bp_skip = True
                self.step_req = wdata >> 12 & self.lmask
            elif a == R_CSTAT:
                if wdata & CS_MEMERR:
                    self.memerr = False
            elif a == R_FDEBUG:
                fd_clear = wdata
            elif a == R_IRQ:
                host_clr = wdata & 0xFF
            elif a == R_IRQ_FORCE:
                host_set = wdata & 0xFF
            elif a == R_INTE:
                self.inte = wdata & 0xFF
            elif a == R_SHMASK:
                new_shmask = wdata & 0xFF00     # V1: pins 8-15 only
            elif a == R_SHCTRL:
                new_shctrl = wdata & 0xFF
            elif a == R_ADOPT:
                new_adopt = wdata & 0xFF00
            elif a == R_HOWN and self.cfg.p5:
                for k, u in enumerate(HELPERS):
                    self.set_owner(u, wdata >> (2 * k) & 3)
            elif R_PINCFG <= a < R_PINCFG + 4:
                # bit 3 of a uio pin's field (P5): invert the output enable at the pad
                self.pincfg[a - R_PINCFG] = wdata & (0xFFFFFFFF if self.cfg.p5 and a == R_PINCFG else 0x77777777)
            elif R_CELL <= a < R_CELL + 2 * NCELL:
                self.cell[(a - R_CELL) >> 1][a & 1] = wdata & (0xFE7DF7DF if not a & 1 else 0xFFFF)
            elif R_IMEM <= a < R_IMEM + NL * PMEM_WORDS:
                pmem_written = (a - R_IMEM) // PMEM_WORDS
                self.imem[pmem_written][(a - R_IMEM) % PMEM_WORDS] = wdata & M32
            elif in_lane:
                if self.lane_write(self.lanes[a_lane], a_off, wdata & M32, effs[a_lane],
                                   tx0[a_lane], core_pushed[a_lane]):
                    fd_events |= 1 << (16 + a_lane)
        self.fdebug = ((self.fdebug & ~fd_clear) | fd_events) & (self.lmask * 0x01010101)

        # P5: the core reaches into a lane (pput, pio). It lands at the end of the core's cycle and
        # wins over the lane's own update and over a host write of the same register in this clock.
        if "pput" in cev:
            k, sel, val = cev["pput"]
            if 0 <= k < NL:
                l = self.lanes[k]
                if sel < 4:
                    setattr(l, XREG[sel], val & M32)
                elif sel == 4:
                    l.isc, l.osc = min(val & 0x3F, 32), min(val >> 8 & 0x3F, 32)
                elif sel == 5:
                    l.pc = val & 0xFF
                elif sel == 6:
                    l.lr = val & 0xFF
                elif sel == 7:
                    if val & 1 and not new_ctrl >> k & 1:
                        l.bp_skip = True
                    new_ctrl = (new_ctrl & ~(1 << k)) | (val & 1) << k
        if "pio" in cev:
            k, word = cev["pio"]
            if 0 <= k < NL:
                self.lanes[k].exec_pending, self.lanes[k].exec_instr = True, word & M32

        # registers that update at the clock edge
        self.irq = ((self.irq & ~irq_clr & ~host_clr) | irq_set | host_set | sh_irq) & 0xFF
        # shadow monitor state
        if sh_new:
            mm = mm_a if fa else mm_b
            low = (mm & -mm).bit_length() - 1
            self.sh_fail = True
            self.sh_time = (T - (4 if fa else 3)) & 0xFFFF     # V2: TIME low 16 bits
            self.sh_pins, self.sh_who, self.sh_pc = mm, 0, sh_pc0 & 0xFF   # V2: no owner, lane 0 PC only
        self.sh_run = run_b
        if we and a == R_SHSTAT and wdata & 1:
            self.sh_fail, self.sh_run = False, 0
            self.sh_time = self.sh_pins = self.sh_who = self.sh_pc = 0
        self.sh_own = [0] * 16                # V2: owner tracking removed
        self.wq2, self.wq1 = self.wq1, tuple((w[0], 0, 0) for w in wd[:2])   # V1: uo bank only
        self.sh_mask, self.sh_ctrl, self.sh_adopt = new_shmask, new_shctrl, new_adopt
        self.ctrl_en = new_ctrl
        # first-half pad values of the next cycle: pins written half a cycle
        # late keep their old value until the falling edge
        new_cfg, self.pincfg = self.pincfg, pincfg_old
        self.pad0 = self.pad_state((self.pin_out & hv_w) | (po & ~hv_w), (self.pin_oe & ho_w) | (poe & ~ho_w))
        self.pincfg = new_cfg
        self.pin_out, self.pin_oe = po & PINMASK, poe & 0xFF
        self.cell_q = comb
        self.pins_prev = pins
        self.p2, self.n3 = self.p1, self.n2
        self.p1, self.n2 = raw_p & 0xFFFFFF, raw_n & 0xFFFFFF
        self.time = (T + 2) & M32
        if we and a == R_TIME:
            self.time = wdata & 0xFFFFFFFE
        # program stores: a write uses the memory's only port, so that lane's
        # output register keeps its old value and the lane holds for a cycle
        for i, l in enumerate(self.lanes):
            if pmem_written == i:
                l.fetch_busy = True
            else:
                l.ir = self.imem[i][l.pc]
                l.fetch_busy = False
        return outs

    def _trace_line(self, i, l):
        ins = l.exec_instr if l.exec_pending else l.ir
        return (self.time, i, l.pc, ins, l.delay, l.x, l.y, l.isr, l.osr, l.isc, l.osc, bool(l.exec_pending))

    def _edge_unit(self, l, T, p2f, n3f, clear):
        pin, mode = l.xctrl >> 18 & 0x1F, l.xctrl >> 23 & 3
        prev, mid, cur = l.edge_prev, n3f >> pin & 1, p2f >> pin & 1
        hit = None
        if mode:
            ok = lambda pol: mode == 3 or (mode == 1 and pol) or (mode == 2 and not pol)
            if mid != cur and ok(cur):
                hit = (T - 2, cur)
            elif prev != mid and ok(mid):
                hit = (T - 3, mid)
        if clear:
            l.f_edge = False
        if hit:
            l.edge_ts, l.edge_pol, l.f_edge = hit[0] & M32, hit[1], True
        l.edge_prev = cur

    def _edge_seen(self, pin, mode, p2f):
        """An edge of the selected kind (bit 0 rising, bit 1 falling) on `pin`: the level the engines
        see in this clock against the level they saw in the clock before (one sample a clock, as the
        RTL prototype; a pulse must cover a rising clock edge to be seen)."""
        prev, cur = self.pins_prev >> pin & 1, p2f >> pin & 1
        return bool((mode & 1 and cur and not prev) or (mode & 2 and prev and not cur))

    def _lane_events(self, l, i, p2f, n3f):
        x2 = l.xctrl2
        l.ev_hit = 0
        if x2 >> 14 & 3 and self._edge_seen(x2 >> 9 & 0x1F, x2 >> 14 & 3, p2f):
            l.f_ev0 = True
            l.ev_hit |= 1
        if x2 >> 21 & 3 and self._edge_seen(x2 >> 16 & 0x1F, x2 >> 21 & 3, p2f):
            l.f_ev1 = True
            l.ev_hit |= 2
        anchor, track = x2 >> 7 & 1, x2 >> 8 & 1
        if (anchor or track) and x2 >> 5 & 3 and self._edge_seen(x2 & 0x1F, x2 >> 5 & 3, p2f):
            if anchor and l.frozen0:
                # anchor: the selected edge releases the lane on a divider restarted from zero, so its
                # next instruction runs in the next clock. The pending delay is dropped, as in the
                # measured prototype N82 (the RTL prototype V4 keeps the delay: see REPORT.md).
                l.frozen = False
                l.delay = 0
                l.div_ctr, l.div_frac = 0, 0
                l.n_anc = getattr(l, "n_anc", 0) + 1
            elif track:
                if x2 >> 30 & 1:
                    # TRACKX (model only, an experiment): tick in the next clock if the lane is stalled
                    # or more than half of the divider period has passed; otherwise the next tick comes
                    # one whole period after the edge
                    period = (l.clkdiv >> 16 & 0xFFFF) or 0x10000
                    if self.ctrl_en >> i & 1:
                        l.div_ctr = 0 if (l.stalled or 2 * l.div_ctr < period) else period - 1
                        l.div_frac = 0
                else:
                    l.div_ctr, l.div_frac = 0, 0        # track (V4): every selected edge restarts the divider

    def _man_decoder(self, l, p2f, n3f):
        cfg = l.codercfg
        if not (cfg >> 5 & 1):
            l.man_lock, l.man_t, l.man_buf = False, 0, []
            l.man_prev = p2f >> (l.pinctrl >> 15 & 0x1F) & 1
            return
        pin = l.pinctrl >> 15 & 0x1F
        mt = cfg >> 8 & 0xFF
        thr, idle = mt - (mt >> 2), mt + (mt >> 1)
        pol = cfg >> 4 & 1
        for s in (n3f >> pin & 1, p2f >> pin & 1):
            l.man_t = min(255, l.man_t + 1)
            if s != l.man_prev and (not l.man_lock or l.man_t >= thr):
                if len(l.man_buf) < 2:
                    l.man_buf.append(s ^ pol)
                else:
                    l.f_manovf = True
                l.man_t, l.man_lock = 0, True
            l.man_prev = s
            if l.man_lock and l.man_t > idle:
                l.man_lock = False

    def lane_write(self, l, o, v, eff, tx_start, core_pushed):
        """Host write to a lane register. Returns True on a TX FIFO overflow."""
        txc, rxc = l.caps()
        f = l.feat
        if o == L_TXF:
            if tx_start < txc and not core_pushed:
                l.tx.append(v)
            else:
                return True
        elif o == L_CLKDIV:
            l.clkdiv = v & 0xFFFFFF00
        elif o == L_EXECCTRL:
            l.execctrl = v & 0x7F7FFFFF
        elif o == L_SHIFTCTRL:
            old, l.shiftctrl = l.shiftctrl, v & 0xFFFF0000
            if (old ^ l.shiftctrl) >> 30:
                l.tx, l.rx = [], []
        elif o == L_ADDR:
            l.pc = v & 0xFF
        elif o == L_INSTR:
            l.exec_pending, l.exec_instr = True, v & (0xFFFFFFFF if l.p5 else 0x1FFFFFFF)
        elif o == L_PINCTRL:
            l.pinctrl = v & 0xE00FFFFF
        elif o == L_XCTRL:
            l.xctrl = v & (0x03FFFFFF if f["edge"] else 0x0203FFFF)     # edge pin and mode need the edge unit
        elif o == L_STATUS:
            for bit, name in ((1, "f_tmo"), (2, "f_stuff"), (3, "f_bp"), (5, "f_late"),
                              (6, "f_edge"), (9, "f_manovf")):
                if v >> bit & 1:
                    setattr(l, name, False)
            if v >> 14 & 1 and not l.ev_hit & 1:    # an edge in the same clock wins over the host's clear
                l.f_ev0 = False
                l.ev_fired &= ~1
            if v >> 15 & 1 and not l.ev_hit & 2:
                l.f_ev1 = False
                l.ev_fired &= ~2
        elif o in (L_X, L_Y, L_ISR, L_OSR):
            setattr(l, {L_X: "x", L_Y: "y", L_ISR: "isr", L_OSR: "osr"}[o], v)
        elif o == L_CRC:
            if f["crc"]:
                l.crc = v & l.crc_mask()
        elif o == L_POLY:
            if f["crc"]:
                l.poly = v
        elif o == L_CRCCFG:
            if f["crc"]:
                l.crccfg = v & 0x7F
        elif o == L_CHECK:
            if f["crc"]:
                l.check = v
        elif o == L_MASK:
            if f["match"]:
                l.mask = v
        elif o == L_MATCH:
            if f["match"]:
                l.match = v
        elif o == L_TMO:
            l.tmo = v & 0xFFFF
        elif o == L_ALARM:
            if f["slot"]:
                l.alarm = v
        elif o == L_CODER:
            l.coder = v & 0x7FFF
        elif o == L_CODERCFG:
            l.codercfg = v & (0xFF3F if f["manrx"] else 0x001F)     # decoder enable and bit time need the decoder
        elif o == L_OUTMASK:
            l.outmask = v & PINMASK
        elif o == L_SETMASK:
            l.setmask = v & PINMASK
        elif o == L_SSMASK:
            l.ssmask = v & PINMASK
        elif o == L_XCTRL2 and l.p5:
            l.xctrl2 = v & X2_MASK
            if not v >> 7 & 1:
                l.frozen = False                # switching the anchor off ends a freeze (N82; V4 does not: REPORT.md)
            if not v >> 23 & 1:
                l.st_pin = l.st_dir = None
        elif o == L_EVVEC and l.p5:
            l.evvec = v & 0x3FF
        return False
