"""Host driver for Kairos P4 (two lanes and the RV32E core).

The driver talks to the chip through a transport object with two methods:
    write(addr, value)      32-bit register write
    read(addr) -> value     32-bit register read (reading RXF pops the FIFO)
Transports exist for the Python model (ModelTransport, below), for the
cocotb testbench (test/kairos_tb.py) and for the RP2350 on the Tiny Tapeout
demo board (sw/micropython/kairos_mp.py, same API).
"""
import os

from . import model as K
from .asm import Program, relocate

LANES = K.NLANES            # of the default configuration; a driver uses its own cfg.nlane


def pin_mask(base, count):
    """Mask of `count` pins starting at pin `base` (wrapping at 32), limited to writable pins."""
    return K.rotl(K.nmask(count), base) & K.PINMASK if count else 0


class Kairos:
    def __init__(self, transport, cfg=None):
        self.t = transport
        chip = getattr(transport, "chip", None) or getattr(getattr(transport, "sim", None), "chip", None)
        self.cfg = cfg or (chip.cfg if chip is not None else K.default_config())
        self.nlane = self.cfg.nlane
        self.lmask = (1 << self.nlane) - 1
        self.CORE = self.nlane                   # engine number of the core (CTRL bit nlane)
        self.used = [[None] * K.PMEM_WORDS for _ in range(self.nlane)]   # lane -> program name per word
        self.ctrl_shadow = 0                     # CTRL.EN as last written by this driver
        self.owner = {u: 0 for u in K.HELPERS}   # helper bank: owner lane of each unit, as last written
        # KAIROS_LEGACY_ENGINES=1: start()/stop() take P4's engine numbers (2 = the core) on a chip
        # with three lanes, so that P4 host scripts run unchanged; lane 2 is then engine 3.
        self.legacy = self.nlane > 2 and os.environ.get("KAIROS_LEGACY_ENGINES", "0") == "1"
        if self.legacy:
            self.CORE = 2                        # P4's number for the core (mapped to CTRL bit 3 in _emask)
        self.p5_shadow = {}                      # (lane, register) -> XCTRL2 / EVVEC as last written by configure

    # ---- raw access ----------------------------------------------------------------
    def write(self, addr, value):
        self.t.write(addr, value & 0xFFFFFFFF)

    def read(self, addr):
        return self.t.read(addr)

    def lane_addr(self, lane, off):
        return K.R_LANE + K.LANE_STRIDE * lane + off

    def lw(self, lane, off, value):
        self.write(self.lane_addr(lane, off), value)

    def lr(self, lane, off):
        return self.read(self.lane_addr(lane, off))

    # ---- control -----------------------------------------------------------------------
    def id(self):
        return self.read(K.R_ID)

    def ctrl(self, enable=None, restart=0, divrestart=0, step=0):
        en = self.ctrl_shadow if enable is None else enable
        self.ctrl_shadow = en & 0xF
        self.write(K.R_CTRL, en | restart << 4 | divrestart << 8 | step << 12)

    def start(self, lanes):
        """Enable engines together: 0 and 1 are the lanes (their state and clock
        dividers are restarted), 2 (or CORE) is the RV32E core (it starts at address 0)."""
        mask = self._emask(lanes)
        self.ctrl_shadow |= mask
        self.write(K.R_CTRL, self.ctrl_shadow | (mask & self.lmask) << 4 | (mask & self.lmask) << 8)

    def _emask(self, lanes):
        if self.legacy:
            lanes = [lanes] if isinstance(lanes, int) else lanes
            lanes = [{2: 3, 3: 2}.get(e, e) for e in lanes]
        return _mask(lanes)

    def stop(self, lanes):
        self.ctrl_shadow &= ~self._emask(lanes) & 0xF
        self.write(K.R_CTRL, self.ctrl_shadow)

    # ---- the core -----------------------------------------------------------------------
    # self.CORE (set in __init__) is the core's engine number: 2 with two lanes, 3 with three.

    def core_load(self, words, base=0):
        """Stop the core and write `words` (a list, or a kairos.rv.asm Program) into its
        memory from word address `base`."""
        if hasattr(words, "words"):
            words = words.words[:words.size_words]
        self.stop(self.CORE)
        self.mem_write(base, words)

    def core_start(self):
        self.start(self.CORE)

    def core_stop(self):
        self.stop(self.CORE)

    def core_status(self):
        v = self.read(K.R_CSTAT)
        return {"run": v & 1, "halted": v >> 1 & 1, "illegal": v >> 2 & 1, "late": v >> 3 & 1,
                "mem_error": v >> 4 & 1, "mem_pending": v >> 5 & 1, "pc": (v >> 16 & 0x1FF) * 4}

    def mem_write(self, addr, words):
        """Write words into the core's memory from word address addr (0..511). Works while the
        core runs: each word waits for a clock in which the core does not use the memory."""
        for i, w in enumerate(words):
            self.write(K.R_MEM + ((addr + i) % K.MEM_WORDS), w)

    def mem_read(self, addr, n=1):
        """Read n words of the core's memory (needs a transport that can read)."""
        return [self.read(K.R_MEM + ((addr + i) % K.MEM_WORDS)) for i in range(n)]

    def guarded(self, fn, tries=16):
        """Run fn() -- a group of host reads that must be consistent with each other, such as an
        event count and the ring words it covers -- under the MEMERR check, and repeat the whole
        group until no access was lost. While the core holds the memory port longer than the
        bridge waits (64 clocks), a host memory read returns a stale word and sets CSTAT.MEMERR;
        retrying only the read that failed is not enough, because the other reads of the group
        may then describe a different moment. Returns fn()'s value; self.last_retries counts the
        repeats. Raises RuntimeError if every try lost an access."""
        for i in range(tries):
            self.write(K.R_CSTAT, K.CS_MEMERR)
            r = fn()
            if not self.read(K.R_CSTAT) & K.CS_MEMERR:
                self.last_retries = i
                return r
        raise RuntimeError(f"core memory read lost {tries} times in a row (MEMERR); the core program "
                           "holds the memory port too long for the host bridge")

    def mem_read_checked(self, addr, n=1, tries=16):
        """mem_read() under the MEMERR check (see guarded())."""
        return self.guarded(lambda: self.mem_read(addr, n), tries)

    def irq_set(self, mask):
        """Set IRQ flags (the lanes and the core see them)."""
        self.write(K.R_IRQ_FORCE, mask)

    def irq_clear(self, mask):
        self.write(K.R_IRQ, mask)

    def irq(self):
        return self.read(K.R_IRQ)

    def exec(self, lane, word):
        self.lw(lane, K.L_INSTR, word)

    # ---- programs -------------------------------------------------------------------
    def free_offset(self, lane, prog):
        mem = self.used[lane]
        n = len(prog.words)
        # A program of exactly 32 words may rely on PIO's PC wrapping from 31 to 0:
        # it goes on a 32-word page boundary and runs with XCTRL.PC5 set.
        step = 32 if n == 32 else 1
        starts = [prog.origin] if prog.origin is not None else range(0, K.PMEM_WORDS - n + 1, step)
        for s in starts:
            if all(mem[s + i] is None for i in range(n)):
                return s
        raise RuntimeError(f"no room for {prog.name} ({n} words) in lane {lane}'s program store")

    @staticmethod
    def needs(prog):
        """The optional lane units a program uses, as a set of names from
        {"crc", "edge", "slot", "manrx", "match"} (from its directives and its instructions)."""
        c, need = prog.config, set()
        if "crc_width" in c or "check" in c:
            need.add("crc")
        if c.get("edge_mode"):
            need.add("edge")
        if c.get("man_rx"):
            need.add("manrx")
        if "mask" in c or "match" in c:
            need.add("match")
        cond = {3: "match", 4: "crc", 10: "slot", 14: "manrx", 15: "edge"}
        src = {0: "crc", 2: "edge", 3: "crc", 4: "match", 5: "match", 6: "slot"}
        dst = {1: "crc", 2: "crc", 3: "match", 4: "match", 6: "slot"}
        for i, w in enumerate(prog.words):
            if w >> 31 or i in getattr(prog, "data", ()):
                continue                     # P5 extended class and data words use no helper unit
            op, E, arg, f3 = w >> 13 & 7, w >> 16 & 0xFF, w & 0xFF, w >> 27 & 1
            one, d = (arg & 0x1F) == 1, arg >> 5 & 7
            if op in (0, 1) and (E & 0x1F) in cond and not w >> 28 & 1:     # (bit 28: the second table)
                need.add(cond[E & 0x1F])
            if op in (2, 3) and one and E >> 5 & 1:
                need.add("crc")
            if op == 2 and one and E >> 2 & 1:
                need.add("manrx")
            if op == 2 and d == 5:
                need.add("edge")
            if op == 5 and not f3:
                if (E >> 3 & 7) in dst:
                    need.add(dst[E >> 3 & 7])
                if (arg & 7) == 4 and (E & 7) in src:
                    need.add(src[E & 7])
            if E >> 6 & 1 and ((op == 7 and d in (0, 4)) or (op == 3 and d in (0, 4)) or (op == 5 and d in (0, 3))):
                need.add("slot")
        return need

    def own(self, units, lane):
        """P5: give helper units (names from K.HELPERS, one or a list) to a lane. The unit moves
        with its state; configure the lane (load) after this."""
        if isinstance(units, str):
            units = [units]
        if not units:
            return
        if not self.cfg.p5:
            raise ValueError("this configuration has no helper-owner register: lane 0 owns every unit")
        for u in units:
            self.owner[u] = lane
        self.write(K.R_HOWN, sum(self.owner[u] << (2 * i) for i, u in enumerate(K.HELPERS)))

    def imem_write(self, lane, addr, words):
        """Write words into a lane's memory from word address addr (data for ld/st, or instructions)."""
        for i, w in enumerate(words):
            self.write(K.R_IMEM + K.PMEM_WORDS * lane + ((addr + i) % K.PMEM_WORDS), w)

    def imem_read(self, lane, addr, n=1):
        """P5: read n words of a lane's memory."""
        return [self.read(K.R_IMEM + K.PMEM_WORDS * lane + ((addr + i) % K.PMEM_WORDS)) for i in range(n)]

    def load(self, prog: Program, lane, offset=None, configure=True, start_pc=True, force=False, claim=False):
        """Write a program into the lane's own program store (256 words) and
        configure the lane. Returns the offset the program was placed at.
        A program that uses a unit the lane does not have (lane 1 has no CRC, edge unit,
        timed-write slot, Manchester decoder or MASK/MATCH) is refused unless force=True."""
        if claim:
            self.own(sorted(self.needs(prog)), lane)
        missing = sorted(u for u in self.needs(prog) if self.owner[u] != lane)
        if missing and not force:
            raise ValueError(f"program {prog.name} uses {', '.join(missing)}: lane {lane} does not have "
                             f"{'it' if len(missing) == 1 else 'them'} (use lane 0, or load(..., force=True)"
                             f"{', or load(..., claim=True)' if self.cfg.p5 else ''})")
        if offset is None:
            offset = self.free_offset(lane, prog)
        for i, w in enumerate(prog.words):
            if i in prog.relocs:
                w = relocate(w, offset)
            self.write(K.R_IMEM + K.PMEM_WORDS * lane + offset + i, w)
            self.used[lane][offset + i] = prog.name
        if configure:
            self.configure(lane, prog, offset)
        if start_pc:
            self.lw(lane, K.L_ADDR, offset)
        return offset

    @staticmethod
    def shift_word(prog):
        """The SHIFTCTRL value of a program (writing it with a different FJOIN
        setting and back again clears both FIFOs)."""
        c = prog.config
        join = c.get("join", 0)
        return ((join == 2) << 31 | (join == 1) << 30 |
                (c.get("pull_thresh", 32) & 31) << 25 | (c.get("push_thresh", 32) & 31) << 20 |
                c.get("out_right", 1) << 19 | c.get("in_right", 1) << 18 |
                c.get("autopull", 0) << 17 | c.get("autopush", 0) << 16)

    def configure(self, lane, prog: Program, offset=0):
        c = prog.config
        ss_count = prog.sideset_bits + (1 if prog.sideset_opt else 0)
        execctrl = (int(prog.sideset_opt) << 30 | int(prog.sideset_pindirs) << 29 |
                    (c.get("jmp_pin", 0) & 31) << 24 |
                    ((offset + prog.wrap) >> 5 & 7) << 20 | ((offset + prog.wrap_target) >> 5 & 7) << 17 |
                    ((offset + prog.wrap) & 31) << 12 | ((offset + prog.wrap_target) & 31) << 7 |
                    (c.get("status_sel", 0) & 3) << 5 | (c.get("status_n", 0) & 31))
        pinctrl = (ss_count << 29 | (c.get("set_count", 0) & 7) << 26 |
                   (c.get("out_count", 0) & 63) << 20 | (c.get("in_base", 0) & 31) << 15 |
                   (c.get("side_base", 0) & 31) << 10 | (c.get("set_base", 0) & 31) << 5 |
                   (c.get("out_base", 0) & 31))
        shift = self.shift_word(prog)
        clkdiv = (c.get("clkdiv_int", 1) & 0xFFFF) << 16 | (c.get("clkdiv_frac", 0) & 0xFF) << 8
        xctrl = 0
        if "tmo_vector_label" in c:
            xctrl |= (offset + prog.labels[c["tmo_vector_label"]]) & 255
        if "break_label" in c:
            xctrl |= ((offset + prog.labels[c["break_label"]]) & 255) << 8 | 1 << 16
        if len(prog.words) == 32 and offset % 32 == 0:
            xctrl |= 1 << 25
        xctrl |= c.get("ddr", 0) << 17 | (c.get("edge_pin", 0) & 31) << 18 | (c.get("edge_mode", 0) & 3) << 23
        nss = prog.sideset_bits      # side-set data bits (the optional enable bit drives no pin)
        masks = [(K.L_OUTMASK, pin_mask(c.get("out_base", 0), c.get("out_count", 0))),
                 (K.L_SETMASK, pin_mask(c.get("set_base", 0), c.get("set_count", 0))),
                 (K.L_SSMASK, pin_mask(c.get("side_base", 0), nss))]
        codercfg = ((c.get("coder_run", 6) & 7) | c.get("coder_mode", 0) << 3 | c.get("man_pol", 0) << 4 |
                    c.get("man_rx", 0) << 5 | (c.get("man_t", 0) & 0xFF) << 8)
        writes = [(K.L_EXECCTRL, execctrl), (K.L_PINCTRL, pinctrl), (K.L_SHIFTCTRL, shift),
                  (K.L_CLKDIV, clkdiv), (K.L_XCTRL, xctrl), (K.L_CODERCFG, codercfg)] + masks
        if "crc_width" in c:
            w = c["crc_width"]
            writes += [(K.L_CRCCFG, (w - 1) | c.get("crc_refout", 0) << 5 | c.get("crc_xorout", 0) << 6),
                       (K.L_POLY, c["crc_poly"]), (K.L_CRC, c.get("crc_init", 0))]
        for key, off in (("check", K.L_CHECK), ("mask", K.L_MASK), ("match", K.L_MATCH), ("tmo", K.L_TMO)):
            if key in c:
                writes.append((off, c[key]))
        if self.cfg.p5:
            rs, e0, e1 = c.get("resync"), c.get("ev0"), c.get("ev1")
            x2 = ((rs[0] & 31) | rs[1] << 5 | rs[2] << 7) if rs else 0
            x2 |= ((e0[0] & 31) << 9 | e0[1] << 14) if e0 else 0
            x2 |= ((e1[0] & 31) << 16 | e1[1] << 21) if e1 else 0
            x2 |= c.get("out_sticky", 0) << 23
            if "out_en_sel" in c:
                x2 |= 1 << 24 | (c["out_en_sel"] & 31) << 25
            ev = 0
            if "evvec_label" in c:
                ev = ((offset + prog.labels[c["evvec_label"]]) & 255) | (c.get("evvec_en", 3) & 3) << 8
            # written only when they change (reset value 0), so that a program without the P5
            # mechanisms is set up with exactly the register writes P4 uses
            for off, val in ((K.L_XCTRL2, x2), (K.L_EVVEC, ev)):
                if self.p5_shadow.get((lane, off), 0) != val:
                    self.p5_shadow[(lane, off)] = val
                    writes.append((off, val))
        for off, val in writes:
            self.lw(lane, off, val)
        # clear flags left over from the old configuration (P5: also the two event latches)
        self.lw(lane, K.L_STATUS, 0xC26E if self.cfg.p5 else 0x26E)

    def link_register(self, lane):
        """P5: the lane's link register LR (ADDR bits 23:16)."""
        return self.lr(lane, K.L_ADDR) >> 16 & 0xFF

    def set_xctrl2(self, lane, value):
        """Raw write of a lane's XCTRL2 (keeps the driver's copy right)."""
        self.p5_shadow[(lane, K.L_XCTRL2)] = value
        self.lw(lane, K.L_XCTRL2, value)

    # ---- chip A1, U5: config-safe re-pointing of an edge watcher (REPORT5 F2, REPORT8_A1 item 2) ----
    # The RTL keeps ONE previous sample per watcher (rs_prev, ev_prev[1:0]), taken from whatever pin
    # that watcher selected in the clock before. A host write of XCTRL2 in clock N opens the pin-field
    # latches in clock N+1, so in clock N+1 alone the watcher compares the NEW pin's level with the OLD
    # pin's previous level: a false edge or a missed edge, if its edge enables are on. From clock N+2 on
    # the comparison is between two samples of the new pin. Driver rule (this function): never change a
    # watched pin while that watcher's edge enables are on.
    X2_EDGES = (3 << 5) | (3 << 14) | (3 << 21)     # resync rise/fall, ev0 rise/fall, ev1 rise/fall
    X2_SETTLE = 2                                   # clocks from the re-point write to the arming write

    def wait(self, clocks):
        """Let at least `clocks` clocks pass before the next access (the transport's wait if it has one;
        a transport that has none, such as the SPI host, takes far longer than this per access)."""
        w = getattr(self.t, "wait", None)
        if w is not None:
            w(clocks)

    def repoint_watch(self, lane, value):
        """Write XCTRL2 = value (new watched pins and edge enables) without a false or missed edge from the
        change itself. 1. edge enables off (old pins, other bits kept), latches ev0/ev1 cleared; 2. the new
        pins written with the enables still off; 3. wait X2_SETTLE clocks (the RTL needs 2 from the clock
        of that write; host writes in successive clocks are forbidden anyway); 4. latches cleared again;
        5. the full value written (arms the watchers). An edge on a new pin before step 5 is not reported:
        it happened before the watcher was armed."""
        old = self.p5_shadow.get((lane, K.L_XCTRL2), 0)
        self.set_xctrl2(lane, old & ~self.X2_EDGES)
        self.lw(lane, K.L_STATUS, 0xC000)
        self.set_xctrl2(lane, value & ~self.X2_EDGES)
        self.wait(self.X2_SETTLE)
        self.lw(lane, K.L_STATUS, 0xC000)
        self.set_xctrl2(lane, value)

    # ---- chip A1: quiescent drain of lane memory (REPORT8_A1 item 3) ----
    LD_X = 0x80000000                               # `ld x, [A]`: A in bits 23:16
    # clocks from the INSTR write to the X read: the injected word issues in the next clock, unless the stopped
    # lane still has a delay (up to 31, counted down while the word waits) or an empty tick (1); the load reads
    # the memory in its own clock and writes X at the end of the clock after. 1 + 31 + 1 + 2 = 35, rounded up.
    # (Over SPI a read takes about 256 clocks before its data, so this is met by the bridge itself.)
    DRAIN_WAIT = 40

    def quiesce(self, settle=64):
        """One CTRL write of 0: every lane and the core disabled, no restart, divider restart or step;
        then `settle` clocks. Nothing else is written."""
        self.ctrl_shadow = 0
        self.write(K.R_CTRL, 0)
        self.wait(settle)

    def drain_lane_mem(self, lane, addrs):
        """After quiesce(): per word, INSTR = `ld x, [A]` on the stopped lane, then read X. Precondition: the
        lane's EVVEC enables are 0 or its event latches are clear and stay clear (an enabled event latch
        makes the injected instruction take the vector instead; REPORT8_A1 item 3)."""
        out = []
        for a in addrs:
            self.lw(lane, K.L_INSTR, self.LD_X | (a & 0xFF) << 16)
            self.wait(self.DRAIN_WAIT)
            out.append(self.lr(lane, K.L_X))
        return out

    def set_clkdiv(self, lane, div):
        i = int(div)
        self.lw(lane, K.L_CLKDIV, i << 16 | (int(round((div - i) * 256)) & 0xFF) << 8)

    # ---- pins ------------------------------------------------------------------------------
    # ---- shadow-execution monitor ----------------------------------------------------------
    def shadow(self, pins, slack=0, irq=None, adopt=0):
        """Put pins (list of 0-15) in shadow: the engines' writes to them are withheld from the
        pads and compared every clock half with the wire (uio k with uio_in k while the engine
        enables it; uo k with ui k). slack: mismatching half-cycles tolerated in a row (0-15).
        irq: IRQ flag (0-7) to raise on the first failure. adopt: pins (list) whose 1-bit
        `out pins, 1` in lane 0 takes its data bit from the wire. Clears the record."""
        m = sum(1 << p for p in pins)
        self.write(K.R_SHMASK, m)
        self.write(K.R_ADOPT, sum(1 << p for p in adopt) if adopt else 0)
        self.write(K.R_SHCTRL, (slack & 15) | ((0x80 | (irq & 7) << 4) if irq is not None else 0))
        self.write(K.R_SHSTAT, 1)

    def shadow_clear(self):
        self.write(K.R_SHSTAT, 1)

    def shadow_result(self):
        """The first-mismatch record: fail, time (TIME of the half-cycle flagged; the difference
        began `slack` half-cycles earlier), pins, who (0 lane 0, 1 lane 1, 2 core, 3 cell: last
        writer of the lowest differing pin), pc = (lane 0, lane 1, core word address)."""
        st = self.read(K.R_SHSTAT)
        pc = self.read(K.R_SHPC)
        return dict(fail=bool(st & 1), time=self.read(K.R_SHTIME), pins=self.read(K.R_SHPINS),
                    who=st >> 16 & 3, pc=(pc & 0xFF, pc >> 8 & 0xFF, pc >> 16 & 0x1FF))

    def pin_config(self, pin, out_inv=0, in_inv=0, open_drain=0, bypass=0, oe_inv=0):
        """oe_inv (P5, uio pins): the pad drives while the direction bit is 0 and lets go while it is 1
        (what Raspberry Pi's i2c.pio expects of the pad)."""
        reg = K.R_PINCFG + (pin >> 3)
        sh = (pin & 7) * 4
        cur = getattr(self, "_pincfg", [0, 0, 0, 0])
        self._pincfg = cur
        cur[pin >> 3] = (cur[pin >> 3] & ~(0xF << sh)) | \
            ((out_inv | in_inv << 1 | open_drain << 2 | (bypass | oe_inv) << 3) << sh)
        self.write(reg, cur[pin >> 3])

    def set_pindirs(self, lane, pins, value=1):
        """Set the direction of the given pins using exec'd SET instructions."""
        saved = None
        for p in pins:
            pinctrl = (1 << 26) | (p << 5)
            self.lw(lane, K.L_PINCTRL, pinctrl)
            self.lw(lane, K.L_SETMASK, 1 << p)
            self.exec(lane, 0xE080 | (value & 1))      # set pindirs, value
            saved = True
        return saved

    def set_pins(self, lane, pins, value):
        for p in pins:
            self.lw(lane, K.L_PINCTRL, (1 << 26) | (p << 5))
            self.lw(lane, K.L_SETMASK, 1 << p)
            self.exec(lane, 0xE000 | (value & 1))      # set pins, value

    def cell(self, k, inputs, truth, registered=False, virtual=True, pin=None):
        """Configure logic cell k. inputs: up to 4 pin numbers as the lanes see
        them (0-23 pads, 24-31 virtual pins; 24+j is cell j's output when that
        cell drives its virtual pin). truth: 16-bit table indexed by
        {in3,in2,in1,in0}, or a function f(a, b, c, d) -> bool. The cell output
        is always registered (one clock after its inputs). `registered` is
        accepted for compatibility and ignored."""
        if callable(truth):
            t = 0
            for i in range(16):
                if truth(i & 1, i >> 1 & 1, i >> 2 & 1, i >> 3 & 1):
                    t |= 1 << i
            truth = t
        ins = list(inputs) + [inputs[0]] * (4 - len(inputs))
        w0 = ((ins[0] & 31) | (ins[1] & 31) << 6 | (ins[2] & 31) << 12 | (ins[3] & 31) << 18 |
              int(virtual) << 25)
        if pin is not None:
            w0 |= 1 << 26 | (pin & 31) << 27
        self.write(K.R_CELL + 2 * k, w0)
        self.write(K.R_CELL + 2 * k + 1, truth & 0xFFFF)

    # ---- FIFOs -------------------------------------------------------------------------------
    def put(self, lane, word):
        self.lw(lane, K.L_TXF, word)

    def levels(self, lane):
        lv = self.read(K.R_FLEVEL) >> (8 * lane)
        return lv & 0xF, lv >> 4 & 0xF

    def get(self, lane):
        """Pop one RX word (None if the FIFO is empty)."""
        if self.levels(lane)[1] == 0:
            return None
        return self.lr(lane, K.L_RXF)

    def status(self, lane):
        s = self.lr(lane, K.L_STATUS)
        return {"stalled": s & 1, "timeout": s >> 1 & 1, "stuff_err": s >> 2 & 1, "bp": s >> 3 & 1,
                "exec_pending": s >> 4 & 1, "late": s >> 5 & 1, "edge": s >> 6 & 1,
                "edge_pol": s >> 7 & 1, "slot_busy": s >> 8 & 1, "man_ovf": s >> 9 & 1,
                "fetch_busy": s >> 11 & 1, "frozen": s >> 13 & 1, "ev0": s >> 14 & 1, "ev1": s >> 15 & 1,
                "isc": s >> 16 & 63, "osc": s >> 24 & 63}


def _mask(lanes):
    if isinstance(lanes, int):
        lanes = [lanes]
    m = 0
    for l in lanes:
        m |= 1 << l
    return m


class ModelTransport:
    """Runs the Python model: each register access takes one clock cycle,
    and run(n) advances n cycles with an optional pin callback."""

    def __init__(self, chip=None, pins=None, cfg=None):
        self.chip = chip or K.Chip(cfg)
        self.pins = pins or (lambda outs: (0, 0))   # outs -> (ui_in, uio_in)
        self.ui = 0
        self.uio = 0
        self.trace = []
        self.keep_trace = False

    def _cycle(self, **kw):
        outs = self.chip.cycle(ui_in=self.ui, uio_in=self.uio, **kw)
        if self.keep_trace:
            self.trace.append(outs)
        self.ui, self.uio = self.pins(outs)
        return outs

    def write(self, addr, value):
        self._cycle(we=True, addr=addr, wdata=value)
        if K.R_MEM <= addr < K.R_MEM + K.MEM_WORDS:
            for _ in range(100000):                # the bridge holds the data until the write is done
                if not self.chip.mp_w:
                    return
                self._cycle(addr=addr, wdata=value)
            raise RuntimeError("the core never left the memory port free for a host write")

    def read(self, addr):
        if K.R_MEM <= addr < K.R_MEM + K.MEM_WORDS:
            self._cycle(pre=True, pre_addr=addr)   # read ahead; served in a clock the core leaves free
            for _ in range(100000):
                if self.chip.mcap_v:
                    break
                self._cycle()
            else:
                raise RuntimeError("the core never left the memory port free for a host read")
            self._cycle(addr=addr, rreq=True)
        v = self.chip.read(addr)
        self._cycle(addr=addr, rack=True)
        return v

    def run(self, n):
        for _ in range(n):
            self._cycle()

    def wait(self, n):
        self.run(n)


class Recorder:
    # A transport that only records writes, so configuration sequences can be
    # generated synchronously and replayed by an asynchronous host (cocotb).

    def __init__(self):
        self.ops = []

    def write(self, addr, value):
        self.ops.append((addr, value & 0xFFFFFFFF))

    def wait(self, n):
        self.ops.append((None, n))     # chip A1: a wait of n clocks, replayed by the host

    def read(self, addr):
        raise RuntimeError("Recorder cannot read; use the asynchronous host")
