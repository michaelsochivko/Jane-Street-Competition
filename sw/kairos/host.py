"""Host driver for Kairos P4 (two lanes and the RV32E core).

The driver talks to the chip through a transport object with two methods:
    write(addr, value)      32-bit register write
    read(addr) -> value     32-bit register read (reading RXF pops the FIFO)
Transports exist for the Python model (ModelTransport, below), for the
cocotb testbench (test/kairos_tb.py) and for the RP2350 on the Tiny Tapeout
demo board (sw/micropython/kairos_mp.py, same API).
"""
from . import model as K
from .asm import Program, relocate

LANES = K.NLANES


def pin_mask(base, count):
    """Mask of `count` pins starting at pin `base` (wrapping at 32), limited to writable pins."""
    return K.rotl(K.nmask(count), base) & K.PINMASK if count else 0


class Kairos:
    def __init__(self, transport):
        self.t = transport
        self.used = [[None] * K.PMEM_WORDS for _ in range(LANES)]   # lane -> program name per word
        self.ctrl_shadow = 0                     # CTRL.EN as last written by this driver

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
        mask = _mask(lanes)
        self.ctrl_shadow |= mask
        self.write(K.R_CTRL, self.ctrl_shadow | (mask & 3) << 4 | (mask & 3) << 8)

    def stop(self, lanes):
        self.ctrl_shadow &= ~_mask(lanes) & 0xF
        self.write(K.R_CTRL, self.ctrl_shadow)

    # ---- the core -----------------------------------------------------------------------
    CORE = 2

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
        for w in prog.words:
            op, E, arg, f3 = w >> 13 & 7, w >> 16 & 0xFF, w & 0xFF, w >> 27 & 1
            one, d = (arg & 0x1F) == 1, arg >> 5 & 7
            if op in (0, 1) and (E & 0x1F) in cond:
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

    def load(self, prog: Program, lane, offset=None, configure=True, start_pc=True, force=False):
        """Write a program into the lane's own program store (256 words) and
        configure the lane. Returns the offset the program was placed at.
        A program that uses a unit the lane does not have (lane 1 has no CRC, edge unit,
        timed-write slot, Manchester decoder or MASK/MATCH) is refused unless force=True."""
        missing = sorted(u for u in self.needs(prog) if not K.LANE_CFG[lane].get(u))
        if missing and not force:
            raise ValueError(f"program {prog.name} uses {', '.join(missing)}: lane {lane} does not have "
                             f"{'it' if len(missing) == 1 else 'them'} (use lane 0, or load(..., force=True))")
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
        for off, val in writes:
            self.lw(lane, off, val)
        self.lw(lane, K.L_STATUS, 0x26E)     # clear flags left over from the old configuration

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

    def pin_config(self, pin, out_inv=0, in_inv=0, open_drain=0, bypass=0):
        reg = K.R_PINCFG + (pin >> 3)
        sh = (pin & 7) * 4
        cur = getattr(self, "_pincfg", [0, 0, 0, 0])
        self._pincfg = cur
        cur[pin >> 3] = (cur[pin >> 3] & ~(0xF << sh)) | ((out_inv | in_inv << 1 | open_drain << 2 | bypass << 3) << sh)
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
                "fetch_busy": s >> 11 & 1,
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

    def __init__(self, chip=None, pins=None):
        self.chip = chip or K.Chip()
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


class Recorder:
    # A transport that only records writes, so configuration sequences can be
    # generated synchronously and replayed by an asynchronous host (cocotb).

    def __init__(self):
        self.ops = []

    def write(self, addr, value):
        self.ops.append((addr, value & 0xFFFFFFFF))

    def read(self, addr):
        raise RuntimeError("Recorder cannot read; use the asynchronous host")
