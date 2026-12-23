"""Kairos P4 simulator: the cycle-accurate model of the whole chip (two lanes, the RV32E core,
shared pins) with a board around it.

    from kairos.sim import Sim
    sim = Sim(clock_hz=60e6)
    progs = sim.assemble(open("my.pio").read())          # lane programs
    sim.load(progs["blink"], lane=0)
    core = sim.assemble_rv(open("my.s").read(), N=3)     # a program for the core
    sim.core_load(core)
    sim.k.start([0, 2])               # lane 0 and the core (engine 2)
    sim.trace_on()                    # one line per executed instruction, lanes and core
    sim.run(200)                      # clock cycles
    print(sim.trace_text())
    print(sim.profile_report())       # the core: worst clocks between two waits
    sim.write_vcd("out.vcd")          # every pin, both clock halves

`sim.k` is the normal host driver (kairos.host.Kairos); every register access
through it advances the simulation (by default by as many clock cycles as the
real SPI link needs, so host polling loops behave as they will on the chip).

The board: pins 0-7 = uio0-7 (bidirectional, pulled up unless `pull(pin, up=False)`),
8-15 = uo0-7 (chip outputs), 16-23 = ui0-7 (chip inputs, 0 unless driven).
    sim.drive(pin, level)   push-pull drive from outside
    sim.od(pin, level)      open-drain drive from outside (0 pulls low, 1 lets go)
    sim.release(pin)        stop driving
    sim.pin(pin)            level on the wire now
    sim.contention          set of uio pins on which chip and board ever fought

Device models are Python generators. `yield n` waits n clock cycles (fractions
allowed, resolution half a cycle); `yield sim.ns(t)` waits t nanoseconds.
    def blinker(sim):
        while True:
            sim.drive(16, 1); yield sim.ns(500)
            sim.drive(16, 0); yield sim.ns(500)
    sim.spawn(blinker(sim))

Run as a program:
    python3 -m kairos.sim my.pio --program blink --lane 0 --cycles 200 --trace --vcd out.vcd
    python3 -m kairos.sim my.s --cycles 200 --trace --profile [-D NAME=value]     (a core program)
"""
import argparse
import sys

from . import model as K
from .asm import assemble, disasm
from .host import Kairos
from .rv import isa as rv_isa
from .rv.asm import assemble as rv_assemble

SPI_WRITE_CYCLES = 4 * 8 * (3 + 4) + 12      # one 32-bit register write at SCK = clk/4
SPI_READ_CYCLES = 8 * 8 * (4 + 4) + 24       # one 32-bit register read at SCK = clk/8


class _Transport:
    def __init__(self, sim):
        self.sim = sim

    def write(self, addr, value):
        s = self.sim
        s.run(s.write_cycles - 1)
        s._cycle(we=True, addr=addr, wdata=value)
        if K.R_MEM <= addr < K.R_MEM + K.MEM_WORDS:
            # a memory write waits for a clock the core leaves free; the bridge holds the data
            for _ in range(128):
                if not s.chip.mp_w:
                    break
                s._cycle(addr=addr, wdata=value)

    def read(self, addr):
        s = self.sim
        if K.R_MEM <= addr < K.R_MEM + K.MEM_WORDS:
            # the bridge asks for a memory word 8 SCK periods (64 clocks) before it samples it
            ahead = min(64, max(s.read_cycles - 3, 1))
            s.run(s.read_cycles - 2 - ahead)
            s._cycle(pre=True, pre_addr=addr)
            if s.read_cycles > 8:
                s.run(ahead - 1)
            else:                                   # "fast" host timing: wait as long as it takes
                for _ in range(100000):
                    if s.chip.mcap_v:
                        break
                    s._cycle()
        else:
            s.run(s.read_cycles - 2)
        s._cycle(addr=addr, rreq=True)
        v = s.chip.read(addr)
        s._cycle(addr=addr, rack=True)
        return v


class Sim:
    def __init__(self, clock_hz=60e6, host_timing="spi", cfg=None):
        """host_timing: "spi" (register accesses take as long as on the real
        SPI link: about 236 cycles per write, 536 per read) or "fast" (1-2 cycles)."""
        self.clock_hz = float(clock_hz)
        self.chip = K.Chip(cfg)
        self.k = Kairos(_Transport(self))
        self.write_cycles, self.read_cycles = (SPI_WRITE_CYCLES, SPI_READ_CYCLES) if host_timing == "spi" else (1, 2)
        self.ext_oe = self.ext_out = self.ext_pd = 0      # outside drivers of the uio lines
        self.pull_dn = 0
        self.ui = 0
        self.half = 0                 # simulation time in half clock cycles
        self.tasks = []               # [wake_half, generator]
        self.wave = []                # (uo, uio_wire, ui, uio_oe) per half cycle
        self.keep_wave = True
        self.contention = set()
        self.sources = {}             # program name -> Program, for trace disassembly
        self.lane_prog = {}
        self._levels = 0
        self.core_prog = None         # the core's Program, for labels in the trace
        self.core_trace = None        # list of (half, pc, word, events) while tracing
        self.profile = {}             # the core: (from wait pc, to wait pc) -> [worst busy clocks, count]
        self._prof_start = self._prof_from = None
        self.core_executed = 0

    # ---- programs ------------------------------------------------------------------------
    def assemble(self, text):
        progs = assemble(text)
        self.sources.update(progs)
        return progs

    def assemble_rv(self, text, **defines):
        """Assemble a program for the core (RV32E assembly, see kairos/rv/asm.py)."""
        return rv_assemble(text, defines=defines)

    def core_load(self, prog, base=0):
        """Stop the core and write a program into its memory (remembered for the trace)."""
        self.core_prog = prog if hasattr(prog, "labels") else None
        self.k.core_load(prog, base)

    # ---- time ----------------------------------------------------------------------------
    def ns(self, t):
        """A wait of t nanoseconds, for `yield` in a device model."""
        return t * 1e-9 * self.clock_hz

    @property
    def now_ns(self):
        return self.half * 0.5e9 / self.clock_hz

    @property
    def cycle_ns(self):
        return 1e9 / self.clock_hz

    def spawn(self, gen):
        """Start a device model (a generator). It runs until its first yield now."""
        t = [float(self.half), gen]
        self.tasks.append(t)
        self._step_task(t)
        return gen

    def _step_task(self, t):
        try:
            d = next(t[1])
            t[0] += 2.0 * (d if d is not None else 0.5)
        except StopIteration:
            self.tasks.remove(t)

    def _run_tasks(self):
        again = True
        while again:
            again = False
            for t in list(self.tasks):
                if t in self.tasks and t[0] <= self.half + 1e-9:
                    self._step_task(t)
                    again = True

    # ---- board ---------------------------------------------------------------------------
    def drive(self, pin, level):
        m = 1 << (pin & 7)
        if 16 <= pin < 24:
            self.ui = (self.ui | m) if level else (self.ui & ~m)
        elif pin < 8:
            self.ext_oe |= m
            self.ext_out = (self.ext_out | m) if level else (self.ext_out & ~m)
        else:
            raise ValueError(f"pin {pin} is a chip output and cannot be driven")

    def od(self, pin, level):
        if pin >= 8:
            raise ValueError("open-drain drive is for uio pins 0-7")
        m = 1 << pin
        self.ext_pd = (self.ext_pd & ~m) if level else (self.ext_pd | m)

    def release(self, pin):
        if pin < 8:
            self.ext_oe &= ~(1 << pin)
            self.ext_pd &= ~(1 << pin)

    def pull(self, pin, up=True):
        m = 1 << pin
        self.pull_dn = (self.pull_dn & ~m) if up else (self.pull_dn | m)

    def _resolve(self, pad):
        uo, uio_out, uio_oe = pad
        wire = 0
        for i in range(8):
            m = 1 << i
            if self.ext_pd & m:
                v = 0
            elif uio_oe & m:
                v = uio_out >> i & 1
            elif self.ext_oe & m:
                v = self.ext_out >> i & 1
            else:
                v = 0 if self.pull_dn & m else 1
            wire |= v << i
            if uio_oe & m and ((self.ext_oe & m and (uio_out ^ self.ext_out) & m) or (self.ext_pd & m and uio_out & m)):
                self.contention.add(i)
        self._levels = wire | uo << 8 | self.ui << 16
        if self.keep_wave:
            self.wave.append((self.half, self._levels, uio_oe))
        return wire

    def pin(self, pin):
        """Level of a pin on the wire (as of the last simulated half cycle)."""
        return self._levels >> pin & 1

    # ---- running -------------------------------------------------------------------------
    def _cycle(self, **host):
        outs = self.chip.outputs()
        self._run_tasks()
        uio_n = self._resolve(outs[0])
        ui_n = self.ui
        self.half += 1
        self._run_tasks()
        uio_p = self._resolve(outs[1])
        ui_p = self.ui
        self.half += 1
        chip = self.chip
        word = chip.core.x[0].word if chip.core.x is not None else 0
        chip.cycle(ui_in=ui_p, uio_in=uio_p, ui_in_n=ui_n, uio_in_n=uio_n, **host)
        ev = chip.last_cev
        if "exec" in ev:
            t = self.half // 2 - 1                  # the clock cycle that has just been simulated
            pc = ev["exec"] * 4
            self.core_executed += 1
            if self._prof_start is None:
                self._prof_start = t
            if chip.core.xs == "wait":              # this instruction starts a wait
                p = self.profile.setdefault((self._prof_from, pc), [0, 0])
                p[0] = max(p[0], t - self._prof_start + 1)
                p[1] += 1
                self._prof_from, self._prof_start = pc, None
        if self.core_trace is not None and ev and ("exec" in ev or "reg" in ev or "pop" in ev):
            self.core_trace.append((self.half - 2, ev.get("exec"), word, ev, chip.core.cycle - 1))

    def run(self, cycles):
        for _ in range(int(cycles)):
            self._cycle()

    def run_ns(self, t):
        self.run(round(t * 1e-9 * self.clock_hz))

    def run_until(self, pred, max_cycles=1_000_000):
        """Run until pred() is true. Returns True, or False after max_cycles."""
        for _ in range(int(max_cycles)):
            if pred():
                return True
            self._cycle()
        return bool(pred())

    # ---- observation ---------------------------------------------------------------------
    def edges(self, pin, since_half=0):
        """[(time_ns, new_level), ...] of a pin, from the recorded wave."""
        out, prev = [], None
        k = 0.5e9 / self.clock_hz
        for h, lv, _ in self.wave:
            v = lv >> pin & 1
            if prev is not None and v != prev and h >= since_half:
                out.append((h * k, v))
            prev = v
        return out

    def trace_on(self, on=True):
        self.chip.trace = [] if on else None
        self.core_trace = [] if on else None

    def _core_events(self, ev):
        out = []
        if "reg" in ev:
            out.append(f"{rv_isa.reg_name(ev['reg'][0])}={ev['reg'][1]:08x}")
        if "mem" in ev:
            out.append(f"mem[{ev['mem'][0] * 4:03x}]<={ev['mem'][2]:08x}/{ev['mem'][1]:x}")
        if "pw" in ev:
            out.append(f"outword[{ev['pw'][0]:08x}]<={ev['pw'][1] & ev['pw'][0]:08x}")
        if "push" in ev:
            out.append(f"TX{ev['push'][0]}<={ev['push'][1]:08x}")
        if "irq" in ev:
            out.append(f"irq set {ev['irq'][0]:02x} clear {ev['irq'][1]:02x}")
        if "pop" in ev:
            out.append("(the next instruction pops " + ", ".join(f"RX{k}" for k in ev["pop"]) + ")")
        return " ".join(out)

    def trace_text(self, lane=None, last=None):
        """The instruction trace as text, lanes and core in time order.
        Lane lines: time (ns), lane, PC, instruction, registers BEFORE it runs.
        Core lines: time (ns), "C", the core's clock cycle (counted from its start), address,
        label, instruction, what it did.
        lane = 0 or 1: only that lane; lane = "core": only the core."""
        rows = [r for r in (self.chip.trace or []) if lane is None or r[1] == lane]
        out, prev, rep = [], None, 0
        for (t, i, pc, ins, delay, x, y, isr, osr, isc, osc, ex) in rows:
            key = (i, pc, ins, bool(delay), x, y, isr, osr, isc, osc, ex)
            if key == prev:                 # the same instruction again with nothing changed: it is stalled
                rep += 1                    # (or it is a delay tick)
                continue
            if rep:
                out[-1] = (out[-1][0], out[-1][1] + f"   (+{rep} more ticks)")
            prev, rep = key, 0
            p = self.lane_prog.get(i)
            ss, opt = (p.sideset_bits, p.sideset_opt) if p else (0, False)
            text = "(delay)" if delay else disasm(ins, ss, opt)
            out.append((t, f"{t * 0.5e9 / self.clock_hz:10.1f}ns L{i} pc={pc:3d}{'*' if ex else ' '} {text:34s} "
                           f"x={x:08x} y={y:08x} isr={isr:08x}/{isc:<2d} osr={osr:08x}/{osc:<2d}"))
        if rep:
            out[-1] = (out[-1][0], out[-1][1] + f"   (+{rep} more ticks)")
        if lane in (None, "core"):
            for (h, pcw, word, ev, cyc) in (self.core_trace or []):
                if pcw is None:
                    out.append((h, f"{h * 0.5e9 / self.clock_hz:10.1f}ns C  {cyc:6d} {'':42s} {self._core_events(ev)}"))
                    continue
                pc, lab = pcw * 4, ""
                if self.core_prog is not None:
                    names = self.core_prog.label_at(pc)
                    lab = (names[0] + ":") if names else ""
                out.append((h, f"{h * 0.5e9 / self.clock_hz:10.1f}ns C  {cyc:6d} {pc:03x} {lab:10s} "
                               f"{rv_isa.disasm(word, pc):28s} {self._core_events(ev)}"))
        out = [text for _, text in sorted(out, key=lambda r: r[0])]
        if last:
            out = out[-last:]
        return "\n".join(out)

    def _core_label(self, pc):
        if self.core_prog is not None:
            for name, addr in self.core_prog.labels.items():
                if addr == pc and not name.startswith(".L"):
                    return name
            best = None
            for name, addr in self.core_prog.labels.items():
                if addr <= pc and not name.startswith(".L") and (best is None or addr > best[1]):
                    best = (name, addr)
            if best:
                return f"{best[0]}+{pc - best[1]}"
        return f"{pc:#05x}"

    def profile_report(self):
        """The core: worst number of clocks from the first instruction after a wait up to and
        including the next wait instruction, plus the one clock every wait needs, on the paths
        this run took. It is the shortest period that path can keep."""
        rows = []
        for (a, b), (worst, n) in sorted(self.profile.items(), key=lambda kv: (kv[0][1], kv[0][0] or -1)):
            la = self._core_label(a) if a is not None else "start"
            rows.append(f"  from wait at {la:18s} to wait at {self._core_label(b):18s}: worst {worst + 1:4d} "
                        f"clocks ({n} times)")
        return "\n".join(rows)

    def core_state(self):
        """The core as a dict: registers by name, pc of the next instruction, flags."""
        c = self.chip.core
        d = {rv_isa.ABI[i]: c.regs[i] for i in range(1, 16)}
        d.update(pc=c.pc * 4, halted=c.halted, illegal=c.illegal, late=bool(c.late), waiting=c.xs == "wait",
                 cycle=c.cycle, running=bool(self.chip.ctrl_en & self.chip.ctrl_core))
        return d

    def mem(self, addr, n=1):
        """n words of the core's memory from byte address addr, read directly (no host access)."""
        return [self.chip.mem[(addr // 4 + i) % K.MEM_WORDS] for i in range(n)]

    def state(self, lane):
        """The registers of a lane as a dict (for printing or asserting)."""
        l = self.chip.lanes[lane]
        return {"pc": l.pc, "x": l.x, "y": l.y, "isr": l.isr, "isr_count": l.isc, "osr": l.osr,
                "osr_count": l.osc, "tx_level": len(l.tx), "rx_level": len(l.rx), "stalled": l.stalled,
                "delay": l.delay, "crc": l.crc, "coder": l.coder, "flags": l.flags(), "irq": self.chip.irq,
                "enabled": bool(self.chip.ctrl_en >> lane & 1)}

    def rx_words(self, lane):
        """Take every word now in a lane's RX FIFO."""
        out = []
        while self.chip.lanes[lane].rx:
            out.append(self.k.get(lane))
        return out

    def load(self, prog, lane, **kw):
        """k.load() that also remembers the program for trace disassembly."""
        self.lane_prog[lane] = prog
        return self.k.load(prog, lane, **kw)

    def write_vcd(self, path, lanes=True):
        names = [f"uio{i}" for i in range(8)] + [f"uo{i}" for i in range(8)] + [f"ui{i}" for i in range(8)]
        ids = [chr(33 + i) for i in range(24)]
        with open(path, "w") as f:
            f.write(f"$timescale 1ps $end\n$scope module kairos $end\n")
            for n, c in zip(names, ids):
                f.write(f"$var wire 1 {c} {n} $end\n")
            f.write("$upscope $end\n$enddefinitions $end\n")
            prev = None
            k = 0.5e12 / self.clock_hz
            for h, lv, _ in self.wave:
                if lv != prev:
                    f.write(f"#{int(h * k)}\n")
                    for i in range(24):
                        if prev is None or (lv ^ prev) >> i & 1:
                            f.write(f"{lv >> i & 1}{ids[i]}\n")
                    prev = lv


def main(argv=None):
    ap = argparse.ArgumentParser(description="Assemble a .pio file (a lane program) or a .s file (a program "
                                             "for the core) and run it on the Kairos P4 model.")
    ap.add_argument("file")
    ap.add_argument("-D", action="append", default=[], metavar="NAME=VALUE", help="constant for a .s program")
    ap.add_argument("--profile", action="store_true", help="core: worst clocks between waits")
    ap.add_argument("--program", help="program name (default: the first in the file)")
    ap.add_argument("--lane", type=int, default=0)
    ap.add_argument("--cycles", type=int, default=200)
    ap.add_argument("--clock", type=float, default=60e6)
    ap.add_argument("--trace", action="store_true", help="print the instruction trace")
    ap.add_argument("--vcd", help="write a VCD file of all pins")
    ap.add_argument("--list", action="store_true", help="print the assembled listing and stop")
    ap.add_argument("--tx", action="append", default=[], help="word to put in the TX FIFO before starting (repeatable)")
    ap.add_argument("--drive", action="append", default=[], help="PIN=LEVEL held from the start (repeatable)")
    a = ap.parse_args(argv)
    sim = Sim(a.clock, host_timing="fast")
    for d in a.drive:
        p, v = d.split("=")
        sim.drive(int(p), int(v))
    if a.file.endswith(".s"):
        prog = sim.assemble_rv(open(a.file).read(), **{d.split("=")[0]: int(d.split("=")[1], 0) for d in a.D})
        if a.list:
            print(prog.listing())
            return 0
        sim.core_load(prog)
        if a.trace:
            sim.trace_on()
        sim.k.core_start()
        sim.run(a.cycles)
        if a.trace:
            print(sim.trace_text())
        if a.profile:
            print("; worst clocks between waits (busy clocks + 1):")
            print(sim.profile_report())
        st = sim.core_state()
        print(f"; after {a.cycles} cycles: pc={st['pc']:#05x} halted={st['halted']} late={st['late']} "
              + " ".join(f"{k}={st[k]:x}" for k in rv_isa.ABI[1:]))
        if a.vcd:
            sim.write_vcd(a.vcd)
        return 0
    progs = sim.assemble(open(a.file).read())
    prog = progs[a.program] if a.program else next(iter(progs.values()))
    if a.list:
        for addr, text in prog.lines:
            print(f"{addr:3d}  {prog.words[addr]:08x}  {text}")
        print(f"; {len(prog.words)} words, wrap_target={prog.wrap_target}, wrap={prog.wrap}, config={prog.config}")
        return 0
    sim.load(prog, a.lane)
    for w in a.tx:
        sim.k.put(a.lane, int(w, 0))
    if a.trace:
        sim.trace_on()
    sim.k.start(a.lane)
    sim.run(a.cycles)
    if a.trace:
        print(sim.trace_text())
    tx, rx = sim.k.levels(a.lane)
    words = [sim.k.get(a.lane) for _ in range(rx)]
    print(f"; after {a.cycles} cycles: pc={sim.chip.lanes[a.lane].pc} tx_level={tx} rx words={[hex(w) for w in words]}")
    if a.vcd:
        sim.write_vcd(a.vcd)
    return 0


if __name__ == "__main__":
    sys.exit(main())
