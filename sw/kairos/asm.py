"""Kairos assembler.

Accepts Raspberry Pi pioasm syntax (so existing .pio files assemble
unchanged) plus the Kairos extensions described in docs/ARCHITECTURE.md.

    from kairos.asm import assemble
    progs = assemble(open("uart_tx.pio").read())
    p = progs["uart_tx"]          # Program: .words, .wrap_target, .wrap, .config ...

Kairos syntax summary
  conditions   jmp/wait [!]x==y x<y match crcok nextbit txempty rxfull isrfull
               stuffdue alarm timedout stufferr biterr manidle edge irq0..7 pin0..7
  flags        timeout at crc nrzi stuff man noadopt   (written after the operands)
  shadow       jmp/wait [!]shfail   (condition table 2: word bit 28); `noadopt` on a 1-bit
               `out pins, 1` keeps the OSR's bit even if the pin is in the ADOPT mask
  registers    mov dest: crc check mask match tmo alarm coder
               mov src : crc time edge check mask match alarm flags
               in  src : time edge
  arithmetic   add|sub x|y, <src>   add|sub x|y, <0..31>
  directives   .pins .shift .join .clkdiv .ddr .crc .coder .edge .timeout .match
               .status .break   (see the README for details)
"""
import re
import sys

PIO_JMP = {"": 0, "!x": 1, "x--": 2, "!y": 3, "y--": 4, "x!=y": 5, "pin": 6, "!osre": 7}
EXT_COND = {"x==y": 1, "x<y": 2, "match": 3, "crcok": 4, "nextbit": 5, "txempty": 6, "rxfull": 7,
            "isrfull": 8, "stuffdue": 9, "alarm": 10, "timedout": 11, "stufferr": 12, "biterr": 13,
            "manidle": 14, "edge": 15}
EXT_COND.update({f"irq{i}": 16 + i for i in range(8)})
EXT_COND.update({f"pin{i}": 24 + i for i in range(8)})
IN_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "time": 4, "edge": 5, "isr": 6, "osr": 7}
OUT_DST = {"pins": 0, "x": 1, "y": 2, "null": 3, "pindirs": 4, "pc": 5, "isr": 6, "exec": 7}
MOV_DST = {"pins": 0, "x": 1, "y": 2, "pindirs": 3, "exec": 4, "pc": 5, "isr": 6, "osr": 7}
MOV_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "status": 5, "isr": 6, "osr": 7}
MOV_XDST = {"crc": 1, "check": 2, "mask": 3, "match": 4, "tmo": 5, "alarm": 6, "coder": 7}
MOV_X2DST = {"dmatx": 0, "dmarx": 1}        # second destination table (word bit 27)
MAX_WORDS = 256
MOV_XSRC = {"crc": 0, "time": 1, "edge": 2, "check": 3, "mask": 4, "match": 5, "alarm": 6, "flags": 7}
SET_DST = {"pins": 0, "x": 1, "y": 2, "pindirs": 4}
FLAG_BITS = {"timeout": 7, "at": 6}
CODER_FLAGS = {"crc": 5, "nrzi": 4, "stuff": 3, "man": 2, "noadopt": 1}
COND2 = {"shfail": 1, "ev0": 2, "ev1": 3}   # second condition table, selected by word bit 28 (ev0, ev1: P5)

# ---- P5 extended class: word bit 31 = 1 (see ENCODING.md; the layout of the RTL prototype V4) ----
#   [30:27] xop  [25:24] r  [23:16] k  [15:13] m  [12:8] side-set / delay  [7:0] a
XOPS = {"ld": 0, "st": 1, "ldb": 2, "stb": 3, "and": 4, "or": 5, "xor": 6, "shl": 7, "shr": 8,
        "li": 9, "lih": 10, "call": 11, "ret": 12, "mvlr": 13, "add": 14, "sub": 15}
XREG = {"x": 0, "y": 1, "isr": 2, "osr": 3}
XSRC = {"x": 1, "y": 2, "isr": 6, "osr": 7}     # register operand of and/or/xor: PIO's source codes
_XREG_N = {v: k for k, v in XREG.items()}
_XOP_N = {v: k for k, v in XOPS.items()}
EDGE_MODE = {"off": 0, "rise": 1, "fall": 2, "both": 3}
# .resync mode: bit 0 anchor, bit 1 track (register 0x1D bits 7 and 8); trackx = track with the model-only
# experimental rule (register bit 30)
RESYNC_MODE = {"off": 0, "anchor": 1, "track": 2, "both": 3, "trackx": 2 | 1 << 23}


def xword(xop, r=0, k=0, m=0, a=0):
    return 1 << 31 | xop << 27 | (r & 3) << 24 | (k & 0xFF) << 16 | (m & 7) << 13 | (a & 0xFF)

PIN_NAMES = {}
for _i in range(8):
    PIN_NAMES[f"uio{_i}"] = _i
    PIN_NAMES[f"uo{_i}"] = 8 + _i
    PIN_NAMES[f"ui{_i}"] = 16 + _i
    PIN_NAMES[f"v{_i}"] = 24 + _i


class AsmError(Exception):
    pass


class Program:
    def __init__(self, name):
        self.name = name
        self.words = []          # 32-bit instruction words (relative addresses)
        self.relocs = []         # indexes of words whose jump address needs +offset
        self.labels = {}
        self.public = {}
        self.defines = {}
        self.origin = None
        self.wrap_target = None
        self.wrap = None
        self.sideset_bits = 0    # bits of data (not counting the enable bit)
        self.sideset_opt = False
        self.sideset_pindirs = False
        self.config = {}         # field -> value, applied by the loader
        self.data = set()        # indexes of words that are data (.word), not instructions
        self.lines = []          # (address, source line) for listings
        self.warnings = []       # assembler warnings (also printed to stderr)
        self._nocount = {}       # .pins field given without a count -> source line

    def __repr__(self):
        return f"<Program {self.name}: {len(self.words)} words>"


def _num(tok, defines):
    expr = tok.strip()
    for name in sorted(defines, key=len, reverse=True):
        expr = re.sub(rf"\b{re.escape(name)}\b", str(defines[name]), expr)
    if not re.fullmatch(r"[0-9a-fA-FxXbB_+\-*/()<>&|^~% ]+", expr):
        raise AsmError(f"bad number or expression: {tok!r}")
    try:
        return int(eval(expr.replace("/", "//"), {"__builtins__": {}}))  # noqa: S307 (sanitised)
    except Exception as e:  # pragma: no cover - reported to the user
        raise AsmError(f"cannot evaluate {tok!r}: {e}")


def _pin(tok, defines):
    t = tok.strip().lower()
    return PIN_NAMES[t] if t in PIN_NAMES else _num(t, defines)


def _strip_comment(line):
    for mark in (";", "//"):
        i = line.find(mark)
        if i >= 0:
            line = line[:i]
    return line.strip()


def assemble(text):
    """Assemble source text. Returns {program name: Program}."""
    programs = {}
    prog = None
    pending = []                 # instructions to encode after labels are known
    skipping = False
    global_defines = {}
    for lineno, raw in enumerate(text.splitlines(), 1):
        line = raw.rstrip()
        if skipping:
            if line.strip().startswith("%}"):
                skipping = False
            continue
        if line.strip().startswith("%"):
            if "{" in line:
                skipping = True
            continue
        line = _strip_comment(line)
        if not line:
            continue
        try:
            if line.startswith("."):
                parts = line.split(None, 1)
                d, rest = parts[0].lower(), (parts[1] if len(parts) > 1 else "")
                if d == ".program":
                    if prog is not None:
                        _finish(prog, pending)
                    prog = Program(rest.strip())
                    prog.defines.update(global_defines)
                    programs[prog.name] = prog
                    pending = []
                    continue
                if d == ".define":
                    toks = rest.split()
                    if toks[0].lower() == "public":
                        toks = toks[1:]
                    target = prog.defines if prog else global_defines
                    target[toks[0]] = _num(" ".join(toks[1:]), target)
                    continue
                if prog is None:
                    if d in (".pio_version", ".lang_opt"):
                        continue
                    raise AsmError(f"{d} before .program")
                if d == ".word":             # P5: data words in the lane's memory (comma separated)
                    for v in rest.split(","):
                        pending.append((".word " + v.strip(), lineno))
                    continue
                _directive(prog, d, rest, len(pending), lineno)
                continue
            if prog is None:
                raise AsmError("instruction before .program")
            m = re.match(r"^((?i:public)\s+)?([A-Za-z_][\w]*)\s*:\s*(.*)$", line)
            if m:
                name = m.group(2)
                prog.labels[name] = len(pending)
                if m.group(1):
                    prog.public[name] = len(pending)
                line = m.group(3).strip()
                if not line:
                    continue
            pending.append((line, lineno))
        except AsmError as e:
            raise AsmError(f"line {lineno}: {e}") from None
    if prog is not None:
        _finish(prog, pending)
    return programs


def _kv(rest):
    out = {}
    for part in re.findall(r"(\w+)(?:\s*=\s*([^\s]+(?:\s*,\s*[^\s=]+)?))?", rest):
        out[part[0].lower()] = part[1]
    return out


def _directive(prog, d, rest, addr, lineno):
    cfg, D = prog.config, prog.defines
    toks = rest.split()
    low = [t.lower() for t in toks]
    if d == ".origin":
        prog.origin = _num(rest, D)
    elif d == ".side_set":
        prog.sideset_bits = _num(toks[0], D)
        prog.sideset_opt = "opt" in low
        prog.sideset_pindirs = "pindirs" in low
    elif d == ".wrap_target":
        prog.wrap_target = addr
    elif d == ".wrap":
        prog.wrap = addr - 1
    elif d == ".resync":         # P5: .resync pin=ui3 edge=fall mode=anchor|track|both|trackx
        kv = _kv(rest)
        cfg["resync"] = (_pin(kv["pin"], D), EDGE_MODE[kv.get("edge", "fall").lower()],
                         RESYNC_MODE[kv.get("mode", "track").lower()])
    elif d in (".ev0", ".ev1"):  # P5: .ev0 pin=ui3 edge=rise|fall|both
        kv = _kv(rest)
        cfg[d[1:]] = (_pin(kv["pin"], D), EDGE_MODE[kv.get("edge", "both").lower()])
    elif d == ".evvec":          # P5: .evvec LABEL ev0|ev1|both
        cfg["evvec_label"] = toks[0]
        cfg["evvec_en"] = {"ev0": 1, "ev1": 2, "both": 3}[low[1] if len(low) > 1 else "both"]
    elif d == ".out_sticky":     # P5 (PIO OUT_STICKY)
        cfg["out_sticky"] = 1
    elif d == ".out_en":         # P5 (PIO INLINE_OUT_EN): .out_en BIT
        cfg["out_en_sel"] = _num(toks[0], D)
    elif d in (".lang_opt", ".pio_version", ".mov_status"):
        if d == ".mov_status":
            _status(cfg, low, D)
    elif d == ".clock_div" or d == ".clkdiv":
        v = float(rest)
        cfg["clkdiv_int"] = int(v)
        cfg["clkdiv_frac"] = int(round((v - int(v)) * 256)) & 0xFF
    elif d == ".fifo":
        cfg["join"] = {"txrx": 0, "tx": 1, "rx": 2}.get(low[0], 0)
    elif d == ".join":
        cfg["join"] = {"none": 0, "tx": 1, "rx": 2}[low[0]]
    elif d in (".in", ".out"):
        key = "in" if d == ".in" else "out"
        if low and low[0].isdigit() and key == "out":
            cfg["out_count"] = int(low[0])
        if "left" in low:
            cfg[f"{key}_right"] = 0
        if "right" in low:
            cfg[f"{key}_right"] = 1
        if "auto" in low:
            cfg["autopush" if key == "in" else "autopull"] = 1
            nums = [t for t in low[1:] if t.isdigit()]
            if nums:
                cfg["push_thresh" if key == "in" else "pull_thresh"] = int(nums[-1])
    elif d == ".set":
        cfg["set_count"] = _num(toks[0], D)
    elif d == ".pins":
        for k, v in _kv(rest).items():
            vals = [x for x in v.split(",") if x]
            if k == "out":
                cfg["out_base"] = _pin(vals[0], D)
                if len(vals) > 1:
                    cfg["out_count"] = _num(vals[1], D)
                else:
                    prog._nocount["out"] = lineno
            elif k == "set":
                cfg["set_base"] = _pin(vals[0], D)
                if len(vals) > 1:
                    cfg["set_count"] = _num(vals[1], D)
                else:
                    prog._nocount["set"] = lineno
            elif k == "in":
                cfg["in_base"] = _pin(vals[0], D)
            elif k == "side":
                cfg["side_base"] = _pin(vals[0], D)
            elif k == "jmp":
                cfg["jmp_pin"] = _pin(vals[0], D)
            else:
                raise AsmError(f"unknown .pins field {k}")
    elif d == ".shift":
        for k, v in _kv(rest).items():
            if k in ("out", "in"):
                cfg[f"{k}_right"] = 1 if v.lower() == "right" else 0
            elif k == "autopull":
                cfg["autopull"], cfg["pull_thresh"] = 1, _num(v, D) if v else 32
            elif k == "autopush":
                cfg["autopush"], cfg["push_thresh"] = 1, _num(v, D) if v else 32
            elif k in ("pull", "push"):
                cfg[f"{k}_thresh"] = _num(v, D)
            else:
                raise AsmError(f"unknown .shift field {k}")
    elif d == ".ddr":
        cfg["ddr"] = 1
    elif d == ".crc":
        kv = _kv(rest)
        w = _num(kv["width"], D)
        cfg["crc_width"] = w
        cfg["crc_poly"] = (_num(kv["poly"], D) << (32 - w)) & 0xFFFFFFFF
        if "init" in kv:
            cfg["crc_init"] = (_num(kv["init"], D) << (32 - w)) & 0xFFFFFFFF
        cfg["crc_refout"] = int("refout" in kv)
        cfg["crc_xorout"] = int("xorout" in kv)
        if "check" in kv:
            cfg["check"] = (_num(kv["check"], D) << (32 - w)) & 0xFFFFFFFF
    elif d == ".coder":
        kv = _kv(rest)
        if "run" in kv:
            cfg["coder_run"] = _num(kv["run"], D) & 7
        if "mode" in kv:
            cfg["coder_mode"] = {"ones": 0, "equal": 1}[kv["mode"].lower()]
        if "man" in kv:
            cfg["man_pol"] = {"ieee": 0, "thomas": 1}[kv["man"].lower()]
        if "manrx" in kv:
            cfg["man_rx"] = 1
        if "mant" in kv:
            cfg["man_t"] = _num(kv["mant"], D)
    elif d == ".edge":
        kv = _kv(rest)
        cfg["edge_pin"] = _pin(kv["pin"], D)
        cfg["edge_mode"] = {"off": 0, "rise": 1, "fall": 2, "both": 3}[kv.get("mode", "both").lower()]
    elif d == ".timeout":
        kv = _kv(rest)
        if "ticks" in kv:
            cfg["tmo"] = _num(kv["ticks"], D)
        if "vector" in kv:
            cfg["tmo_vector_label"] = kv["vector"]
    elif d == ".match":
        kv = _kv(rest)
        cfg["match"] = _num(kv.get("value", "0"), D)
        cfg["mask"] = _num(kv.get("mask", "0xFFFFFFFF"), D)
    elif d == ".status":
        _status(cfg, low, D)
    elif d == ".break":
        cfg["break_label"] = toks[0]
    else:
        raise AsmError(f"unknown directive {d}")


def _status(cfg, low, D):
    if "tx" in low or "txfifo" in low:
        cfg["status_sel"] = 0
    elif "rx" in low or "rxfifo" in low:
        cfg["status_sel"] = 1
    else:
        cfg["status_sel"] = 2
    nums = [t for t in low if re.fullmatch(r"\d+|0x[0-9a-f]+", t)]
    if nums:
        cfg["status_n"] = _num(nums[-1], D)


def _warn(prog, msg):
    prog.warnings.append(msg)
    print(f"kairos.asm: warning: program {prog.name}: {msg}", file=sys.stderr)


def _finish(prog, pending):
    # A pin group given as `.pins out=uio3` (no `,count`) keeps a count of 0 unless `.out n` /
    # `.set n` sets it elsewhere: `out pins` / `set pins` then drive nothing, silently.
    for field, lineno in prog._nocount.items():
        if not prog.config.get(field + "_count", 0):
            _warn(prog, f"line {lineno}: `.pins {field}=` has no pin count (write `{field}=<base>,<count>`); "
                        f"the {field} pin count is 0, so `{field} pins` and `{field} pindirs` change no pin")
    if prog.wrap_target is None:
        prog.wrap_target = 0
    if prog.wrap is None or prog.wrap < 0:
        prog.wrap = len(pending) - 1
    for addr, (text, lineno) in enumerate(pending):
        try:
            if text.startswith(".word "):
                word, reloc = _num(text[6:], prog.defines) & 0xFFFFFFFF, False
                prog.data.add(addr)
            else:
                word, reloc = _encode(prog, text)
        except AsmError as e:
            raise AsmError(f"line {lineno}: {e} ({text!r})") from None
        prog.words.append(word)
        if reloc:
            prog.relocs.append(addr)
        prog.lines.append((addr, text))
    if len(prog.words) > MAX_WORDS:
        raise AsmError(f"program {prog.name} has {len(prog.words)} instructions (max {MAX_WORDS})")
    for key in ("tmo_vector_label", "break_label", "evvec_label"):
        if key in prog.config:
            lab = prog.config[key]
            if lab not in prog.labels:
                raise AsmError(f"unknown label {lab}")


def _split_mods(text, prog):
    """Split 'op args side N [D] flags' into (op, args, side, delay, flags)."""
    D = prog.defines
    delay = 0
    m = re.search(r"\[([^\]]+)\]\s*$", text)
    if m:
        delay = _num(m.group(1), D)
        text = text[:m.start()].strip()
    side = None
    m = re.search(r"\bside\s+(\S+)\s*$", text)
    if not m:
        m = re.search(r"\bside\s+(\S+)", text)
    if m:
        side = _num(m.group(1), D)
        text = (text[:m.start()] + text[m.end():]).strip()
    flags = set()
    toks = text.split()
    # A trailing flag word ends the instruction; a word right after a comma
    # is an operand instead (mov osr, crc).
    while (len(toks) > 1 and toks[-1].lower() in (set(FLAG_BITS) | set(CODER_FLAGS))
           and not toks[-2].endswith(",")):
        flags.add(toks.pop().lower())
    text = " ".join(toks)
    parts = text.split(None, 1)
    return parts[0].lower(), (parts[1] if len(parts) > 1 else ""), side, delay, flags


def _encode(prog, text):
    D = prog.defines
    mem = None
    m = re.match(r"^\s*(ld|st|ldb|stb)\s+(\w+)\s*,\s*\[([^\]]*)\](.*)$", text, re.I)
    if m:                        # the first [...] of a memory instruction is its address, not a delay
        mem = m.group(3).strip()
        text = f"{m.group(1)} {m.group(2)}, 0 {m.group(4)}"
    op, args, side, delay, flags = _split_mods(text, prog)
    E = 0
    reloc = False
    a = [x.strip() for x in args.split(",")] if args else []
    al = [x.lower() for x in a]

    def target(tok):
        if tok in prog.labels:
            return prog.labels[tok], True
        return _num(tok, D), False

    if op == "nop":
        op, al, a = "mov", ["y", "y"], ["y", "y"]

    c2 = False
    if op in ("ld", "st", "ldb", "stb"):
        if mem is None or al[0] not in XREG:
            raise AsmError(f"{op} needs: {op} x|y|isr|osr, [address]")
        base, kt = 0, mem
        mm = re.match(r"^(x|y)\s*(?:\+\s*(.+))?$", mem, re.I)
        if mm:
            base, kt = XREG[mm.group(1).lower()] + 1, (mm.group(2) or "0")
        k, reloc = target(kt.strip())
        byte = op in ("ldb", "stb")
        if reloc and byte:
            k *= 4
        if not 0 <= k <= (1023 if byte else 255):
            raise AsmError(f"address constant {k} out of range (0..{1023 if byte else 255})")
        word = xword(XOPS[op], XREG[al[0]], k, base, k >> 8)      # bytes: address = {a[1:0], k}
    elif op in ("and", "or", "xor") or (op in ("add", "sub") and len(al) == 2 and al[0] in ("x", "y")
                                         and al[1] not in MOV_SRC and re.fullmatch(r"[\d(].*|0x.*", al[1])
                                         and _num(a[1], D) > 31):
        # and/or/xor with a register or a 16-bit constant; add/sub with a constant above 31 (a constant
        # up to 31 and a register operand keep P4's words)
        if len(al) != 2 or al[0] not in ("x", "y"):
            raise AsmError(f"{op} destination must be x or y")
        if al[1] in XSRC:
            word = xword(XOPS[op], XREG[al[0]], 0, 0, XSRC[al[1]])
        else:
            v = _num(a[1], D)
            if not 0 <= v <= 0xFFFF:
                raise AsmError(f"{op} source must be x, y, isr, osr or a number 0..65535")
            word = xword(XOPS[op], XREG[al[0]], v >> 8, 4, v)
    elif op in ("shl", "shr"):
        if len(al) != 2 or al[0] not in ("x", "y"):
            raise AsmError(f"{op} needs x or y and a shift of 1..31")
        v = _num(a[1], D)
        if not 1 <= v <= 31:
            raise AsmError(f"{op} needs x or y and a shift of 1..31")
        word = xword(XOPS[op], XREG[al[0]], 0, 0, v)
    elif op in ("li", "lih"):
        if len(al) != 2 or al[0] not in XREG:
            raise AsmError(f"{op} destination must be x, y, isr or osr")
        v, reloc = target(a[1])
        if not 0 <= v <= 0xFFFF:
            raise AsmError(f"{op} constant {v} out of range (0..65535)")
        word = xword(XOPS[op], XREG[al[0]], v >> 8, 0, v)
    elif op == "call":
        dest, reloc = target(a[0])
        if not 0 <= dest < MAX_WORDS:
            raise AsmError(f"call target {dest} out of range")
        word = xword(XOPS[op], 0, 0, 0, dest)
    elif op == "ret":
        word = xword(XOPS[op])
    elif op == "mov" and len(al) == 2 and "lr" in al:
        if sorted(al) != ["lr", "y"]:
            raise AsmError("mov with lr: the other operand must be y (mov y, lr / mov lr, y)")
        word = xword(XOPS["mvlr"], 0, 0, int(al[0] == "lr"), 0)
    elif op == "jmp":
        toks = args.replace(",", " ").split()
        cond = toks[0].lower() if len(toks) > 1 else ""
        dest, reloc = target(toks[-1])
        if cond in PIO_JMP:
            hi, code = PIO_JMP[cond], 0
        else:
            inv = cond.startswith("!")
            c = cond[1:] if inv else cond
            if c == "pin":
                hi, code = 6, 0
            elif c in COND2:
                hi, code = 0, COND2[c]
                c2 = True
            elif c in EXT_COND:
                hi, code = 0, EXT_COND[c]
            else:
                raise AsmError(f"unknown jmp condition {cond}")
            E |= inv << 5
            E |= code
        if not 0 <= dest < MAX_WORDS:
            raise AsmError(f"jump target {dest} out of range")
        word = (0 << 13) | (hi << 5) | (dest & 0x1F) | (dest >> 5) << 24 | c2 << 28
    elif op == "wait":
        toks = args.replace(",", " ").replace("+", " + ").split()
        lt = [t.lower() for t in toks]
        if lt and lt[0] not in ("0", "1") and not re.fullmatch(r"[0-9].*", lt[0]):
            c = lt[0]
            inv = c.startswith("!")
            c = c[1:] if inv else c
            if c in COND2:
                E |= inv << 5 | COND2[c]
                word = (1 << 13) | 1 << 28
            elif c not in EXT_COND:
                raise AsmError(f"unknown wait condition {lt[0]}")
            else:
                E |= inv << 5 | EXT_COND[c]
                word = (1 << 13)
        else:
            pol = _num(toks[0], D)
            src = lt[1]
            if src == "gpio":
                word = (1 << 13) | (pol << 7) | (0 << 5) | (_num(toks[2], D) & 0x1F)
            elif src == "pin":
                word = (1 << 13) | (pol << 7) | (1 << 5) | (_num(toks[2], D) & 0x1F)
            elif src == "irq":
                idx, mode = _irq_index(lt[2:], D)
                word = (1 << 13) | (pol << 7) | (2 << 5) | mode << 3 | idx
            elif src == "jmppin":
                off = _num(toks[3], D) if len(toks) > 3 and toks[2] == "+" else 0
                word = (1 << 13) | (pol << 7) | (3 << 5) | (off & 3)
            else:
                raise AsmError(f"unknown wait source {src}")
    elif op == "in":
        if al[0] not in IN_SRC:
            raise AsmError(f"unknown in source {a[0]}")
        n = _num(a[1], D)
        word = (2 << 13) | (IN_SRC[al[0]] << 5) | (n & 0x1F)
    elif op == "out":
        if al[0] not in OUT_DST:
            raise AsmError(f"unknown out destination {a[0]}")
        n = _num(a[1], D)
        word = (3 << 13) | (OUT_DST[al[0]] << 5) | (n & 0x1F)
    elif op in ("push", "pull"):
        words = set(al[0].split()) if al else set()
        block = 0 if "noblock" in words else 1
        cond = 1 if ("iffull" in words or "ifempty" in words) else 0
        word = (4 << 13) | ((op == "pull") << 7) | (cond << 6) | (block << 5)
    elif op in ("mov", "add", "sub"):
        dst, src = al[0], al[1]
        if op in ("add", "sub") and re.fullmatch(r"[\d(].*|0x.*", src) and src not in MOV_SRC:
            v = _num(a[1], D)
            if dst not in ("x", "y") or not 0 <= v < 32:
                raise AsmError("add/sub immediate needs x or y and a value 0..31")
            E |= 1 << 5 | (op == "sub") << 4
            word = (7 << 13) | (SET_DST[dst] << 5) | v
        else:
            mop = 0
            if src.startswith("::"):
                mop, src = 2, src[2:].strip()
            elif src.startswith("!") or src.startswith("~"):
                mop, src = 1, src[1:].strip()
            if src in MOV_SRC:
                s = MOV_SRC[src]
            elif src in MOV_XSRC:
                s = 4
                if op != "mov":
                    raise AsmError("add/sub cannot use extended sources")
                E |= MOV_XSRC[src]
            else:
                raise AsmError(f"unknown mov source {src}")
            x2 = 0
            if dst in MOV_X2DST:
                if op != "mov":
                    raise AsmError("add/sub destination must be x or y")
                E |= MOV_X2DST[dst] << 3
                dcode, x2 = 0, 1 << 27
            elif dst in MOV_XDST:
                if op != "mov":
                    raise AsmError("add/sub destination must be x or y")
                E |= MOV_XDST[dst] << 3
                dcode = 0
            elif dst in MOV_DST:
                dcode = MOV_DST[dst]
            else:
                raise AsmError(f"unknown mov destination {dst}")
            if op in ("add", "sub"):
                if dst not in ("x", "y"):
                    raise AsmError("add/sub destination must be x or y")
                if src not in ("x", "y", "isr", "osr") or mop:
                    raise AsmError("add/sub source must be x, y, isr or osr (no ! or ::), or a number 0..31")
                E |= 1 if op == "add" else 2
            word = (5 << 13) | (dcode << 5) | (mop << 3) | s | x2
    elif op == "irq":
        toks = [t for t in args.split()]
        lt = [t.lower() for t in toks]
        clr = wait = 0
        if lt and lt[0] in ("set", "nowait", "wait", "clear"):
            mode = lt.pop(0)
            toks.pop(0)
            clr, wait = int(mode == "clear"), int(mode == "wait")
        idx, imode = _irq_index(lt, D)
        word = (6 << 13) | (clr << 6) | (wait << 5) | imode << 3 | idx
    elif op == "set":
        if al[0] not in SET_DST:
            raise AsmError(f"unknown set destination {a[0]}")
        word = (7 << 13) | (SET_DST[al[0]] << 5) | (_num(a[1], D) & 0x1F)
    else:
        raise AsmError(f"unknown instruction {op}")

    if word >> 31 & 1 and flags:
        raise AsmError(f"{', '.join(sorted(flags))} cannot be used with {op}")
    for f in flags:
        if f in FLAG_BITS:
            E |= 1 << FLAG_BITS[f]
        else:
            if op not in ("in", "out"):
                raise AsmError(f"{f} only applies to in/out")
            E |= 1 << CODER_FLAGS[f]

    # side-set and delay
    nbits = prog.sideset_bits + (1 if prog.sideset_opt else 0)
    dbits = 5 - nbits
    if delay >= (1 << dbits):
        raise AsmError(f"delay {delay} too large (max {(1 << dbits) - 1})")
    field = delay
    if side is not None:
        if prog.sideset_bits == 0:
            raise AsmError("side-set used but .side_set not declared")
        sv = side & ((1 << prog.sideset_bits) - 1)
        if prog.sideset_opt:
            sv |= 1 << prog.sideset_bits
        field |= sv << dbits
    word |= field << 8
    return (E << 16) | word, reloc


def relocate(word, offset):
    """A word that holds an address inside its own program, moved by `offset` (used by loaders):
    a JMP (8-bit target), or in the P5 extended class a call (target), ld/st (word address),
    ldb/stb (byte address) or li (constant = word address)."""
    if word >> 31 & 1:
        xop = word >> 27 & 15
        if xop == XOPS["call"]:
            t = (word & 0xFF) + offset
            if not 0 <= t < MAX_WORDS:
                raise AsmError(f"relocated call target {t} out of range")
            return (word & ~0xFF) | t
        if xop <= XOPS["st"]:
            k = (word >> 16 & 0xFF) + offset
            if not 0 <= k <= 255:
                raise AsmError(f"relocated address {k} out of range")
            return (word & ~0x00FF0000) | k << 16
        if xop <= XOPS["stb"]:
            k = ((word & 3) << 8 | (word >> 16 & 0xFF)) + 4 * offset
            if not 0 <= k <= 1023:
                raise AsmError(f"relocated address {k} out of range")
            return (word & ~0x00FF0003) | (k & 0xFF) << 16 | k >> 8
        if xop == XOPS["li"]:
            k = ((word >> 16 & 0xFF) << 8 | (word & 0xFF)) + offset
            return (word & ~0x00FF00FF) | (k >> 8 & 0xFF) << 16 | (k & 0xFF)
        raise AsmError("this extended instruction holds no address")
    t = ((word >> 24 & 7) << 5 | (word & 0x1F)) + offset
    if not 0 <= t < MAX_WORDS:
        raise AsmError(f"relocated jump target {t} out of range")
    return (word & ~0x0700001F) | (t & 0x1F) | (t >> 5) << 24


def _irq_index(lt, D):
    mode = 0
    toks = [t for t in lt if t]
    if toks and toks[0] in ("prev", "next"):
        mode = 1 if toks.pop(0) == "prev" else 3
    idx = _num(toks[0], D) & 7
    if len(toks) > 1 and toks[1] == "rel":
        mode = 2
    return idx, mode


# ---------------------------------------------------------------------- disassembler
_JMP_N = {v: k for k, v in PIO_JMP.items()}
_COND_N = {v: k for k, v in EXT_COND.items()}
_COND2_N = {v: k for k, v in COND2.items()}
_IN_N = {v: k for k, v in IN_SRC.items()}
_OUT_N = {v: k for k, v in OUT_DST.items()}
_MD_N = {v: k for k, v in MOV_DST.items()}
_MS_N = {v: k for k, v in MOV_SRC.items()}
_XD_N = {v: k for k, v in MOV_XDST.items()}
_XS_N = {v: k for k, v in MOV_XSRC.items()}
_SET_N = {v: k for k, v in SET_DST.items()}


def disasm(word, sideset_bits=0, sideset_opt=False):
    """One instruction word (16, 24 or 32 bit) as text."""
    E, op, ds, arg = word >> 16 & 0xFF, word >> 13 & 7, word >> 8 & 0x1F, word & 0xFF
    F = word >> 24 & 0xFF
    nb = sideset_bits + sideset_opt
    delay = ds & ((1 << (5 - nb)) - 1)
    ss = ds >> (5 - nb) if nb else None
    flags = []
    if word >> 31 & 1:           # P5 extended class
        xop, reg, k, m = word >> 27 & 15, _XREG_N[word >> 24 & 3], word >> 16 & 0xFF, word >> 13 & 7
        name = _XOP_N.get(xop, "?")
        op = 0                   # (no trailing flags)
        E = 0
        d = "y" if word >> 24 & 1 else "x"
        if xop <= 3:
            kk = (arg & 3) << 8 | k if xop >= 2 else k
            base = {0: "", 1: "x", 2: "y", 3: ""}[m & 3]
            adr = f"{base}+{kk}" if base and kk else base or str(kk)
            s = f"{name} {reg}, [{adr}]"
        elif xop in (4, 5, 6, 14, 15):
            if m >> 2 & 1:
                s = f"{name} {d}, {k << 8 | arg}"
            else:
                s = f"{name} {d}, " + (("osr" if arg & 1 else "isr") if arg & 4 else ("x" if arg & 1 else "y"))
        elif xop in (7, 8):
            s = f"{name} {d}, {arg & 31}"
        elif xop in (9, 10):
            s = f"{name} {reg}, {k << 8 | arg:#x}"
        elif xop == 11:
            s = f"call {arg}"
        elif xop == 12:
            s = "ret"
        else:
            s = "mov lr, y" if m & 1 else "mov y, lr"
    elif op == 0:
        code, inv = E & 0x1F, E >> 5 & 1
        if code:
            c = ("!" if inv else "") + (_COND2_N.get(code, "?") if F >> 4 & 1 else _COND_N[code]) + " "
        else:
            c = (("!" if inv else "") + _JMP_N[arg >> 5 & 7] + " ") if (arg >> 5 & 7) or inv else ""
        s = f"jmp {c}{(F & 7) << 5 | arg & 0x1F}"
    elif op == 1:
        code, inv = E & 0x1F, E >> 5 & 1
        if code:
            s = "wait " + ("!" if inv else "") + (_COND2_N.get(code, "?") if F >> 4 & 1 else _COND_N[code])
        else:
            src = ("gpio", "pin", "irq", "jmppin")[arg >> 5 & 3]
            if src == "irq":
                s = f"wait {arg >> 7 & 1} irq {arg & 7}" + (" rel" if (arg >> 3 & 3) == 2 else "")
            else:
                s = f"wait {arg >> 7 & 1} {src} {arg & 0x1F}"
    elif op == 2:
        s = f"in {_IN_N[arg >> 5 & 7]}, {arg & 0x1F or 32}"
    elif op == 3:
        s = f"out {_OUT_N[arg >> 5 & 7]}, {arg & 0x1F or 32}"
    elif op == 4:
        if arg & 0x1F:
            s = f".word {word & 0xFFFF:#06x}"
        else:
            kind = "pull" if arg & 0x80 else "push"
            s = kind + (" ifempty" if kind == "pull" and arg & 0x40 else "") + \
                (" iffull" if kind == "push" and arg & 0x40 else "") + ("" if arg & 0x20 else " noblock")
    elif op == 5:
        mop = ("", "!", "::", "")[arg >> 3 & 3]
        src = _XS_N[E & 7] if (arg & 7) == 4 else _MS_N.get(arg & 7, "?")
        dst = _XD_N[E >> 3 & 7] if E >> 3 & 7 else _MD_N[arg >> 5 & 7]
        if F >> 3 & 1:
            dst = {0: "dmatx", 1: "dmarx"}.get(E >> 3 & 7, "?")
        alu = E & 7 if (arg & 7) != 4 and not E >> 3 & 7 and not F >> 3 & 1 else 0
        name = {1: "add", 2: "sub"}.get(alu, "mov")
        s = f"{name} {dst}, {mop}{src}"
    elif op == 6:
        mode = "clear " if arg & 0x40 else "wait " if arg & 0x20 else ""
        s = f"irq {mode}{arg & 7}" + (" rel" if (arg >> 3 & 3) == 2 else "")
    else:
        if E >> 5 & 1:
            s = f"{'sub' if E >> 4 & 1 else 'add'} {_SET_N.get(arg >> 5 & 7, '?')}, {arg & 0x1F}"
        else:
            s = f"set {_SET_N.get(arg >> 5 & 7, '?')}, {arg & 0x1F}"
    if op in (2, 3):
        flags += [f for f, b in CODER_FLAGS.items() if E >> b & 1]
    if E >> 7 & 1 and op not in (0, 7):
        flags.append("timeout")
    if E >> 6 & 1 and op != 0:
        flags.append("at")
    if flags:
        s += " " + " ".join(flags)
    if ss is not None and (not sideset_opt or ss >> sideset_bits & 1):
        s += f" side {ss & ((1 << sideset_bits) - 1)}"
    if delay:
        s += f" [{delay}]"
    return s
