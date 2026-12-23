"""A small RV32E assembler for the core of Kairos P4 (GNU-like syntax, port names for x16..x31).

    from kairos.rv.asm import assemble
    prog = assemble(open("uart_tx.s").read(), defines={"BIT": 8333})
    prog.words      # list of 32-bit words, index = word address (byte address / 4)
    prog.symbols    # {"label": byte address, "CONST": value}
    prog.listing()  # text listing

Command line:  python3 -m kairos.rv.asm prog.s [-D NAME=value ...] [-o prog.hex] [-l]

See USER_GUIDE.md for the syntax.
"""
import ast
import operator
import re
import sys

from . import isa
from .isa import (BRANCHES, I_OPS, LOADS, MASK32, R_OPS, REG_NAMES, SH_OPS, STORES,
                  enc_b, enc_i, enc_j, enc_r, enc_s, enc_u)

MEM_WORDS = 512
MEM_BYTES = MEM_WORDS * 4


class AsmError(Exception):
    pass


# ---- expressions -----------------------------------------------------------------------------
_BIN = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.FloorDiv: operator.floordiv,
        ast.Div: operator.floordiv, ast.Mod: operator.mod, ast.LShift: operator.lshift, ast.RShift: operator.rshift,
        ast.BitAnd: operator.and_, ast.BitOr: operator.or_, ast.BitXor: operator.xor}
_UN = {ast.USub: operator.neg, ast.UAdd: operator.pos, ast.Invert: operator.invert}


class Undefined(Exception):
    pass


def _hi(v):
    return ((v + 0x800) >> 12) & 0xFFFFF


def _lo(v):
    return isa.sext(v, 12)


_CMP = {ast.Eq: operator.eq, ast.NotEq: operator.ne, ast.Lt: operator.lt, ast.LtE: operator.le,
        ast.Gt: operator.gt, ast.GtE: operator.ge}


def evaluate(text, symbols, compare=False):
    """Evaluate an integer expression. Symbols come from `symbols`; %hi(x) and %lo(x) are supported.
    With compare=True (used by .if) the comparisons == != < <= > >= are allowed too."""
    src = text.strip()
    src = re.sub(r"\.L(\d+)_(\d+)", r"__L\1_\2", src)
    src = re.sub(r"%hi\s*\(", "__hi(", src)
    src = re.sub(r"%lo\s*\(", "__lo(", src)
    src = re.sub(r"'(\\.|[^\\'])'", lambda m: str(ord(ast.literal_eval(m.group(0)))), src)
    try:
        tree = ast.parse(src, mode="eval")
    except SyntaxError:
        raise AsmError(f"cannot parse expression '{text.strip()}'")

    def ev(n):
        if isinstance(n, ast.Expression):
            return ev(n.body)
        if isinstance(n, ast.Constant) and isinstance(n.value, int):
            return n.value
        if isinstance(n, ast.Name):
            name = re.sub(r"^__L(\d+)_(\d+)$", r".L\1_\2", n.id)
            if name in symbols:
                return symbols[name]
            raise Undefined(re.sub(r"^\.L(\d+)_\d+$", r"local label \1", name))
        if isinstance(n, ast.BinOp) and type(n.op) in _BIN:
            return _BIN[type(n.op)](ev(n.left), ev(n.right))
        if isinstance(n, ast.UnaryOp) and type(n.op) in _UN:
            return _UN[type(n.op)](ev(n.operand))
        if compare and isinstance(n, ast.Compare) and len(n.ops) == 1 and type(n.ops[0]) in _CMP:
            return int(_CMP[type(n.ops[0])](ev(n.left), ev(n.comparators[0])))
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in ("__hi", "__lo") and len(n.args) == 1:
            v = ev(n.args[0])
            return _hi(v) if n.func.id == "__hi" else _lo(v)
        raise AsmError(f"unsupported expression '{text.strip()}'")

    return ev(tree)


# ---- program object --------------------------------------------------------------------------
class Program:
    def __init__(self):
        self.words = [0] * MEM_WORDS
        self.used = [False] * MEM_WORDS
        self.symbols = {}
        self.labels = {}          # label -> byte address
        self.lines = []           # (byte address, n_words, source line number, source text)
        self.size_words = 0       # highest used word + 1

    def label_at(self, addr):
        return [k for k, v in self.labels.items() if v == addr]

    def listing(self):
        out = []
        for addr, n, lineno, text in self.lines:
            if n == 0:
                out.append(f"                      {text}")
                continue
            for i in range(n):
                w = self.words[(addr >> 2) + i]
                src = text if i == 0 else ""
                out.append(f"{addr + 4 * i:03x}: {w:08x}  {src}")
        return "\n".join(out)

    def hex(self, n=None):
        """Text for $readmemh: one 32-bit word per line."""
        n = self.size_words if n is None else n
        return "\n".join(f"{w:08x}" for w in self.words[:n]) + "\n"

    def disassemble(self):
        out = []
        for i in range(self.size_words):
            lab = "".join(f"{l}:\n" for l in self.label_at(4 * i))
            out.append(f"{lab}  {4 * i:03x}: {self.words[i]:08x}  {isa.disasm(self.words[i], 4 * i)}")
        return "\n".join(out)


# ---- parsing helpers -------------------------------------------------------------------------
def _strip_comment(line):
    out, q = [], None
    i = 0
    while i < len(line):
        c = line[i]
        if q:
            out.append(c)
            if c == "\\" and i + 1 < len(line):
                out.append(line[i + 1]); i += 1
            elif c == q:
                q = None
        elif c in "\"'":
            q = c; out.append(c)
        elif c == "#" or c == ";" or line.startswith("//", i):
            break
        else:
            out.append(c)
        i += 1
    return "".join(out).strip()


def _split_operands(s):
    out, depth, cur, q = [], 0, [], None
    for c in s:
        if q:
            cur.append(c)
            if c == q:
                q = None
        elif c in "\"'":
            q = c; cur.append(c)
        elif c == "(":
            depth += 1; cur.append(c)
        elif c == ")":
            depth -= 1; cur.append(c)
        elif c == "," and depth == 0:
            out.append("".join(cur).strip()); cur = []
        else:
            cur.append(c)
    if cur or out:
        out.append("".join(cur).strip())
    return [o for o in out if o != ""] if len(out) == 1 else out


def _reg(tok):
    t = tok.strip().lower()
    if t in REG_NAMES:
        return REG_NAMES[t]
    if t in isa.RV32I_ONLY:
        raise AsmError(f"register '{tok}' does not exist in RV32E (only x0-x15 / zero ra sp gp tp t0-t2 s0 s1 a0-a5; "
                       f"x16-x31 are ports)")
    raise AsmError(f"unknown register '{tok}'")


def _is_reg(tok):
    return tok.strip().lower() in REG_NAMES


_MEM_RE = re.compile(r"^(.*)\(\s*([A-Za-z_][A-Za-z0-9_]*)\s*\)$")


_EQU_RE1 = re.compile(r"^\.(equ|set)\s+([A-Za-z_][A-Za-z0-9_]*)\s*,\s*(.+)$")
_EQU_RE2 = re.compile(r"^()([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(.+)$")


def _preprocess(raw_lines, defines):
    """Expand .macro/.endm and .rept/.endr. Returns a flat list of (line number, text).
    A .rept count may use constants defined (with .equ or -D) above it. Inside a .rept body,
    \\@ is replaced by the iteration number (0, 1, ...)."""
    macros = {}
    consts = dict(defines)
    out = []

    def collect(block, i, opener, closer, lineno):
        body, nest = [], 1
        while i < len(block):
            t = _strip_comment(block[i][1])
            if re.match(opener, t):
                nest += 1
            elif t == closer:
                nest -= 1
                if nest == 0:
                    return body, i + 1
            body.append(block[i])
            i += 1
        raise AsmError(f"line {lineno}: missing {closer}")

    def run(block, depth):
        if depth > 16:
            raise AsmError("macros or .rept nested too deeply")
        i = 0
        while i < len(block):
            lineno, raw = block[i]
            text = _strip_comment(raw)
            m = re.match(r"^\.macro\s+([A-Za-z_][A-Za-z0-9_]*)\s*(.*)$", text)
            if m:
                args = [a.strip() for a in re.split(r"[,\s]+", m.group(2)) if a.strip()]
                body, i = collect(block, i + 1, r"^\.macro\b", ".endm", lineno)
                macros[m.group(1)] = (args, body)
                continue
            m = re.match(r"^\.if\s+(.+)$", text)
            if m:
                body, i = collect(block, i + 1, r"^\.if\b", ".endif", lineno)
                try:
                    cond = evaluate(m.group(1).replace("==", " == "), consts, compare=True)
                except Undefined as e:
                    raise AsmError(f"line {lineno}: .if uses undefined symbol '{e}'")
                yes, no, nest, cur = [], [], 0, None
                cur = yes
                for item in body:
                    t = _strip_comment(item[1])
                    if re.match(r"^\.if\b", t):
                        nest += 1
                    elif t == ".endif":
                        nest -= 1
                    elif t == ".else" and nest == 0:
                        cur = no
                        continue
                    cur.append(item)
                run(yes if cond else no, depth + 1)
                continue
            m = re.match(r"^\.rept\s+(.+)$", text)
            if m:
                body, i = collect(block, i + 1, r"^\.rept\b", ".endr", lineno)
                try:
                    n = evaluate(m.group(1), consts)
                except Undefined as e:
                    raise AsmError(f"line {lineno}: .rept count uses undefined symbol '{e}'")
                for k in range(n):
                    run([(ln, t.replace("\\@", str(k))) for ln, t in body], depth + 1)
                continue
            lm = re.match(r"^((?:[A-Za-z0-9_.$]+\s*:\s*)+)(.*)$", text)
            if lm and re.match(r"^([A-Za-z_][A-Za-z0-9_]*)\b", lm.group(2)) and \
                    re.match(r"^([A-Za-z_][A-Za-z0-9_]*)\b", lm.group(2)).group(1) in macros:
                out.append((lineno, lm.group(1)))          # labels in front of a macro call
                text = lm.group(2)
            m = re.match(r"^([A-Za-z_][A-Za-z0-9_]*)\b\s*(.*)$", text)
            if m and m.group(1) in macros and not m.group(2).startswith((":", "=")):
                args, body = macros[m.group(1)]
                actual = _split_operands(m.group(2)) if m.group(2).strip() else []
                if len(actual) != len(args):
                    raise AsmError(f"line {lineno}: macro {m.group(1)} takes {len(args)} arguments, got {len(actual)}")
                sub = []
                for _, braw in body:
                    t = braw
                    for a, v in sorted(zip(args, actual), key=lambda p: -len(p[0])):
                        t = t.replace("\\" + a, v)
                    sub.append((lineno, t))
                run(sub, depth + 1)
                i += 1
                continue
            m = _EQU_RE1.match(text) or _EQU_RE2.match(text)
            if m and m.group(2) not in defines:
                try:
                    consts[m.group(2)] = evaluate(m.group(3), consts)
                except (Undefined, AsmError):
                    pass
            out.append((lineno, raw))
            i += 1

    run(raw_lines, 0)
    return _local_labels(out)


_LOCAL_DEF = re.compile(r"^\s*(\d+)\s*:")
_LOCAL_REF = re.compile(r"(?<![A-Za-z0-9_.$])(\d+)([fb])(?![A-Za-z0-9_])")


def _local_labels(lines):
    """GNU-style numeric local labels: '1:' may be defined many times; '1b' is the nearest one
    above, '1f' the nearest one below. They are renamed to unique internal names here."""
    count = {}
    out = []
    for lineno, raw in lines:
        text = raw
        m = _LOCAL_DEF.match(_strip_comment(text))
        cur = None
        if m:
            n = m.group(1)
            count[n] = count.get(n, 0) + 1
            cur = n
            text = _LOCAL_DEF.sub(f".L{n}_{count[n]}:", text, count=1)

        def ref(mm):
            n, d = mm.group(1), mm.group(2)
            k = count.get(n, 0)
            return f".L{n}_{k if d == 'b' else k + 1}"

        code = _strip_comment(text)
        if _LOCAL_REF.search(code):
            head, sep, tail = code.partition(":") if cur else ("", "", code)
            text = head + sep + _LOCAL_REF.sub(ref, tail)
        out.append((lineno, text))
    return out


def assemble(source, defines=None, origin=0):
    """Assemble `source` (a string). Returns a Program. Raises AsmError with the line number.
    `defines` are constants that override .equ lines of the same name."""
    prog = Program()
    defines = dict(defines or {})
    symbols = dict(defines)
    flat = _preprocess([(i + 1, l) for i, l in enumerate(source.splitlines())], defines)

    # ---- pass 1: sizes and labels; pass 2: encode ----
    items = []      # (lineno, text, mnemonic, operands, addr, nwords)

    def size_of(mn, ops, lineno):
        if mn in ("li",):
            if len(ops) != 2:
                raise AsmError(f"line {lineno}: li needs 2 operands")
            try:
                v = evaluate(ops[1], symbols)
            except Undefined:
                return 1            # labels are below 2048, so they fit one addi; checked in pass 2
            v = isa.sext(v, 32)
            if -2048 <= v <= 2047:
                return 1
            return 1 if (v & 0xFFF) == 0 else 2
        return 1

    pc = origin
    for lineno, raw in flat:
        text = _strip_comment(raw)
        while True:
            m = re.match(r"^([A-Za-z_.$][A-Za-z0-9_.$]*)\s*:\s*(.*)$", text)
            if not m:
                break
            name = m.group(1)
            if name in prog.labels or name in symbols:
                raise AsmError(f"line {lineno}: symbol '{name}' defined twice")
            if pc % 4:
                pc = (pc + 3) & ~3
            prog.labels[name] = pc
            symbols[name] = pc
            text = m.group(2).strip()
        if not text:
            if raw.strip():
                prog.lines.append((pc, 0, lineno, raw.rstrip()))
            continue
        m = _EQU_RE1.match(text) or _EQU_RE2.match(text)
        if m:
            name = m.group(2)
            if name in defines:
                prog.lines.append((pc, 0, lineno, raw.rstrip() + f"    # overridden: {defines[name]}"))
                continue            # a -D on the command line wins over .equ in the file
            try:
                symbols[name] = evaluate(m.group(3), symbols)
            except Undefined as e:
                raise AsmError(f"line {lineno}: '{name}' uses undefined symbol '{e}' (constants must be defined before use)")
            prog.lines.append((pc, 0, lineno, raw.rstrip()))
            continue
        parts = text.split(None, 1)
        mn = parts[0].lower()
        ops = _split_operands(parts[1]) if len(parts) > 1 else []
        try:
            if mn in (".text", ".data", ".globl", ".global", ".section", ".option", ".type", ".size", ".file"):
                prog.lines.append((pc, 0, lineno, raw.rstrip()))
                continue
            if mn == ".org":
                pc = evaluate(ops[0], symbols)
                if pc % 4 or not 0 <= pc <= MEM_BYTES:
                    raise AsmError(".org address must be a multiple of 4 inside 0..0x800")
                prog.lines.append((pc, 0, lineno, raw.rstrip()))
                continue
            if mn in (".align", ".p2align", ".balign"):
                n = evaluate(ops[0], symbols)
                a = n if mn == ".balign" else (1 << n)
                a = max(a, 4)
                pc = (pc + a - 1) // a * a
                prog.lines.append((pc, 0, lineno, raw.rstrip()))
                continue
            if mn in (".word", ".long", ".4byte"):
                pc = (pc + 3) & ~3
                items.append((lineno, raw.rstrip(), mn, ops, pc, len(ops)))
                pc += 4 * len(ops)
                continue
            if mn in (".byte", ".half", ".short", ".2byte", ".ascii", ".asciz", ".string", ".space", ".zero", ".skip"):
                if mn in (".byte",):
                    nbytes = len(ops)
                elif mn in (".half", ".short", ".2byte"):
                    nbytes = 2 * len(ops)
                elif mn in (".space", ".zero", ".skip"):
                    nbytes = evaluate(ops[0], symbols)
                else:
                    s = ast.literal_eval(parts[1].strip())
                    nbytes = len(s.encode("latin-1")) + (0 if mn == ".ascii" else 1)
                items.append((lineno, raw.rstrip(), mn, ops if mn not in (".ascii", ".asciz", ".string") else [parts[1].strip()], pc, nbytes))
                pc += nbytes
                continue
            if mn.startswith("."):
                raise AsmError(f"unknown directive '{mn}'")
            pc = (pc + 3) & ~3
            n = size_of(mn, ops, lineno)
            items.append((lineno, raw.rstrip(), mn, ops, pc, n))
            pc += 4 * n
        except Undefined as e:
            raise AsmError(f"line {lineno}: undefined symbol '{e}'")
        except AsmError as e:
            raise AsmError(f"line {lineno}: {e}" if not str(e).startswith("line ") else str(e))
        if pc > MEM_BYTES:
            raise AsmError(f"line {lineno}: program does not fit the 2048-byte memory")

    def put_word(addr, w, lineno):
        if addr % 4 or not 0 <= addr < MEM_BYTES:
            raise AsmError(f"line {lineno}: address 0x{addr:x} is outside the 2048-byte memory")
        i = addr >> 2
        if prog.used[i]:
            raise AsmError(f"line {lineno}: address 0x{addr:03x} is assembled twice")
        prog.words[i] = w & MASK32
        prog.used[i] = True
        prog.size_words = max(prog.size_words, i + 1)

    def put_bytes(addr, data, lineno):
        for k, b in enumerate(data):
            a = addr + k
            if not 0 <= a < MEM_BYTES:
                raise AsmError(f"line {lineno}: address 0x{a:x} is outside the 2048-byte memory")
            i = a >> 2
            sh = 8 * (a & 3)
            prog.words[i] = (prog.words[i] & ~(0xFF << sh)) | ((b & 0xFF) << sh)
            prog.size_words = max(prog.size_words, i + 1)

    for lineno, text, mn, ops, addr, n in items:
        try:
            if mn in (".word", ".long", ".4byte"):
                for k, o in enumerate(ops):
                    put_word(addr + 4 * k, evaluate(o, symbols), lineno)
                prog.lines.append((addr, len(ops), lineno, text))
                continue
            if mn.startswith("."):
                if mn == ".byte":
                    data = [evaluate(o, symbols) for o in ops]
                elif mn in (".half", ".short", ".2byte"):
                    data = []
                    for o in ops:
                        v = evaluate(o, symbols)
                        data += [v & 0xFF, (v >> 8) & 0xFF]
                elif mn in (".space", ".zero", ".skip"):
                    data = [0] * n
                else:
                    data = list(ast.literal_eval(ops[0]).encode("latin-1")) + ([] if mn == ".ascii" else [0])
                put_bytes(addr, data, lineno)
                prog.lines.append((addr, 0, lineno, text + f"    # {n} bytes at 0x{addr:03x}"))
                continue
            words = _encode(mn, ops, addr, symbols)
            if len(words) != n:
                raise AsmError(f"'{mn}' changed size between passes (use a temporary register for large constants "
                               f"that depend on labels)")
            for k, w in enumerate(words):
                put_word(addr + 4 * k, w, lineno)
            prog.lines.append((addr, n, lineno, text))
        except Undefined as e:
            raise AsmError(f"line {lineno}: undefined symbol '{e}'")
        except (AsmError, ValueError) as e:
            raise AsmError(f"line {lineno}: {e}   [{text.strip()}]")
    prog.lines.sort(key=lambda t: (t[2],))
    prog.symbols = symbols
    return prog


def _mem_operand(tok, symbols):
    m = _MEM_RE.match(tok.strip())
    if m and _is_reg(m.group(2)):
        off = evaluate(m.group(1), symbols) if m.group(1).strip() else 0
        return _reg(m.group(2)), off
    return 0, evaluate(tok, symbols)       # absolute address, relative to x0


def _imm12(v):
    """Accept -2048..2047, and 0xFFFFF800..0xFFFFFFFF as the same negative values."""
    if 0xFFFFF800 <= v <= 0xFFFFFFFF:
        return v - (1 << 32)
    return v


def _need(ops, n, mn):
    if len(ops) != n:
        raise AsmError(f"{mn} needs {n} operand{'s' if n != 1 else ''}, got {len(ops)}")


def _rd(tok):
    """A destination register; a port name that only means something when read is refused."""
    if tok.strip().lower() in isa.READ_ONLY:
        raise AsmError(f"'{tok.strip()}' is the name of a port when it is READ; written, x{_reg(tok)} is "
                       f"{isa.reg_name(_reg(tok), True)}")
    return _reg(tok)


def _rs(tok):
    """A source register; a port name that only means something when written is refused."""
    if tok.strip().lower() in isa.WRITE_ONLY:
        raise AsmError(f"'{tok.strip()}' is the name of a port when it is WRITTEN; read, x{_reg(tok)} is "
                       f"{isa.reg_name(_reg(tok), False)}")
    return _reg(tok)


def _encode(mn, ops, addr, symbols):
    ev = lambda t: evaluate(t, symbols)
    rel = lambda t: ev(t) - addr

    if mn in R_OPS:
        _need(ops, 3, mn)
        f3, f7 = R_OPS[mn]
        return [enc_r(isa.OP_OP, f3, f7, _rd(ops[0]), _rs(ops[1]), _rs(ops[2]))]
    if mn in I_OPS:
        _need(ops, 3, mn)
        return [enc_i(isa.OP_IMM, I_OPS[mn], _rd(ops[0]), _rs(ops[1]), _imm12(ev(ops[2])))]
    if mn in SH_OPS:
        _need(ops, 3, mn)
        f3, f7 = SH_OPS[mn]
        sh = ev(ops[2])
        if not 0 <= sh <= 31:
            raise AsmError(f"shift amount {sh} must be 0..31")
        return [enc_r(isa.OP_IMM, f3, f7, _rd(ops[0]), _rs(ops[1]), sh)]
    if mn in LOADS:
        _need(ops, 2, mn)
        rs1, off = _mem_operand(ops[1], symbols)
        return [enc_i(isa.OP_LOAD, LOADS[mn], _rd(ops[0]), rs1, off)]
    if mn in STORES:
        _need(ops, 2, mn)
        rs1, off = _mem_operand(ops[1], symbols)
        return [enc_s(isa.OP_STORE, STORES[mn], rs1, _rs(ops[0]), off)]
    if mn in BRANCHES:
        _need(ops, 3, mn)
        return [enc_b(isa.OP_BRANCH, BRANCHES[mn], _rs(ops[0]), _rs(ops[1]), rel(ops[2]))]
    if mn in ("bgt", "ble", "bgtu", "bleu"):
        _need(ops, 3, mn)
        real = {"bgt": "blt", "ble": "bge", "bgtu": "bltu", "bleu": "bgeu"}[mn]
        return [enc_b(isa.OP_BRANCH, BRANCHES[real], _rs(ops[1]), _rs(ops[0]), rel(ops[2]))]
    if mn in ("beqz", "bnez", "bltz", "bgez"):
        _need(ops, 2, mn)
        real = {"beqz": "beq", "bnez": "bne", "bltz": "blt", "bgez": "bge"}[mn]
        return [enc_b(isa.OP_BRANCH, BRANCHES[real], _rs(ops[0]), 0, rel(ops[1]))]
    if mn in ("blez", "bgtz"):
        _need(ops, 2, mn)
        real = {"blez": "bge", "bgtz": "blt"}[mn]
        return [enc_b(isa.OP_BRANCH, BRANCHES[real], 0, _rs(ops[0]), rel(ops[1]))]
    if mn == "lui":
        _need(ops, 2, mn)
        v = ev(ops[1])
        if not 0 <= v <= 0xFFFFF:
            raise AsmError(f"lui immediate {v} must be 0..0xFFFFF")
        return [enc_u(isa.OP_LUI, _rd(ops[0]), v)]
    if mn == "auipc":
        _need(ops, 2, mn)
        return [enc_u(isa.OP_AUIPC, _rd(ops[0]), ev(ops[1]))]
    if mn == "jal":
        if len(ops) == 1:
            return [enc_j(isa.OP_JAL, 1, rel(ops[0]))]
        _need(ops, 2, mn)
        return [enc_j(isa.OP_JAL, _rd(ops[0]), rel(ops[1]))]
    if mn in ("j", "tail"):
        _need(ops, 1, mn)
        return [enc_j(isa.OP_JAL, 0, rel(ops[0]))]
    if mn == "call":
        _need(ops, 1, mn)
        return [enc_j(isa.OP_JAL, 1, rel(ops[0]))]
    if mn == "jalr":
        if len(ops) == 1:
            return [enc_i(isa.OP_JALR, 0, 1, _rs(ops[0]), 0)]
        if len(ops) == 2:
            rs1, off = _mem_operand(ops[1], symbols)
            return [enc_i(isa.OP_JALR, 0, _rd(ops[0]), rs1, off)]
        _need(ops, 3, mn)
        return [enc_i(isa.OP_JALR, 0, _rd(ops[0]), _rs(ops[1]), ev(ops[2]))]
    if mn == "jr":
        _need(ops, 1, mn)
        return [enc_i(isa.OP_JALR, 0, 0, _rs(ops[0]), 0)]
    if mn == "ret":
        _need(ops, 0, mn)
        return [enc_i(isa.OP_JALR, 0, 0, 1, 0)]
    if mn == "nop":
        return [enc_i(isa.OP_IMM, 0, 0, 0, 0)]
    if mn == "mv":
        _need(ops, 2, mn)
        return [enc_i(isa.OP_IMM, 0, _rd(ops[0]), _rs(ops[1]), 0)]
    if mn == "not":
        _need(ops, 2, mn)
        return [enc_i(isa.OP_IMM, 4, _rd(ops[0]), _rs(ops[1]), -1)]
    if mn == "neg":
        _need(ops, 2, mn)
        return [enc_r(isa.OP_OP, 0, 0x20, _rd(ops[0]), 0, _rs(ops[1]))]
    if mn == "seqz":
        _need(ops, 2, mn)
        return [enc_i(isa.OP_IMM, 3, _rd(ops[0]), _rs(ops[1]), 1)]
    if mn == "snez":
        _need(ops, 2, mn)
        return [enc_r(isa.OP_OP, 3, 0, _rd(ops[0]), 0, _rs(ops[1]))]
    if mn == "sltz":
        _need(ops, 2, mn)
        return [enc_r(isa.OP_OP, 2, 0, _rd(ops[0]), _rs(ops[1]), 0)]
    if mn == "sgtz":
        _need(ops, 2, mn)
        return [enc_r(isa.OP_OP, 2, 0, _rd(ops[0]), 0, _rs(ops[1]))]
    if mn in ("li", "la"):
        _need(ops, 2, mn)
        rd = _rd(ops[0])
        v = isa.sext(ev(ops[1]), 32)
        if -2048 <= v <= 2047:
            return [enc_i(isa.OP_IMM, 0, rd, 0, v)]
        hi, lo = _hi(v), _lo(v)
        if lo == 0:
            return [enc_u(isa.OP_LUI, rd, hi)]
        if rd >= 16:
            raise AsmError(f"li into port {isa.reg_name(rd, True)} with a constant that needs two instructions "
                           f"(the second would read the port back): load it into a register first, then mv")
        return [enc_u(isa.OP_LUI, rd, hi), enc_i(isa.OP_IMM, 0, rd, rd, lo)]
    if mn in ("pget", "pput"):
        # pget rd, lane, sel / pput rs, lane, sel   (sel: x y isr osr cnt pc lr run fifo status, or a number)
        _need(ops, 3, mn)
        lane = ev(ops[1])
        sel = isa.PSEL[ops[2].strip().lower()] if ops[2].strip().lower() in isa.PSEL else ev(ops[2])
        if not 0 <= lane <= 2 or not 0 <= sel <= 31:
            raise AsmError(f"{mn}: lane must be 0..2 and the selector 0..31")
        if mn == "pput" and sel == isa.PSEL["status"]:
            raise AsmError("pput: status cannot be written")
        return [isa.enc_pget(_rd(ops[0]), lane, sel) if mn == "pget" else isa.enc_pput(_rs(ops[0]), lane, sel)]
    if mn == "pio":
        # pio lane, rs   (the 32-bit lane instruction is in a register)
        # pio lane, K    (a 16-bit PIO instruction as a constant)
        # pio lane, "set pins, 1"   (lane assembly text, no side-set; must give a 16-bit word)
        _need(ops, 2, mn)
        lane = ev(ops[0])
        if not 0 <= lane <= 2:
            raise AsmError("pio: lane must be 0..2")
        t = ops[1].strip()
        if _is_reg(t):
            return [isa.enc_pio_reg(lane, _rs(t))]
        if t[:1] in "\"'" and t[-1:] == t[:1]:
            from ..asm import assemble as _lane_asm
            w = _lane_asm(".program p\n" + t[1:-1] + "\n")["p"].words[0]
        else:
            w = ev(t)
        if not 0 <= w <= 0xFFFF:
            raise AsmError(f"pio: {t} is not a 16-bit instruction word; put the 32-bit word in a register")
        return [isa.enc_pio_imm(lane, w)]
    if mn in ("halt", "ebreak"):
        return [0x00100073]
    if mn == "ecall":
        return [0x00000073]
    if mn == "fence":
        return [0x0000000F]
    raise AsmError(f"unknown instruction '{mn}'")


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="P3 RV32E assembler")
    ap.add_argument("source")
    ap.add_argument("-D", action="append", default=[], metavar="NAME=VALUE", help="define a constant (overrides .equ)")
    ap.add_argument("-o", metavar="FILE", help="write a $readmemh hex file (512 words)")
    ap.add_argument("-l", action="store_true", help="print the listing")
    ap.add_argument("-d", action="store_true", help="print the disassembly")
    a = ap.parse_args(argv)
    defs = {}
    for d in a.D:
        k, _, v = d.partition("=")
        defs[k] = int(v, 0) if v else 1
    try:
        prog = assemble(open(a.source).read(), defines=defs)
    except AsmError as e:
        print(f"{a.source}: error: {e}", file=sys.stderr)
        return 1
    if a.l or not (a.o or a.d):
        print(prog.listing())
    if a.d:
        print(prog.disassemble())
    if a.o:
        open(a.o, "w").write(prog.hex(MEM_WORDS))
    print(f"# {prog.size_words} words used of {MEM_WORDS}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
