"""Static worst-case cycle counts between waits, from the cycle table.

    python3 -m kairos.rv.wcet prog.s [-D NAME=value]

For every wait instruction W (a write to DL, WAITCHG or WAITCHGT) this follows every path from
the instruction after W to the next wait and reports the longest one, in clocks, including the
next wait instruction itself and the one cycle every wait needs:  that is the shortest period the
code between the two waits can keep, on ANY path, not only on the ones a test happened to take.

Rules: branches go both ways; `jal` goes to its target; `jalr` through register r goes to every
address that is loaded into r with `la`/`li` anywhere in the program, and to the instruction after
every `jal` that links through r (so a `ret` returns to every call site: the bound is safe but may
be higher than the truth). A loop that contains no wait has no bound and is reported as such.
Time spent blocked on a lane FIFO (RX0, RX1, TX0, TX1) is not work and is not counted.
"""
import sys

from . import isa
from .asm import AsmError, assemble

INF = float("inf")
WAIT_PORTS = (16, 26, 27)


def is_wait(d):
    return d.wr and d.kind != "load" and d.rd in WAIT_PORTS


def analyse(prog):
    n = prog.size_words
    dec = [isa.decode(w) for w in prog.words[:n]]
    consts, links = {}, {}
    for pc, d in enumerate(dec):
        if d.kind == "opimm" and d.name == "addi" and d.rs1 == 0 and d.imm % 4 == 0 and 0 <= d.imm // 4 < n:
            consts.setdefault(d.rd, set()).add(d.imm // 4)
        if d.kind == "jal" and d.rd != 0:
            links.setdefault(d.rd, set()).add((pc + 1) % 512)

    def succ(pc):
        d = dec[pc]
        k = d.kind
        nxt = (pc + 1) % 512
        if k in ("illegal", "ecall", "ebreak"):
            return []
        if k == "branch":
            return [(nxt, 1), ((pc + d.imm // 4) % 512, 3)]
        if k == "jal":
            return [((pc + d.imm // 4) % 512, 2)]
        if k == "jalr":
            t = consts.get(d.rs1, set()) | links.get(d.rs1, set())
            return [(x, 3) for x in sorted(t)]
        if k in ("load", "store"):
            return [(nxt, 2)]
        return [(nxt, 1)]

    result = {}
    waits = [pc for pc, d in enumerate(dec) if is_wait(d)]

    def longest_from(start):
        """{wait pc: longest clocks from `start` up to and including that wait}"""
        best = {}
        on_path = set()
        memo = {}

        def go(pc):
            # returns {wait: clocks from pc to wait inclusive}; INF for a loop without a wait
            if pc >= n:
                return {}
            if pc in memo:
                return memo[pc]
            if pc in on_path:
                return {None: INF}
            if is_wait(dec[pc]):
                return {pc: 1}
            on_path.add(pc)
            out = {}
            for nx, cost in succ(pc):
                for w, c in go(nx).items():
                    if c + cost > out.get(w, -1):
                        out[w] = c + cost
            on_path.discard(pc)
            if None not in out:
                memo[pc] = out
            return out
        best = go(start)
        return best

    for w in waits:
        # a wait is followed by its normal successors (a wait that is also a jump is not handled specially)
        for nx, _ in succ(w):
            for to, c in longest_from(nx).items():
                key = (w, to)
                result[key] = max(result.get(key, 0), c + 1)     # + 1: the cycle the next wait sleeps at least
    return result


def bound(prog, frm=None, to=None):
    """Largest bound over the pairs of waits whose addresses are in the given sets of labels
    (None = any). INF if some path has a loop without a wait."""
    res = analyse(prog)
    lab = prog.labels

    def inside(pc, names):
        if names is None:
            return True
        return any(_owner(prog, pc * 4) == nm for nm in names)
    vals = [c for (a, b), c in res.items() if b is not None and inside(a, frm) and inside(b, to)]
    loops = [1 for (a, b), c in res.items() if b is None and inside(a, frm)]
    return INF if loops else (max(vals) if vals else 0)


def _owner(prog, addr):
    best = None
    for name, a in prog.labels.items():
        if name.startswith(".L"):
            continue
        if a <= addr and (best is None or a > best[1]):
            best = (name, a)
    return best[0] if best else "start"


def report(prog):
    res = analyse(prog)
    rows = []
    for (a, b), c in sorted(res.items(), key=lambda kv: (kv[0][0], kv[0][1] if kv[0][1] is not None else -1)):
        la = f"{_owner(prog, a * 4)}+{a * 4 - prog.labels.get(_owner(prog, a * 4), 0)}"
        if b is None:
            rows.append(f"  after the wait at {la:22s}: a loop without a wait (no bound)")
        else:
            lb = f"{_owner(prog, b * 4)}+{b * 4 - prog.labels.get(_owner(prog, b * 4), 0)}"
            rows.append(f"  wait at {la:22s} -> wait at {lb:22s}: at most {c:4d} clocks")
    return "\n".join(rows)


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="worst-case clocks between waits of a P3 program")
    ap.add_argument("source")
    ap.add_argument("-D", action="append", default=[], metavar="NAME=VALUE")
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
    print(report(prog))
    return 0


if __name__ == "__main__":
    sys.exit(main())
