"""RV32E instruction encodings, register and port names, and a disassembler for the core of
Kairos P4 (the P3 core with lane FIFO ports, FLAGS, FMASK and CTL in place of the host FIFO)."""

MASK32 = 0xFFFFFFFF

# ---- registers -----------------------------------------------------------------------------
ABI = ["zero", "ra", "sp", "gp", "tp", "t0", "t1", "t2", "s0", "s1", "a0", "a1", "a2", "a3", "a4", "a5"]

# Port registers x16..x31. First name is the one the disassembler prints.
PORTS = {
    16: ["DL", "WAIT"],            # r: deadline            w: set deadline and wait for it
    17: ["TIME", "DLSET"],         # r: now                 w: set deadline, do not wait
    18: ["PIN", "OUT"],            # r: the 32 pins         w: output word = v
    19: ["SET", "FLAGS"],          # r: FIFO/IRQ/LATE flags w: output word |= v
    20: ["CLR", "RX0"],            # r: pop lane 0 RX FIFO (blocks)   w: output word &= ~v
    21: ["TGL", "RX1"],            # r: pop lane 1 RX FIFO (blocks)   w: output word ^= v
    22: ["TX0", "RX2"],            # r: P5: pop lane 2 RX FIFO (blocks); P4: 0   w: push to lane 0 TX FIFO (blocks)
    23: ["TX1"],                   # r: 0                   w: push to lane 1 TX FIFO (blocks)
    24: ["BIT", "INA", "OUTBIT"],  # r: selected input A    w: selected output pin = v[0]
    25: ["ODB", "INB", "ODBIT"],   # r: selected input B    w: selected uio pin: v[0]=1 release, 0 drive
    26: ["CHG", "WAITCHG"],        # r: (PIN ^ SNAP) & EVMASK   w: SNAP = v, wait for a change
    27: ["CHGT", "WAITCHGT", "EVT"],  # r: time of the last pin change   w: SNAP = v, wait for a change or the deadline
    28: ["PINSEL"],                # r: 0                   w: pin selection for BIT/ODB/INA/INB
    29: ["EVMASK"],                # r: 0                   w: pins that count for CHG
    30: ["FMASK"],                 # r: 0                   w: FLAGS bits that end an event wait
    31: ["CTL"],                   # r: 0                   w: [7:0] set IRQ flags, [15:8] clear them, [16] clear LATE
}

REG_NAMES = {}
for _i in range(32):
    REG_NAMES[f"x{_i}"] = _i
for _i, _n in enumerate(ABI):
    REG_NAMES[_n] = _i
REG_NAMES["fp"] = 8
for _i, _names in PORTS.items():
    for _n in _names:
        REG_NAMES[_n.lower()] = _i

# ABI names that exist in RV32I but not in RV32E (x16..x31): give a clear error instead of "unknown".
RV32I_ONLY = {"a6", "a7", "s2", "s3", "s4", "s5", "s6", "s7", "s8", "s9", "s10", "s11", "t3", "t4", "t5", "t6"}


# Names the disassembler prints: a port means different things when read and when written.
READ_NAMES = {16: "DL", 17: "TIME", 18: "PIN", 19: "FLAGS", 20: "RX0", 21: "RX1", 22: "RX2", 24: "INA", 25: "INB",
              26: "CHG", 27: "EVT"}
WRITE_NAMES = {16: "DL", 17: "DLSET", 18: "OUT", 19: "SET", 20: "CLR", 21: "TGL", 22: "TX0", 23: "TX1",
               24: "BIT", 25: "ODB", 26: "WAITCHG", 27: "WAITCHGT", 28: "PINSEL", 29: "EVMASK", 30: "FMASK",
               31: "CTL"}
# names that only make sense in one direction (the assembler refuses the other one)
READ_ONLY = {"flags", "rx0", "rx1", "rx2", "pin", "time", "ina", "inb", "chg", "evt"}
WRITE_ONLY = {"set", "clr", "tgl", "tx0", "tx1", "out", "dlset", "bit", "odb", "waitchg", "waitchgt", "wait",
              "pinsel", "evmask", "fmask", "ctl", "outbit", "odbit"}


def reg_name(i, write=False):
    if i < 16:
        return ABI[i]
    return (WRITE_NAMES if write else READ_NAMES).get(i, f"x{i}")


# ---- encodings -----------------------------------------------------------------------------
OP_LUI, OP_AUIPC, OP_JAL, OP_JALR = 0x37, 0x17, 0x6F, 0x67
OP_BRANCH, OP_LOAD, OP_STORE, OP_IMM, OP_OP, OP_FENCE, OP_SYSTEM = 0x63, 0x03, 0x23, 0x13, 0x33, 0x0F, 0x73
# P5: the core reaches into the lanes
OP_CUSTOM0, OP_CUSTOM1 = 0x0B, 0x2B
#   pget rd, lane, sel   custom-0, funct3 0, I-type: imm[9:8] = lane, imm[4:0] = sel
#   pput rs1, lane, sel  custom-0, funct3 1, I-type: rd = 0
#   pio  lane, rs1       custom-1, funct3 0: word[8:7] = lane, the instruction word is in rs1
#   pio  lane, K16       custom-1, funct3 1: word[8:7] = lane, word[31:16] = a 16-bit PIO instruction
PSEL = {"x": 0, "y": 1, "isr": 2, "osr": 3, "cnt": 4, "pc": 5, "lr": 6, "run": 7, "fifo": 8, "status": 9}
PSEL_N = {v: k for k, v in PSEL.items()}


def enc_pget(rd, lane, sel):
    return enc_i(OP_CUSTOM0, 0, rd, 0, (lane & 3) << 8 | (sel & 31))


def enc_pput(rs1, lane, sel):
    return enc_i(OP_CUSTOM0, 1, 0, rs1, (lane & 3) << 8 | (sel & 31))


def enc_pio_reg(lane, rs1):
    return (rs1 << 15) | (0 << 12) | ((lane & 3) << 7) | OP_CUSTOM1


def enc_pio_imm(lane, word16):
    return ((word16 & 0xFFFF) << 16) | (1 << 12) | ((lane & 3) << 7) | OP_CUSTOM1

R_OPS = {  # name: (funct3, funct7)
    "add": (0, 0x00), "sub": (0, 0x20), "sll": (1, 0x00), "slt": (2, 0x00), "sltu": (3, 0x00),
    "xor": (4, 0x00), "srl": (5, 0x00), "sra": (5, 0x20), "or": (6, 0x00), "and": (7, 0x00),
}
I_OPS = {"addi": 0, "slti": 2, "sltiu": 3, "xori": 4, "ori": 6, "andi": 7}
SH_OPS = {"slli": (1, 0x00), "srli": (5, 0x00), "srai": (5, 0x20)}
LOADS = {"lb": 0, "lh": 1, "lw": 2, "lbu": 4, "lhu": 5}
STORES = {"sb": 0, "sh": 1, "sw": 2}
BRANCHES = {"beq": 0, "bne": 1, "blt": 4, "bge": 5, "bltu": 6, "bgeu": 7}


def _chk(cond, msg):
    if not cond:
        raise ValueError(msg)


def enc_r(op, f3, f7, rd, rs1, rs2):
    return (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op


def enc_i(op, f3, rd, rs1, imm):
    _chk(-2048 <= imm <= 2047, f"immediate {imm} does not fit 12 signed bits")
    return ((imm & 0xFFF) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op


def enc_s(op, f3, rs1, rs2, imm):
    _chk(-2048 <= imm <= 2047, f"offset {imm} does not fit 12 signed bits")
    imm &= 0xFFF
    return ((imm >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | ((imm & 0x1F) << 7) | op


def enc_b(op, f3, rs1, rs2, off):
    _chk(-4096 <= off <= 4094 and off % 4 == 0, f"branch offset {off} out of range or not a multiple of 4")
    off &= 0x1FFF
    return (((off >> 12) & 1) << 31) | (((off >> 5) & 0x3F) << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | \
           (((off >> 1) & 0xF) << 8) | (((off >> 11) & 1) << 7) | op


def enc_u(op, rd, imm20):
    return ((imm20 & 0xFFFFF) << 12) | (rd << 7) | op


def enc_j(op, rd, off):
    _chk(-(1 << 20) <= off < (1 << 20) and off % 4 == 0, f"jump offset {off} out of range or not a multiple of 4")
    off &= 0x1FFFFF
    return (((off >> 20) & 1) << 31) | (((off >> 1) & 0x3FF) << 21) | (((off >> 11) & 1) << 20) | \
           (((off >> 12) & 0xFF) << 12) | (rd << 7) | op


def sext(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v & (1 << (bits - 1)) else v


# ---- decoding ------------------------------------------------------------------------------
class Decoded:
    """Fields of one instruction word. kind is one of: lui auipc jal jalr branch load store
    opimm op fence ecall ebreak illegal."""
    __slots__ = ("word", "kind", "name", "rd", "rs1", "rs2", "f3", "imm", "use1", "use2", "wr", "lane", "sel")

    def __repr__(self):
        return f"<{self.name} rd={self.rd} rs1={self.rs1} rs2={self.rs2} imm={self.imm}>"


_F3_R = {v: k for k, v in R_OPS.items()}
_F3_I = {v: k for k, v in I_OPS.items()}
_F3_L = {v: k for k, v in LOADS.items()}
_F3_S = {v: k for k, v in STORES.items()}
_F3_B = {v: k for k, v in BRANCHES.items()}


def decode(w, p5=True):
    """p5 = False: the P4 core (custom-0 and custom-1 are illegal instructions)."""
    w &= MASK32
    d = Decoded()
    d.word = w
    opc = w & 0x7F
    d.rd, d.f3, d.rs1, d.rs2 = (w >> 7) & 31, (w >> 12) & 7, (w >> 15) & 31, (w >> 20) & 31
    f7 = w >> 25
    d.imm = 0
    d.use1 = d.use2 = d.wr = False
    d.lane = d.sel = 0
    d.kind, d.name = "illegal", "illegal"
    if p5 and opc == OP_CUSTOM0 and d.f3 in (0, 1) and not w >> 30 and (w >> 20 & 0xE0) == 0:
        d.lane, d.sel = w >> 28 & 3, w >> 20 & 31
        if d.f3 == 0 and d.rs1 == 0:
            d.kind = d.name = "pget"; d.wr = True
        elif d.f3 == 1 and d.rd == 0:
            d.kind = d.name = "pput"; d.use1 = True
    elif p5 and opc == OP_CUSTOM1 and d.f3 == 0 and not w >> 20 and not d.rd & 0x1C:
        d.kind = d.name = "pio"; d.lane = d.rd & 3; d.use1 = True; d.rd = 0
    elif p5 and opc == OP_CUSTOM1 and d.f3 == 1 and not d.rd & 0x1C and not w >> 15 & 1:
        d.kind = d.name = "pio"; d.lane = d.rd & 3; d.imm = w >> 16; d.rd = 0; d.rs1 = 0
    elif opc == OP_LUI:
        d.kind = d.name = "lui"; d.imm = w & 0xFFFFF000; d.wr = True
    elif opc == OP_AUIPC:
        d.kind = d.name = "auipc"; d.imm = w & 0xFFFFF000; d.wr = True
    elif opc == OP_JAL:
        d.kind = d.name = "jal"; d.wr = True
        d.imm = sext((((w >> 31) & 1) << 20) | (((w >> 12) & 0xFF) << 12) | (((w >> 20) & 1) << 11) |
                     (((w >> 21) & 0x3FF) << 1), 21)
    elif opc == OP_JALR and d.f3 == 0:
        d.kind = d.name = "jalr"; d.imm = sext(w >> 20, 12); d.use1 = d.wr = True
    elif opc == OP_BRANCH and d.f3 in _F3_B:
        d.kind = "branch"; d.name = _F3_B[d.f3]; d.use1 = d.use2 = True
        d.imm = sext((((w >> 31) & 1) << 12) | (((w >> 7) & 1) << 11) | (((w >> 25) & 0x3F) << 5) |
                     (((w >> 8) & 0xF) << 1), 13)
    elif opc == OP_LOAD and d.f3 in _F3_L:
        d.kind = "load"; d.name = _F3_L[d.f3]; d.imm = sext(w >> 20, 12); d.use1 = d.wr = True
    elif opc == OP_STORE and d.f3 in _F3_S:
        d.kind = "store"; d.name = _F3_S[d.f3]; d.use1 = d.use2 = True
        d.imm = sext(((w >> 25) << 5) | ((w >> 7) & 0x1F), 12)
    elif opc == OP_IMM:
        if d.f3 == 1 and f7 == 0:
            d.kind = "opimm"; d.name = "slli"; d.imm = d.rs2
        elif d.f3 == 5 and f7 in (0, 0x20):
            d.kind = "opimm"; d.name = "srai" if f7 else "srli"; d.imm = d.rs2
        elif d.f3 not in (1, 5):
            d.kind = "opimm"; d.name = _F3_I[d.f3]; d.imm = sext(w >> 20, 12)
        if d.kind == "opimm":
            d.use1 = d.wr = True
    elif opc == OP_OP and (d.f3, f7) in _F3_R:
        d.kind = "op"; d.name = _F3_R[(d.f3, f7)]; d.use1 = d.use2 = d.wr = True
    elif opc == OP_FENCE:
        d.kind = d.name = "fence"
    elif w == 0x00000073:
        d.kind = d.name = "ecall"
    elif w == 0x00100073:
        d.kind = d.name = "ebreak"
    return d


def disasm(w, pc=None):
    """Text of one instruction word. pc (byte address) makes branch targets absolute."""
    d = decode(w)
    r = reg_name
    rd = reg_name(d.rd, write=True)
    k = d.kind
    if k == "illegal":
        return f".word 0x{w & MASK32:08x}"
    if k == "pget":
        return f"pget {rd}, {d.lane}, {PSEL_N.get(d.sel, d.sel)}"
    if k == "pput":
        return f"pput {r(d.rs1)}, {d.lane}, {PSEL_N.get(d.sel, d.sel)}"
    if k == "pio":
        return f"pio {d.lane}, {r(d.rs1)}" if d.use1 else f"pio {d.lane}, 0x{d.imm:04x}"
    if k in ("lui", "auipc"):
        return f"{k} {rd}, 0x{d.imm >> 12:x}"
    if k == "jal":
        tgt = f"0x{(pc + d.imm) & 0x7FF:03x}" if pc is not None else f".{d.imm:+d}"
        if d.rd == 0:
            return f"j {tgt}"
        return f"jal {rd}, {tgt}"
    if k == "jalr":
        if d.rd == 0 and d.rs1 == 1 and d.imm == 0:
            return "ret"
        return f"jalr {rd}, {d.imm}({r(d.rs1)})"
    if k == "branch":
        tgt = f"0x{(pc + d.imm) & 0x7FF:03x}" if pc is not None else f".{d.imm:+d}"
        return f"{d.name} {r(d.rs1)}, {r(d.rs2)}, {tgt}"
    if k == "load":
        return f"{d.name} {rd}, {d.imm}({r(d.rs1)})"
    if k == "store":
        return f"{d.name} {r(d.rs2)}, {d.imm}({r(d.rs1)})"
    if k == "opimm":
        if d.name == "addi" and d.rd == 0 and d.rs1 == 0 and d.imm == 0:
            return "nop"
        if d.name == "addi" and d.rs1 == 0:
            return f"li {rd}, {d.imm}"
        if d.name == "addi" and d.imm == 0:
            return f"mv {rd}, {r(d.rs1)}"
        return f"{d.name} {rd}, {r(d.rs1)}, {d.imm}"
    if k == "op":
        return f"{d.name} {rd}, {r(d.rs1)}, {r(d.rs2)}"
    return k
