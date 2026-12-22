"""Lockstep comparison of the RTL chip core (two lanes, the RV32E core, the
shared pin unit, the memory port) with the Python reference model.

Every cycle the test drives the same random stimulus into both (pad inputs
at both clock edges, host register reads and writes, FIFO traffic, program
store writes, memory writes and read-ahead requests) and compares:
  * all pad outputs in both halves of the cycle,
  * the register read data (including the memory read-ahead register),
  * 21 internal fields of each lane (PC, X, Y, ISR, OSR, counters, coder,
    CRC, FIFO levels, flags, ...),
  * the core: which instruction executes, its register write, its memory
    write, its FIFO pops and push, whether it uses the memory port in this
    cycle, and 15 state fields (deadline, LATE, masks, selections, time
    stamp, a checksum of all registers, ...),
  * the state of the host's memory port,
and after every seed the whole memory of the core.
The lane programs, the core program, configurations and pin activity are
random; lanes and core run together and share pins, IRQ flags and FIFOs.
Set SEEDS and CYCLES in the environment to change the amount of testing.

The memories are not reset by the chip (they are SRAM macros), so the model
of each seed starts with the memory contents the previous seed left behind.
"""
import os
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, Timer

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "sw"))
from kairos import model as K  # noqa: E402
from kairos.rv import isa  # noqa: E402
from kairos.rv.isa import enc_b, enc_i, enc_j, enc_r, enc_s, enc_u  # noqa: E402

M32 = 0xFFFFFFFF
LANES = K.NLANES


def lane_reg(n, off):
    return K.R_LANE + K.LANE_STRIDE * n + off


READABLE = [K.R_ID, K.R_CTRL, K.R_FSTAT, K.R_FDEBUG, K.R_FLEVEL, K.R_IRQ, K.R_INTE, K.R_TIME,
            K.R_PADS_IN, K.R_PADS_OUT, K.R_PADS_OE, K.R_VERSION, K.R_CSTAT, K.R_CSTAT,
            K.R_SHMASK, K.R_SHCTRL, K.R_ADOPT, K.R_SHSTAT, K.R_SHSTAT, K.R_SHTIME, K.R_SHPINS, K.R_SHPC] + \
           [lane_reg(n, o) for n in range(LANES) for o in
            (K.L_ADDR, K.L_INSTR, K.L_STATUS, K.L_X, K.L_Y, K.L_ISR, K.L_OSR, K.L_EDGE,
             K.L_CRC)]

STATS = {}
DBG_ADDR = int(os.environ["DBG_ADDR"], 0) if "DBG_ADDR" in os.environ else None


def rand_instr(rng):
    op = rng.choices(range(8), weights=[3, 2, 3, 4, 2, 3, 1, 3])[0]
    ds = rng.randrange(32)
    arg = rng.randrange(256)
    if op == 4 and rng.random() < 0.9:
        arg &= 0xE0
    if op in (2, 3) and rng.random() < 0.5:
        arg = (arg & 0xE0) | 1                 # 1-bit shifts exercise the coder
    E = 0
    if rng.random() < 0.6:
        E = rng.randrange(256)
        if op == 0:
            E &= 0x3F                           # JMP: no T/AT meaning
    F = rng.randrange(16) << 4                  # bits 31:29 are ignored; bit 28 = JMP/WAIT condition table 2 (shfail)
    if op == 0 and rng.random() < 0.5:
        F |= rng.randrange(8)                   # far jump
    if op == 5 and rng.random() < 0.05:
        F |= 8                                  # MOV to the second destination table (empty: no effect)
    if op not in (0, 5) and rng.random() < 0.3:
        F |= rng.randrange(16)                  # bits 27:24 are ignored by other instructions
    return (F << 24) | (E << 16) | (op << 13) | (ds << 8) | arg


def rand_mask(rng, width):
    if rng.random() < 0.7:
        n = rng.randrange(width + 1)
        return K.rotl(K.nmask(n), rng.randrange(32)) if n else 0
    return rng.randrange(1 << 32)


# ---------------------------------------------------------------- random programs for the core
DATA_LO, DATA_HI = 0x600, 0x7FC         # where most loads and stores go


def rnd_reg(r, ports_ok=True, dest=False):
    x = r.random()
    if not ports_ok or x < 0.80:
        return r.randrange(0, 16)
    if dest:
        # OUT SET CLR TGL BIT ODB PINSEL EVMASK FMASK CTL, sometimes TX0 TX1
        if r.random() < 0.10:
            return r.choice([22, 23])
        return r.choice([18, 19, 20, 21, 24, 25, 28, 29, 30, 31, 31, 19, 20, 21, 24, 25])
    # DL TIME PIN FLAGS INA INB CHG EVT, sometimes RX0 RX1
    if r.random() < 0.10:
        return r.choice([20, 21])
    return r.choice([16, 17, 18, 19, 24, 25, 26, 27, 19, 18, 17, 26])


def rnd_alu(r, rd=None):
    rd = rnd_reg(r, dest=True) if rd is None else rd
    if r.random() < 0.5:
        name = r.choice(list(isa.R_OPS))
        f3, f7 = isa.R_OPS[name]
        return enc_r(isa.OP_OP, f3, f7, rd, rnd_reg(r), rnd_reg(r))
    if r.random() < 0.3:
        name = r.choice(list(isa.SH_OPS))
        f3, f7 = isa.SH_OPS[name]
        return enc_r(isa.OP_IMM, f3, f7, rd, rnd_reg(r), r.randrange(32))
    name = r.choice(list(isa.I_OPS))
    return enc_i(isa.OP_IMM, isa.I_OPS[name], rd, rnd_reg(r), r.randrange(-2048, 2048))


def rnd_rv(r):
    x = r.random()
    if x < 0.34:
        return rnd_alu(r)
    if x < 0.40:
        return enc_u(r.choice([isa.OP_LUI, isa.OP_AUIPC]), rnd_reg(r, dest=True), r.getrandbits(20))
    if x < 0.54:
        off = r.choice([-1, 1]) * r.randrange(1, 12) * 4
        if r.random() < 0.1:
            off = r.randrange(-512, 512) * 4
        return enc_b(isa.OP_BRANCH, r.choice(list(isa.BRANCHES.values())), rnd_reg(r), rnd_reg(r), off)
    if x < 0.59:
        off = r.choice([-1, 1]) * r.randrange(1, 12) * 4
        return enc_j(isa.OP_JAL, r.choice([0, 0, 1, 5, rnd_reg(r, dest=True)]), off)
    if x < 0.62:
        return enc_i(isa.OP_JALR, 0, r.choice([0, 1, rnd_reg(r, dest=True)]), rnd_reg(r, ports_ok=False),
                     r.randrange(-64, 64))
    if x < 0.73:
        f3 = r.choice(list(isa.LOADS.values()))
        if r.random() < 0.8:
            return enc_i(isa.OP_LOAD, f3, rnd_reg(r, dest=True), 0, r.randrange(DATA_LO, DATA_HI + 4))
        return enc_i(isa.OP_LOAD, f3, rnd_reg(r, dest=True), rnd_reg(r), r.randrange(-2048, 2048))
    if x < 0.82:
        f3 = r.choice(list(isa.STORES.values()))
        if r.random() < 0.9:
            return enc_s(isa.OP_STORE, f3, 0, rnd_reg(r), r.randrange(DATA_LO, DATA_HI + 4))
        return enc_s(isa.OP_STORE, f3, rnd_reg(r), rnd_reg(r), r.randrange(-2048, 2048))
    if x < 0.91:
        # waits that stay short: deadline near now, or an event wait
        y = r.random()
        if y < 0.35:
            return enc_i(isa.OP_IMM, 0, 16, 17, r.randrange(-40, 400))        # DL = TIME + d, wait
        if y < 0.55:
            return enc_i(isa.OP_IMM, 0, 16, 16, r.randrange(0, 300))          # DL += d, wait
        if y < 0.70:
            return enc_i(isa.OP_IMM, 0, 17, 17, r.randrange(-40, 400))        # DL = TIME + d, no wait
        if y < 0.85:
            return enc_i(isa.OP_IMM, 0, 26, rnd_reg(r), r.randrange(-2048, 2048))   # wait for an event
        return enc_i(isa.OP_IMM, 0, 27, rnd_reg(r), r.randrange(-2048, 2048))       # event or deadline
    if x < 0.97:
        return rnd_alu(r, rd=r.choice([18, 19, 20, 21, 24, 25, 28, 29, 30, 31, 31] * 4 + [22, 23]))
    if x < 0.985:
        return 0x0000000F | (r.getrandbits(20) << 12 & 0xFFFFF000 & ~0x7F80)   # fence variants
    if x < 0.9985:
        return rnd_alu(r)
    return r.choice([0x00100073, 0x00000073, r.getrandbits(32), 0xFFFFFFFF, 0])


def gen_rv_program(r):
    mem = [rnd_rv(r) for _ in range(512)]
    # a preamble that makes event waits likely to end and gives the registers values
    pre = [
        enc_u(isa.OP_LUI, 5, r.getrandbits(20)),
        enc_i(isa.OP_IMM, 0, 5, 5, r.randrange(1, 2048)),
        enc_i(isa.OP_IMM, 0, 29, 5, 0),                              # EVMASK = t0
        enc_i(isa.OP_IMM, 0, 30, 0, r.choice([0, 0x11, 0x22, 0x300, 0x7FF, r.randrange(2048)])),   # FMASK
        enc_u(isa.OP_LUI, 6, r.getrandbits(20)),
        enc_i(isa.OP_IMM, 0, 6, 6, r.randrange(-2048, 2048)),
        enc_i(isa.OP_IMM, 0, 28, 6, 0),                              # PINSEL = t1
    ]
    for i in range(1, 16):
        pre.append(enc_u(isa.OP_LUI, i, r.getrandbits(20)))
        if r.random() < 0.7:
            pre.append(enc_i(isa.OP_IMM, 0, i, i, r.randrange(-2048, 2048)))
    mem[:len(pre)] = pre
    for a in range(DATA_LO >> 2, 512):
        mem[a] = rnd_alu(r)
    top = (DATA_LO >> 2) - 8
    # directed self-modification: load a valid instruction and store it 1..4 words ahead
    for _ in range(r.randrange(0, 10)):
        p = r.randrange(len(pre), top)
        k = r.randrange(1, 5)
        t = r.randrange(1, 16)
        src = r.randrange(DATA_LO >> 2, 512) * 4
        mem[p] = enc_i(isa.OP_LOAD, 2, t, 0, src)
        mem[p + 1] = enc_s(isa.OP_STORE, 2, 0, t, (p + 1 + k) * 4)
    # directed pairs for the forwarded port reads: DL after DLSET, LATE (FLAGS bit 16) after a wait
    for _ in range(r.randrange(2, 12)):
        p = r.randrange(len(pre), top)
        t = r.randrange(1, 16)
        if r.random() < 0.5:
            mem[p] = enc_i(isa.OP_IMM, 0, 17, 17, r.randrange(-40, 400))
            mem[p + 1] = r.choice([enc_i(isa.OP_IMM, 0, t, 16, r.randrange(-8, 8)),
                                   enc_i(isa.OP_IMM, 0, 16, 16, r.randrange(0, 200))])
        else:
            mem[p] = enc_i(isa.OP_IMM, 0, 16, 17, r.randrange(-40, 60))           # often a missed deadline
            mem[p + 1] = r.choice([enc_r(isa.OP_IMM, 5, 0, t, 19, 16),            # srli t, FLAGS, 16
                                   enc_r(isa.OP_OP, 6, 0, t, 19, 0)])
            mem[p + 2] = enc_u(isa.OP_LUI, 31, r.choice([0x10, 0x10, 0, 0x1F]))   # sometimes clear LATE
    # directed: deadlines far in the past (modulo 2^28)
    for _ in range(r.randrange(1, 5)):
        p = r.randrange(len(pre), top)
        mem[p] = enc_i(isa.OP_IMM, 0, r.choice([16, 17]), 0, r.randrange(-2048, -16))
        mem[p + 1] = enc_i(isa.OP_IMM, 0, r.choice([16, 27, 16]), 16, r.randrange(0, 64))
    # directed: lane FIFO corners (back-to-back pushes; a pop right behind a taken branch or jump;
    # one pop used twice; pops and pushes of both lanes)
    for _ in range(r.randrange(2, 9)):
        p = r.randrange(len(pre), top)
        t = r.randrange(1, 16)
        y = r.random()
        k = r.randrange(2)
        if y < 0.35:
            for j in range(r.randrange(2, 4)):
                mem[p + j] = enc_i(isa.OP_IMM, 0, 22 + r.choice([k, k, 1 - k]), rnd_reg(r), r.randrange(-2048, 2048))
        elif y < 0.6:
            mem[p] = r.choice([enc_b(isa.OP_BRANCH, 0, 0, 0, r.randrange(2, 6) * 4),
                               enc_b(isa.OP_BRANCH, r.choice([0, 1, 4, 5, 6, 7]), rnd_reg(r), rnd_reg(r), 12),
                               enc_i(isa.OP_JALR, 0, 0, rnd_reg(r, ports_ok=False), 8)])
            mem[p + 1] = enc_r(isa.OP_OP, 0, 0, t, 20 + k, rnd_reg(r))
        elif y < 0.75:
            mem[p] = enc_r(isa.OP_OP, 4, 0, t, 20 + k, 20 + k)                    # one pop, used twice
        elif y < 0.9:
            mem[p] = enc_r(isa.OP_OP, 0, 0, 22 + r.randrange(2), 20, 21)          # pop both, push one
        else:
            mem[p] = enc_i(isa.OP_IMM, 0, 22 + k, 20 + k, 1)                      # loop a lane's data back
    return mem


def rand_lane_config(rng, n):
    w = []
    sscount = rng.randrange(6)
    pinctrl = (sscount << 29) | (rng.randrange(6) << 26) | (rng.randrange(33) << 20) | \
              (rng.randrange(32) << 15) | (rng.randrange(32) << 10) | (rng.randrange(32) << 5) | \
              rng.randrange(32)
    top = rng.randrange(256)
    bot = rng.randrange(top + 1) if rng.random() < 0.8 else rng.randrange(256)
    execctrl = (rng.randrange(2) << 30) | (rng.randrange(2) << 29) | (rng.randrange(32) << 24) | \
               (top >> 5) << 20 | (bot >> 5) << 17 | (top & 31) << 12 | (bot & 31) << 7 | \
               (rng.randrange(3) << 5) | rng.randrange(32)
    shift = (rng.randrange(32) << 25) | (rng.randrange(32) << 20) | (rng.randrange(16) << 16)
    if rng.random() < 0.15:
        shift |= rng.randrange(1, 4) << 30
    clkdiv = (rng.choice([1, 1, 1, 2, 3]) << 16) | ((rng.randrange(256) if rng.random() < 0.4 else 0) << 8)
    xctrl = rng.randrange(256) | (rng.randrange(256) << 8) | ((rng.random() < 0.1) << 16) | \
            (rng.randrange(2) << 17) | (rng.randrange(32) << 18) | (rng.randrange(4) << 23) | \
            ((rng.random() < 0.3) << 25)
    codercfg = rng.randrange(64) | (rng.randrange(4, 24) << 8)
    for off, val in ((K.L_PINCTRL, pinctrl), (K.L_EXECCTRL, execctrl), (K.L_SHIFTCTRL, shift),
                     (K.L_CLKDIV, clkdiv), (K.L_XCTRL, xctrl), (K.L_CODERCFG, codercfg),
                     (K.L_OUTMASK, rand_mask(rng, 32)), (K.L_SETMASK, rand_mask(rng, 5)),
                     (K.L_SSMASK, rand_mask(rng, 5)),
                     (K.L_CRCCFG, rng.randrange(128)), (K.L_POLY, rng.randrange(1 << 32)),
                     (K.L_CHECK, rng.randrange(1 << 32)), (K.L_MASK, rng.choice([M32, 0xFF, 0x7F0, rng.randrange(1 << 32)])),
                     (K.L_MATCH, rng.randrange(1 << 32) if rng.random() < 0.5 else 0),
                     (K.L_TMO, rng.randrange(16)), (K.L_ALARM, rng.randrange(400)),
                     (K.L_CODER, rng.randrange(1 << 15)), (K.L_X, rng.randrange(1 << 32)),
                     (K.L_Y, rng.choice([0, 1, 5, rng.randrange(1 << 32)]))):
        w.append((lane_reg(n, off), val))
    for _ in range(rng.randrange(6)):
        w.append((lane_reg(n, K.L_TXF), rng.randrange(1 << 32)))
    return w


def rand_host_op(rng):
    """(we, addr, wdata, rack, rreq, pre, pre_addr) for one cycle."""
    return _rand_host_op(rng) + _rand_pre(rng)


def _rand_pre(rng):
    if rng.random() < 0.04:        # read-ahead request; most are for the memory
        a = K.R_MEM + rng.randrange(K.MEM_WORDS) if rng.random() < 0.85 else rng.randrange(1 << 12)
        return (True, a)
    return (False, rng.randrange(1 << 12))


def _rand_host_op(rng):
    r = rng.random()
    if r < 0.27:
        a = rng.choice(READABLE)
        rack = (a - K.R_LANE) % K.LANE_STRIDE == K.L_RXF if a >= K.R_LANE else False
        return (False, a, 0, rack, False)
    if r < 0.31:                   # read of a memory address: the read-ahead register
        return (False, K.R_MEM + rng.randrange(K.MEM_WORDS), 0, False, rng.random() < 0.7)
    if r < 0.38:
        return (True, lane_reg(rng.randrange(LANES), K.L_TXF), rng.randrange(1 << 32), False, False)
    if r < 0.42:
        return (False, lane_reg(rng.randrange(LANES), K.L_RXF), 0, True, False)
    if r < 0.46:    # exec an instruction that pushes or pulls, so that a core blocked on a FIFO gets on
        w = rng.choice([0x8000, 0x8000, 0x8080, 0x4001 | rng.randrange(32) << 5, 0x6000 | rng.randrange(256)])
        return (True, lane_reg(rng.randrange(LANES), K.L_INSTR), w, False, False)
    if r < 0.53:
        off = rng.choice([K.L_X, K.L_Y, K.L_ISR, K.L_OSR, K.L_CRC, K.L_ALARM, K.L_CODER,
                          K.L_STATUS, K.L_ADDR, K.L_INSTR, K.L_TMO, K.L_MATCH])
        val = rng.randrange(1 << 32)
        if off == K.L_INSTR:
            val = rand_instr(rng)
        if off == K.L_ALARM:
            val = rng.randrange(1 << 12)
        return (True, lane_reg(rng.randrange(LANES), off), val, False, False)
    if r < 0.542:                  # CTRL: the core keeps running most of the time
        return (True, K.R_CTRL, rng.randrange(1 << 16) & 0x3333 | rng.choice([0x7] * 12 + [0x4, 0x5, 0x6, 0x3]),
                False, False)
    if r < 0.56:
        a = rng.choice([K.R_IRQ, K.R_IRQ_FORCE, K.R_INTE, K.R_FDEBUG, K.R_TIME, K.R_CSTAT, K.R_CSTAT, K.R_CSTAT])
        v = rng.randrange(1 << 32) if a != K.R_TIME else rng.randrange(1 << 12)
        return (True, a, v, False, False)
    if r < 0.565:
        return (True, K.R_PINCFG + rng.randrange(4), rng.randrange(1 << 32), False, False)
    if r < 0.57:
        return (True, K.R_CELL + rng.randrange(2 * K.NCELL), rng.randrange(1 << 32), False, False)
    if r < 0.58:    # memory write while the core runs: waits for a free cycle
        if rng.random() < 0.5:
            return (True, K.R_MEM + (DATA_LO >> 2) + rng.randrange(512 - (DATA_LO >> 2)), rnd_alu(rng), False, False)
        return (True, K.R_MEM + rng.randrange(K.MEM_WORDS), rnd_rv(rng), False, rng.random() < 0.2)
    if r < 0.59:    # program store write while the lanes run: the lane holds for a cycle
        return (True, K.R_IMEM + rng.randrange(LANES * K.PMEM_WORDS), rand_instr(rng), False, False)
    if r < 0.62:                   # shadow monitor: mask, slack/IRQ, adopt, clear
        a = rng.choice([K.R_SHMASK, K.R_SHCTRL, K.R_ADOPT, K.R_SHSTAT, K.R_SHSTAT, K.R_SHSTAT])
        v = rng.randrange(1 << 32)
        if a == K.R_SHMASK and rng.random() < 0.5:
            v = rand_mask(rng, 16)
        if a == K.R_SHCTRL and rng.random() < 0.5:
            v = rng.randrange(256) & 0xF3        # small slack is more interesting
        return (True, a, v, False, False)
    if r < 0.635:
        off = rng.choice([K.L_OUTMASK, K.L_SETMASK, K.L_SSMASK, K.L_SHIFTCTRL])
        val = rand_mask(rng, 8) if off != K.L_SHIFTCTRL else rng.randrange(1 << 32)
        return (True, lane_reg(rng.randrange(LANES), off), val, False, False)
    return (False, K.R_ID, 0, False, False)


NAMES = ("pc", "x", "y", "isr", "osr", "isc", "osc", "delay", "exec", "coder", "crc", "tx", "rx",
         "slot", "f_tmo", "f_stuff", "f_edge", "edge_ts", "man_cnt", "irqw", "stalled", "epc",
         "check", "mask", "match", "alarm", "tmo", "f_late")
CNAMES = ("dl", "late", "halted", "illegal", "snap", "evmask", "fmask", "insel_a", "insel_b", "osel", "odsel",
          "evt", "regs_checksum", "x_pc", "tcnt",
          "mp_w", "mp_r", "mp_addr", "mp_take", "mcap", "mcap_v", "memerr",
          "sh_mask", "sh_ctrl", "sh_adopt", "sh_fail", "sh_run", "sh_time", "sh_pins", "sh_who", "sh_pc", "sh_own",
          "sh_would2_p", "sh_would3_n")
ENAMES = ("exec", "exec_pc", "reg_we", "reg_rd", "reg_val", "mem_we", "mem_addr", "mem_strb", "mem_data",
          "pop", "push", "push_data", "port_busy", "pw_mask", "pw_value", "irq_set", "irq_clr")


def snapshot(dut):
    st = []
    for n in range(LANES):
        u = getattr(dut.dut, "g_lane")[n].u_lane
        st.append(tuple(int(sig.value) for sig in (u.pc, u.x, u.y, u.isr, u.osr, u.isc, u.osc, u.delay,
                                                    u.exec_pending, u.coder, u.crc, u.tx_cnt, u.rx_cnt,
                                                    u.slot_valid, u.f_tmo, u.f_stuff, u.f_edge, u.edge_ts,
                                                    u.man_cnt, u.irq_waiting, u.stalled, u.epc,
                                                    u.check, u.mask_r, u.match_r, u.alarm, u.tmo, u.f_late)))
    d, c = dut.dut, dut.dut.u_rv
    rf = int(c.rf.value)
    rx = 0
    for i in range(1, 16):
        rx ^= (((rf >> (32 * i)) & M32) + i) & M32
    run = int(d.ctrl_en.value) >> 2 & 1
    st.append((int(c.dl.value), int(c.late_q.value), int(c.halted.value), int(c.ill_q.value), int(c.snap.value),
               int(c.evmask.value), int(c.fmask.value), int(c.insel_a.value), int(c.insel_b.value),
               int(c.osel.value), int(c.odsel.value), int(c.evt.value), rx, int(c.x_pc.value),
               int(c.tcnt.value),
               int(d.mp_w.value), int(d.mp_r.value), int(d.mp_addr.value), int(d.mp_take.value),
               int(d.mcap.value), int(d.mcap_v.value), int(d.memerr.value),
               int(d.sh_mask.value), int(d.sh_ctrl.value), int(d.sh_adopt.value), int(d.sh_fail.value),
               int(d.sh_run.value), int(d.sh_time.value), int(d.sh_pins.value), int(d.sh_who.value),
               int(d.sh_pc.value), int(d.sh_own.value), int(d.wp2.value), int(d.wn3.value)))
    # what the core does in this cycle
    xf = int(c.x_first.value) & run
    rfwe = int(c.rf_we.value) & run
    mwe = int(d.c_wr.value)
    pop = int(d.c_pop.value) if run else 0
    push = int(d.c_push.value) if run else 0
    pm = int(c.pw_m.value) if run else 0
    st.append((xf, int(c.x_pc.value) if xf else 0,
               rfwe, int(c.x_rd.value) & 15 if rfwe else 0, int(c.fwd_val.value) if rfwe else 0,
               mwe, int(d.c_addr.value) if mwe else 0, int(d.c_wstrb.value) if mwe else 0,
               int(d.c_wdata.value) if mwe else 0,
               pop, push, int(d.c_txd.value) if push else 0, int(d.c_req.value),
               pm, int(c.pw_v.value) & pm, int(d.c_iset.value) if run else 0, int(d.c_iclr.value) if run else 0))
    return st


def model_snapshot(chip):
    st = [(l.pc, l.x, l.y, l.isr, l.osr, l.isc, l.osc, l.delay, int(l.exec_pending), l.coder, l.crc,
           len(l.tx), len(l.rx), int(l.slot_valid), int(l.f_tmo), int(l.f_stuff), int(l.f_edge),
           l.edge_ts, len(l.man_buf), int(l.irq_waiting), int(l.stalled), l.epc,
           l.check, l.mask, l.match, l.alarm, l.tmo, int(l.f_late))
          for l in chip.lanes]
    c = chip.core
    rx = 0
    for i in range(1, 16):
        rx ^= (c.regs[i] + i) & M32
    st.append((c.dl, c.late, int(c.halted), int(c.illegal), c.snap, c.evmask, c.fmask, c.insel_a, c.insel_b,
               c.osel, c.odsel, c.evt, rx, chip.core_xpc, c.tcnt,
               int(chip.mp_w), int(chip.mp_r), chip.mp_addr, int(chip.mp_take), chip.mcap, int(chip.mcap_v),
               int(chip.memerr),
               chip.sh_mask, chip.sh_ctrl, chip.sh_adopt, int(chip.sh_fail), chip.sh_run, chip.sh_time,
               chip.sh_pins, chip.sh_who, chip.sh_pc, sum(o << (2 * p) for p, o in enumerate(chip.sh_own)),
               pad24(chip.wq2[1]), pad24(chip.wq2[0])))
    return st


def pad24(w):
    uo, uio, oe = w
    return oe << 16 | uo << 8 | uio


def model_events(chip):
    """What the model's core did in the cycle just simulated, in the layout of snapshot()[-1]."""
    ev = chip.last_cev
    reg, m, push = ev.get("reg"), ev.get("mem"), ev.get("push")
    pw, irq = ev.get("pw", (0, 0)), ev.get("irq", (0, 0))
    return (int("exec" in ev), ev.get("exec", 0),
            int(reg is not None), reg[0] if reg else 0, reg[1] if reg else 0,
            int(m is not None), m[0] if m else 0, m[1] if m else 0, m[2] if m else 0,
            sum(1 << k for k in ev.get("pop", [])), (1 << push[0]) if push else 0, push[1] if push else 0,
            int(bool(ev.get("busy"))), pw[0], pw[1] & pw[0], irq[0], irq[1])


async def bus_cycle(dut, chip, op, ui_a, uio_a, ui_b, uio_b, check_state):
    we, addr, wdata, rack, rreq, pre, pre_addr = op
    await Timer(1, unit="ns")
    dut.bus_we.value = int(we)
    dut.bus_addr.value = addr
    dut.bus_wdata.value = wdata
    dut.bus_rack.value = int(rack)
    dut.bus_rreq.value = int(rreq)
    dut.bus_pre.value = int(pre)
    dut.bus_pre_addr.value = pre_addr
    dut.ui_in.value = ui_a
    dut.uio_in.value = uio_a
    await Timer(1, unit="ns")
    first = (int(dut.uo_out.value), int(dut.uio_out.value), int(dut.uio_oe.value))
    if check_state:
        got_state = snapshot(dut)
        exp_state = model_snapshot(chip)
    else:
        got_state = exp_state = None
    await FallingEdge(dut.clk)
    await Timer(1, unit="ns")
    dut.ui_in.value = ui_b
    dut.uio_in.value = uio_b
    await Timer(1, unit="ns")
    second = (int(dut.uo_out.value), int(dut.uio_out.value), int(dut.uio_oe.value))
    rd = int(dut.bus_rdata.value)
    exp_rd = chip.read(addr)
    outs = chip.cycle(ui_in=ui_b, uio_in=uio_b, ui_in_n=ui_a, uio_in_n=uio_a,
                      we=we, addr=addr, wdata=wdata, rack=rack, rreq=rreq, pre=pre, pre_addr=pre_addr)
    if check_state:
        exp_state.append(model_events(chip))
    await RisingEdge(dut.clk)
    return first, second, rd, outs, exp_rd, got_state, exp_state


def make_setup(rng, first):
    """Register writes that program and configure everything, then start the lanes."""
    setup = []
    if first:       # the memories keep their contents across resets: fill them once
        for a in range(LANES * K.PMEM_WORDS):
            setup.append((K.R_IMEM + a, rand_instr(rng)))
    else:
        for n in range(LANES):
            for i in range(32):
                setup.append((K.R_IMEM + K.PMEM_WORDS * n + i, rand_instr(rng)))
            for _ in range(32):
                setup.append((K.R_IMEM + K.PMEM_WORDS * n + rng.randrange(K.PMEM_WORDS), rand_instr(rng)))
    for a, w in enumerate(gen_rv_program(rng)):     # a new program for the core every time
        setup.append((K.R_MEM + a, w))
    for n in range(LANES):
        setup += rand_lane_config(rng, n)
    if rng.random() < 0.5:          # directed: lane 0 runs 1-bit OUTs to pins 0-15 (shadow adoption)
        for i in range(32):
            if rng.random() < 0.7:
                E = rng.choice([0, 0, 0x20, 0x08, 0x10, 0x28, 0x02, 0x22, rng.randrange(256) & 0x3E])
                w = E << 16 | 3 << 13 | rng.randrange(32) << 8 | 0x01
            else:
                w = rand_instr(rng)
            setup.append((K.R_IMEM + i, w))
        setup.append((lane_reg(0, K.L_PINCTRL), (rng.randrange(6) << 29) | (rng.randrange(6) << 26) |
                      (1 << 20) | (rng.randrange(32) << 15) | (rng.randrange(32) << 10) |
                      (rng.randrange(32) << 5) | rng.randrange(16)))
        setup.append((lane_reg(0, K.L_ADDR), 0))
    for k in range(4):
        setup.append((K.R_PINCFG + k, rng.randrange(1 << 32) if rng.random() < 0.5 else 0))
    for k in range(8):              # cells that do not exist ignore the write
        setup.append((K.R_CELL + k, rng.randrange(1 << 32) if rng.random() < 0.5 else 0))
    setup.append((K.R_INTE, rng.randrange(256)))
    if rng.random() < 0.6:          # the shadow monitor: withheld pins, slack and IRQ, adoption
        setup.append((K.R_SHMASK, rand_mask(rng, 16) & 0xFFFF))
        setup.append((K.R_SHCTRL, rng.randrange(256)))
        setup.append((K.R_ADOPT, rng.choice([0xFFFF, rng.randrange(1 << 16)])))
    setup.append((K.R_CTRL, rng.choice([7, 7, 7, 7, 7, 7, 3, 5, 6, 4])))
    return setup


def new_chip(prev):
    """A freshly reset model that keeps the memory contents of `prev` (SRAM is
    not reset). While reset is held the program stores keep reading word 0."""
    chip = K.Chip()
    if prev is not None:
        chip.imem = prev.imem
        chip.mem[:] = prev.mem
        chip.core.reset()                       # reads the first two words again
        for i, l in enumerate(chip.lanes):
            l.ir = chip.imem[i][0]
    return chip


def rand_pins(rng, ui, uio):
    ui_a, uio_a = ui, uio
    if rng.random() < 0.3:
        ui_a ^= 1 << rng.randrange(8)
    if rng.random() < 0.3:
        uio_a ^= 1 << rng.randrange(8)
    ui_b, uio_b = ui_a, uio_a
    if rng.random() < 0.2:
        ui_b ^= 1 << rng.randrange(8)
    if rng.random() < 0.2:
        uio_b ^= 1 << rng.randrange(8)
    return ui_a, uio_a, ui_b, uio_b


async def run_one(dut, seed, cycles, log, prev):
    rng = random.Random(seed)
    chip = new_chip(prev)
    STATS["_na"] = 0
    dut.rst_n.value = 0
    dut.bus_we.value = 0
    dut.bus_rack.value = 0
    dut.bus_rreq.value = 0
    dut.bus_pre.value = 0
    dut.bus_pre_addr.value = 0
    dut.bus_addr.value = 0
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1

    setup = make_setup(rng, prev is None)
    ui = uio = 0
    history = []
    total = len(setup) + cycles
    for cyc in range(total):
        if cyc < len(setup):
            a, v = setup[cyc]
            op = (True, a, v, False, False, False, 0)
        else:
            op = rand_host_op(rng)
        ui_a, uio_a, ui_b, uio_b = rand_pins(rng, ui, uio)
        ui, uio = ui_b, uio_b
        if cyc >= len(setup):
            for n, l in enumerate(chip.lanes):
                STATS["lane fetch_busy"] = STATS.get("lane fetch_busy", 0) + int(l.fetch_busy)
                STATS["lane far_pc"] = STATS.get("lane far_pc", 0) + int(l.pc >= 32)
                STATS["lane slot"] = STATS.get("lane slot", 0) + int(l.slot_valid)
        first, second, rd, outs, exp_rd, gs, es = await bus_cycle(
            dut, chip, op, ui_a, uio_a, ui_b, uio_b, check_state=True)
        history.append((cyc, op, ui_a, uio_a, ui_b, uio_b))
        if DBG_ADDR is not None:
            await Timer(1, unit="ns")
            r, m = int(dut.dut.u_cmem.mem[DBG_ADDR].value), chip.mem[DBG_ADDR]
            if r != m:
                log.error(f"seed {seed} cycle {cyc}: mem[{DBG_ADDR:#x}] rtl={r:#010x} model={m:#010x} op={op} "
                          f"model mp_w={chip.mp_w} mp_r={chip.mp_r} mp_addr={chip.mp_addr:#x} cev={chip.last_cev} "
                          f"ctrl={chip.ctrl_en}")
                for h in history[-6:]:
                    log.error(f"  history {h}")
                raise AssertionError("debug address differs")
        problems = []
        if first != outs[0]:
            problems.append(f"first-half outputs rtl={first} model={outs[0]}")
        if second != outs[1]:
            problems.append(f"second-half outputs rtl={second} model={outs[1]}")
        if not op[0] and rd != exp_rd:
            problems.append(f"read {op[1]:#05x} rtl={rd:#010x} model={exp_rd:#010x}")
        if cyc >= len(setup):
            ev = chip.last_cev
            for key in ("exec", "reg", "mem", "pop", "push", "pw", "irq", "busy"):
                if key in ev:
                    STATS["core " + key] = STATS.get("core " + key, 0) + 1
            STATS["core runs"] = STATS.get("core runs", 0) + int(bool(chip.ctrl_en & 4))
            STATS["core blocked on a FIFO"] = STATS.get("core blocked on a FIFO", 0) + int(
                bool(chip.ctrl_en & 4) and not ev and not chip.core.halted and chip.core.xs != "wait")
            STATS["core halted"] = STATS.get("core halted", 0) + int(chip.core.halted)
            STATS["core waiting"] = STATS.get("core waiting", 0) + int(chip.core.xs == "wait")
            STATS["host mem grant"] = STATS.get("host mem grant", 0) + int(chip.mp_take)
            STATS["host mem waits"] = STATS.get("host mem waits", 0) + int(chip.mp_w or chip.mp_r)
            STATS["memerr"] = STATS.get("memerr", 0) + int(chip.memerr)
            STATS["adopted bits that differ"] = STATS.get("adopted bits that differ", 0) + chip.n_adopt - STATS.get("_na", 0)
            STATS["_na"] = chip.n_adopt
            STATS["shadow fail"] = STATS.get("shadow fail", 0) + int(chip.sh_fail)
            STATS["shadow armed"] = STATS.get("shadow armed", 0) + int(chip.sh_mask != 0 and not chip.sh_fail)
        if gs != es:
            for n in range(LANES):
                for k, nm in enumerate(NAMES):
                    if gs[n][k] != es[n][k]:
                        problems.append(f"lane {n} {nm}: rtl={gs[n][k]:#x} model={es[n][k]:#x}")
            for k, nm in enumerate(CNAMES):
                if gs[LANES][k] != es[LANES][k]:
                    problems.append(f"core {nm}: rtl={gs[LANES][k]:#x} model={es[LANES][k]:#x}")
            for k, nm in enumerate(ENAMES):
                if gs[LANES + 1][k] != es[LANES + 1][k]:
                    problems.append(f"core event {nm}: rtl={gs[LANES + 1][k]:#x} model={es[LANES + 1][k]:#x}")
        if problems:
            log.error(f"seed {seed} cycle {cyc} (setup {len(setup)}): " + "; ".join(problems))
            for h in history[-8:]:
                log.error(f"  history {h}")
            for n, l in enumerate(chip.lanes):
                log.error(f"  model lane {n}: pc={l.pc} ir={l.ir:08x} delay={l.delay} stalled={l.stalled} "
                          f"exec={l.exec_pending} coder={l.coder:04x} isc={l.isc} osc={l.osc}")
            c = chip.core
            log.error(f"  model core: cycle={c.cycle} pc={c.pc * 4:#x} xs={c.xs} d_ready_at={c.d_ready_at} "
                      f"last events={chip.last_cev}")
            raise AssertionError(f"mismatch at seed {seed} cycle {cyc}")
    # the whole memory of the core (after the last clock edge has been taken in)
    await Timer(1, unit="ns")
    bad = [(a, int(dut.dut.u_cmem.mem[a].value), chip.mem[a]) for a in range(K.MEM_WORDS)
           if int(dut.dut.u_cmem.mem[a].value) != chip.mem[a]]
    if bad:
        log.error(f"seed {seed}: {len(bad)} memory words differ, first (addr, rtl, model): "
                  + ", ".join(f"({a:#x}, {r:#010x}, {m:#010x})" for a, r, m in bad[:4]))
        raise AssertionError(f"memory mismatch at the end of seed {seed}")
    return chip


@cocotb.test()
async def lockstep_random(dut):
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    seeds = int(os.environ.get("SEEDS", "20"))
    cycles = int(os.environ.get("CYCLES", "600"))
    base = int(os.environ.get("SEED0", "1"))
    chip = None
    for s in range(base, base + seeds):
        chip = await run_one(dut, s, cycles, dut._log, chip)
    dut._log.info(f"{seeds} random runs of {cycles} cycles matched the model; lane-cycles with "
                  + ", ".join(f"{k}={v}" for k, v in sorted(STATS.items())))
