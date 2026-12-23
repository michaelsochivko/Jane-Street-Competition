"""Chip A1 directed tests (REPORT8_A1.md): U5 config-safe re-pointing of an edge watcher, and the quiescent drain
of lane memory. Through the chip's pins (SPI host), as test.py. Back-door reads of internal state are used only
as the oracle (and, in test_a1_repoint_window, to place a pad edge relative to the host write's clock); they are
RTL-only and are skipped at gate level, where the hierarchy is flattened.

Pins used: A = ui_in[4] (engine pin 20), B = ui_in[5] (engine pin 21). Nothing else drives them.
"""
import random

import cocotb
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge

from kairos_tb import GATES, K, assemble, check_no_contention, start_chip

PA, PB = 20, 21
EVBIT = {0: 14, 1: 15}                        # STATUS bits of the latches ev0, ev1
FROZEN = 13


def lane_addr(lane, off):
    return K.R_LANE + K.LANE_STRIDE * lane + off


def x2_ev(which, pin, rise, fall):
    """XCTRL2 value with one event watcher (ev0 or ev1) on `pin`."""
    if which == 0:
        return (pin & 31) << 9 | rise << 14 | fall << 15
    return (pin & 31) << 16 | rise << 21 | fall << 22


async def status(host, lane):
    return await host.read(lane_addr(lane, K.L_STATUS))


async def settle_pins(dut, n=8):
    await ClockCycles(dut.clk, n)


# ------------------------------------------------------------------------------ U5
@cocotb.test()
async def test_a1_repoint(dut):
    """U5. For both lanes, both event latches and both polarities: re-point the watcher from a pin at one level
    to a pin at the other level. A single XCTRL2 write (no sequence) gives a FALSE edge (expected: REPORT5 F2);
    Kairos.repoint_watch() gives none, and a real edge on the new pin afterwards is caught. Also the resync
    watcher with the anchor: a single write gives a false release of a frozen lane; the sequence does not."""
    board, host = await start_chip(dut)
    res = []
    for lane in (0, 1):
        for which in (0, 1):
            for pol in ("rise", "fall"):
                rise, fall = (1, 0) if pol == "rise" else (0, 1)
                # the old pin sits at the level the edge starts from; the new one already at its end level
                old_pin, new_pin = (PB, PA) if pol == "rise" else (PA, PB)
                board.drive(PA, 1)
                board.drive(PB, 0)
                await settle_pins(dut)
                old_v, new_v = x2_ev(which, old_pin, rise, fall), x2_ev(which, new_pin, rise, fall)
                bit = EVBIT[which]
                # (a) without the sequence
                await host.run(lambda k: (k.set_xctrl2(lane, old_v), k.lw(lane, K.L_STATUS, 0xC000)))
                assert not (await status(host, lane)) >> bit & 1, "latch should be clear before the re-point"
                await host.run(lambda k: k.set_xctrl2(lane, new_v))
                naive = (await status(host, lane)) >> bit & 1
                # (b) with the sequence
                await host.run(lambda k: (k.set_xctrl2(lane, old_v), k.lw(lane, K.L_STATUS, 0xC000)))
                await host.run(lambda k: k.repoint_watch(lane, new_v))
                seq = (await status(host, lane)) >> bit & 1
                # a real edge on the new pin after arming: first the opposite edge, then the watched one
                end_level = 1 if pol == "rise" else 0
                board.drive(new_pin, 1 - end_level)
                await settle_pins(dut)
                opp = (await status(host, lane)) >> bit & 1
                board.drive(new_pin, end_level)
                await settle_pins(dut)
                real = (await status(host, lane)) >> bit & 1
                res.append((lane, which, pol, naive, seq, opp, real))
                dut._log.info("lane %d ev%d %s: single write -> latch %d (false edge expected); sequence -> %d; "
                              "opposite edge -> %d; real edge -> %d" % (lane, which, pol, naive, seq, opp, real))
                await host.run(lambda k: (k.set_xctrl2(lane, 0), k.lw(lane, K.L_STATUS, 0xC000)))
    # resync watcher + anchor on lane 0: a PULL that loads the OSR freezes the lane; a selected edge releases it
    anc = assemble(".program anc\n    pull\n    push\n")["anc"]
    for pol in ("rise", "fall"):
        board.drive(PA, 1)
        board.drive(PB, 0)
        await settle_pins(dut)
        old_pin, new_pin = (PB, PA) if pol == "rise" else (PA, PB)
        e = (1 << 5) if pol == "rise" else (1 << 6)
        old_v, new_v = (old_pin | e | 1 << 7), (new_pin | e | 1 << 7)
        frz = []
        for mode in ("single", "sequence"):
            await host.run(lambda k: (k.stop(0), k.load(anc, 0), k.set_xctrl2(0, old_v), k.start(0)))
            await host.write(lane_addr(0, K.L_TXF), 0x1234)
            await ClockCycles(dut.clk, 20)
            f0 = (await status(host, 0)) >> FROZEN & 1
            if mode == "single":
                await host.run(lambda k: k.set_xctrl2(0, new_v))
            else:
                await host.run(lambda k: k.repoint_watch(0, new_v))
            f1 = (await status(host, 0)) >> FROZEN & 1
            frz.append((mode, f0, f1))
            dut._log.info("resync %s, %s: frozen before %d, after the re-point %d" % (pol, mode, f0, f1))
            await host.run(lambda k: (k.stop(0), k.set_xctrl2(0, 0)))
            await host.get_words(0, 1, timeout_cycles=2000)        # empty the RX FIFO if the push ran
        res.append(("resync", pol, frz))
    for r in res:
        if r[0] == "resync":
            (_, f0s, f1s), (_, f0q, f1q) = r[2]
            assert f0s == 1 and f1s == 0, "single write: a false release of the frozen lane was expected (F2)"
            assert f0q == 1 and f1q == 1, "sequence: the lane must stay frozen"
        else:
            lane, which, pol, naive, seq, opp, real = r
            assert naive == 1, "single write: the false edge of F2 was expected (lane %d ev%d %s)" % (lane, which, pol)
            assert seq == 0, "sequence: no false edge (lane %d ev%d %s)" % (lane, which, pol)
            assert opp == 0, "the opposite edge must not set the latch"
            assert real == 1, "sequence: the real edge after arming must be caught"
    check_no_contention(board)


@cocotb.test(skip=GATES)
async def test_a1_repoint_window(dut):
    """U5, the missed edge. Rising watcher ev0 on lane 0, old pin A held at 1, new pin B at 0, and B rises near
    the re-pointing write. Back-door probes give the clock N of that write at the lane (bus_we, offset 0x1D) and
    the clock r in which the synchronised B first reads 1. The spec (ENCODING.md section 3: compare the watched
    pin's level now with its level in the clock before) catches the edge iff r >= N+1. The RTL with a single write
    misses r = N+1 (it compares B with A's old level in that clock): a missed edge. With the sequence, the edge
    is caught iff it reaches the watcher at or after the clock the ARMING write takes effect, with no gap."""
    board, host = await start_chip(dut)
    core = dut.user_project.u_core
    lane = core.g_lane[0].u_lane
    old_v, new_v = x2_ev(0, PA, 1, 0), x2_ev(0, PB, 1, 0)

    async def trial(mode, t_pad):
        """One re-point with the pad edge of B t_pad clocks after the call (None: no edge). Returns
        (clock of the last XCTRL2 write after the call, r = B's synchronised rise - that clock, latch)."""
        board.drive(PA, 1)
        board.drive(PB, 0)
        await settle_pins(dut)
        await host.run(lambda k: (k.set_xctrl2(0, old_v), k.lw(0, K.L_STATUS, 0xC000)))
        log = {"we": [], "b": None, "cyc": 0}

        async def mon():
            while True:
                await RisingEdge(dut.clk)
                await ReadOnly()
                log["cyc"] += 1
                if int(lane.bus_we.value) and int(lane.bus_off.value) == 0x1D:
                    log["we"].append(log["cyc"])
                if log["b"] is None and int(core.pins_bus.value) >> PB & 1:
                    log["b"] = log["cyc"]

        async def pad(t):
            await ClockCycles(dut.clk, t)
            board.drive(PB, 1)
        m = cocotb.start_soon(mon())
        p = cocotb.start_soon(pad(t_pad)) if t_pad is not None else None
        if mode == "single":
            await host.run(lambda k: k.set_xctrl2(0, new_v))
        else:
            await host.run(lambda k: k.repoint_watch(0, new_v))
        await ClockCycles(dut.clk, 12)
        m.cancel()
        if p is not None:
            p.cancel()
        got = (await status(host, 0)) >> 14 & 1
        n = log["we"][-1]
        r = None if log["b"] is None else log["b"] - n
        await host.run(lambda k: (k.set_xctrl2(0, 0), k.lw(0, K.L_STATUS, 0xC000)))
        return n, r, got

    rows = {"single": [], "sequence": []}
    for mode in ("single", "sequence"):
        n0, _, _ = await trial(mode, None)          # calibration: clock of the last XCTRL2 write
        _, r0, _ = await trial(mode, n0)            # pad edge at that clock: r0 = synchroniser latency offset
        for want in range(-3, 6):
            t = n0 + want - r0
            if t < 1:
                continue
            _, r, got = await trial(mode, t)
            rows[mode].append((r, got))
    for mode in rows:
        dut._log.info("%s: (r = clock of B's synchronised rise - clock N of the last XCTRL2 write, latch) %s"
                      % (mode, sorted(set(rows[mode]), key=lambda t: (t[0] is None, t[0]))))
    single = dict(rows["single"])
    seq = dict(rows["sequence"])
    # single write: r = N+1 is the hole (missed; the spec catches it); r >= N+2 caught; r <= N not caught
    assert 1 in single and single[1] == 0, "the single write's missed edge (r = N+1) was expected: %s" % single
    assert all(v == 1 for r, v in single.items() if r is not None and r >= 2), single
    # sequence (N = the arming write): caught iff r >= N+1, which is also the spec's answer
    assert all(v == (1 if r >= 1 else 0) for r, v in seq.items() if r is not None), seq
    assert any(r == 1 for r in seq), "the scan should place an edge at r = N+1 of the arming write: %s" % seq


# ------------------------------------------------------------------------------ quiescent drain
FILL = """
.program fill
top:
    ld x, [255]
    add x, 1
    st x, [255]
    set y, 31
loop:
    ld x, [255]
    xor x, y
    shl x, 3
    st x, [y+128]
    stb y, [y+640]
    jmp y-- loop
    jmp top
"""


def backdoor(dut, lane):
    """The lane's program store, read straight from the memory array (RTL: kairos_pmem_bm.mem; with MACRO=yes the
    foundry model's array)."""
    if GATES:
        # routed netlist: the macro instance keeps its hierarchical name as one (escaped) identifier
        want = "u_core.g_lane[%d].u_pmem.u_mem" % lane
        def child(h, name):          # attribute access below an escaped name fails in this cocotb/Icarus; iterate
            return [c for c in h if c._name.strip().lstrip("\\") == name][0]
        arr = child(child(child(dut.user_project, want), "i_SRAM_1P_behavioral_bm_bist"), "memory")
    else:
        pm = dut.user_project.u_core.g_lane[lane].u_pmem
        try:
            arr = pm.u_mem.i_SRAM_1P_behavioral_bm_bist.memory
        except AttributeError:
            arr = pm.mem
    return [int(arr[i].value) for i in range(256)]


@cocotb.test()
async def test_a1_drain(dut):
    """Quiescent drain (009 section 1). Both lanes run a program that keeps storing a changing pattern into their
    own memory (words 128-159, bytes 640-671, a pass counter in word 255) with st and stb. After a random run
    time: one CTRL write of 0, 64 clocks, then per word INSTR = `ld x, [A]` and a read of X, for all 256 words of
    both lanes. The result must equal the memory array read through the back door after the stop, and the
    memory must not change during the drain (back door again at the end). Repeated for 4 random stop times,
    with dividers 1 and 3 (lane 1). Also checked: PC unchanged by the drain."""
    board, host = await start_chip(dut)
    rnd = random.Random(8)
    prog = assemble(FILL)["fill"]
    for l in (0, 1):                     # the foundry SRAM model starts as X: give every word a value first
        for i in range(0, 256, 32):
            await host.write_burst(K.R_IMEM + K.PMEM_WORDS * l + i, [0x5000 + 256 * l + i + j for j in range(32)])
    for trial in range(2 if GATES else 4):
        await host.run(lambda k: (k.stop([0, 1]), k.load(prog, 0, offset=0), k.load(prog, 1, offset=0)))
        await host.run(lambda k: k.set_clkdiv(1, 3 if trial % 2 else 1))
        await host.run(lambda k: k.start([0, 1]))
        await ClockCycles(dut.clk, rnd.randrange(3000, 9000))
        await host.quiesce(64)
        before = [backdoor(dut, l) for l in (0, 1)]
        pcs = [await host.read(lane_addr(l, K.L_ADDR)) & 0xFF for l in (0, 1)]
        got = [await host.drain_lane_mem(l, range(256)) for l in (0, 1)]
        after = [backdoor(dut, l) for l in (0, 1)]
        pcs2 = [await host.read(lane_addr(l, K.L_ADDR)) & 0xFF for l in (0, 1)]
        for l in (0, 1):
            bad = [(a, got[l][a], before[l][a]) for a in range(256) if got[l][a] != before[l][a]]
            dut._log.info("trial %d lane %d: pass counter %d, PC %d -> %d, %d of 256 words differ%s"
                          % (trial, l, before[l][255], pcs[l], pcs2[l], len(bad), (", first " + str(bad[:3])) if bad else ""))
            assert not bad, "drain != back door (trial %d lane %d)" % (trial, l)
            assert after[l] == before[l], "the memory changed during the drain"
            assert pcs2[l] == pcs[l], "the drain moved the PC"
            assert before[l][255] > 0, "the program did not run"
    check_no_contention(board)


@cocotb.test()
async def test_a1_drain_evvec_hazard(dut):
    """The drain's one known hazard, measured: an EVVEC-enabled event latch that is set on the stopped lane makes the
    injected `ld` take the vector instead (PC = EVVEC, X not loaded), so the drained word is wrong. Writing EVVEC = 0
    (enables off) before the drain removes it. Expected: wrong word with the latch set and EVVEC on; right word after
    EVVEC = 0."""
    board, host = await start_chip(dut)
    await host.run(lambda k: k.stop([0, 1]))
    await host.write(K.R_IMEM + 77, 0xCAFEF00D)
    await host.write(lane_addr(0, K.L_X), 0x11111111)
    board.drive(PA, 0)
    await settle_pins(dut)
    await host.run(lambda k: (k.set_xctrl2(0, x2_ev(0, PA, 1, 0)), k.lw(0, K.L_STATUS, 0xC000)))
    await host.write(lane_addr(0, K.L_EVVEC), 0x100 | 40)          # ev0 takes the vector, EVVEC = 40
    board.drive(PA, 1)                                             # rising edge: ev0 set on the stopped lane
    await settle_pins(dut)
    st = await status(host, 0)
    await host.quiesce(64)
    w1 = (await host.drain_lane_mem(0, [77]))[0]
    pc1 = await host.read(lane_addr(0, K.L_ADDR)) & 0xFF
    await host.write(lane_addr(0, K.L_EVVEC), 0)                    # mitigation: enables off
    w2 = (await host.drain_lane_mem(0, [77]))[0]
    dut._log.info("ev0 latch %d; drained with EVVEC on: %#x (PC now %d); after EVVEC = 0: %#x"
                  % (st >> 14 & 1, w1, pc1, w2))
    assert st >> 14 & 1
    assert w1 != 0xCAFEF00D and pc1 == 40, "expected the vector to be taken instead of the ld"
    assert w2 == 0xCAFEF00D
    check_no_contention(board)
