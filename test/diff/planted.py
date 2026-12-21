"""Sensitivity check of the lockstep test: each planted RTL bug must be caught.

Usage (from this directory, with the OSS CAD Suite environment loaded):
    python3 planted.py [SEEDS] [CYCLES] [REGEX]     # REGEX: only the bugs whose name matches
Each entry replaces one piece of RTL text in a temporary copy of src/ and runs
the lockstep test on it. The line printed gives the seed and cycle of the first
mismatch, or MISSED if the test passed (which would be a hole in the test)."""
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "..", "src")
BUGS = [
    # ---- lanes and pin unit (from P1's list, without the DMA and data-buffer entries) ----
    ("fetch uses the current PC, not the next", "kairos_lane.v",
     "assign pm_addr = pc_n;", "assign pm_addr = pc;"),
    ("far jump bits ignored", "kairos_lane.v",
     "jump_val ? wr_val[7:0] : {Fj, arg[4:0]}", "jump_val ? wr_val[7:0] : {3'd0, arg[4:0]}"),
    ("PC5 page wrap ignored", "kairos_lane.v",
     "pc5 ? {pc[7:5], pc[4:0] + 5'd1} : (pc + 8'd1)", "(pc + 8'd1)"),
    ("lane does not hold when its store was written", "kairos_lane.v",
     "wire        live     = !fetch_busy;", "wire        live     = 1'b1;"),
    ("timed write: odd ALARM treated as even", "kairos_lane.v",
     "(&dt[30:2]) && (dt[1] || alarm[0]);", "(&dt[30:2]) && dt[1];"),
    ("half-cycle write shown half a cycle early", "kairos_core.v",
     "pa <= pad_state(val_h0, oe_h0, cfg_oinv, cfg_od) ^ pb;", "pa <= pad_state(po_n[15:0], oe_n, cfg_oinv, cfg_od) ^ pb;"),
    ("open drain applied after the pad flops' input (enable only)", "kairos_core.v",
     "pad_state = {(oe & ~od) | (oe & od & ~v[7:0]), v[15:8], v[7:0] & ~od};", "pad_state = {oe, v[15:8], v[7:0] & ~od};"),
    ("cell output register takes the wrong cell", "kairos_core.v",
     "cell_q <= cell_comb;", "cell_q <= {cell_comb[0], cell_comb[1]};"),
    ("cell pad override loses to the lanes and the core", "kairos_core.v",
     "        po_n[cw_pin[i][3:0]] = cell_comb[i];\n        hv_n[cw_pin[i][3:0]] = 1'b0;", "        hv_n[cw_pin[i][3:0]] = 1'b0;"),
    ("shared adder always uses X", "kairos_lane.v",
     "(add_y ? y : x) + add_bx", "x + add_bx"),
    ("joined FIFO reads the wrong half", "kairos_lane.v",
     "(tx8 && tx_ri[LH]) ? fifo_hi : fifo_lo;", "fifo_lo;"),
    ("slot uses the OUT mask for SET", "kairos_lane.v",
     "wire [31:0] smask  = slot_set ? setmask : outmask;", "wire [31:0] smask  = outmask;"),
    # ---- what is new in P4: slimmed lanes, shared pins, lane-core FIFO ports, flags, memory port ----
    ("the light lane has a CRC unit after all", "kairos_core.v",
     ".HAS_CRC(g == 0 ? L0_CRC : L1_CRC),", ".HAS_CRC(1),"),
    ("the light lane has a timed-write slot after all", "kairos_core.v",
     ".HAS_SLOT(g == 0 ? L0_SLOT : L1_SLOT),", ".HAS_SLOT(1),"),
    ("the light lane has MASK and MATCH after all", "kairos_core.v",
     ".HAS_MATCH(g == 0 ? L0_MATCH : L1_MATCH)", ".HAS_MATCH(1)"),
    ("lane 1 has a FIFO of 4 + 4 words", "kairos_core.v",
     ".LH(g == 0 ? L0_LH : L1_LH),", ".LH(2),"),
    ("without a slot `at` drops the write instead of doing it at once", "kairos_lane.v",
     "wire        imm_w  = commit && pw_en && !eATs;", "wire        imm_w  = commit && pw_en && !eAT;"),
    ("pin priority: a lane's half-cycle write survives a write by the core", "kairos_core.v",
     "    hv_n = hv_n & ~c_pm[15:0];", "    hv_n = hv_n;"),
    ("pin priority: the core loses to lane 1", "kairos_core.v",
     "    po_n = (po_n & ~c_pm) | (c_pv & c_pm);", "    po_n = (po_n & ~(c_pm & ~l_om[1])) | (c_pv & c_pm & ~l_om[1]);"),
    ("the core cannot write output enables", "kairos_core.v",
     "    oe_n = (oe_n & ~c_pm[23:16]) | (c_pv[23:16] & c_pm[23:16]);", "    oe_n = oe_n;"),
    ("TGL toggles from zero, not from the output word", "rv_core.v",
     "({32{pw_tgl}} & ~outw)", "({32{pw_tgl}})"),
    ("ODB writes the bit without inverting it", "rv_core.v",
     "{32{pw_odb & ~alu_res[0]}}", "{32{pw_odb & alu_res[0]}}"),
    ("BIT cannot reach the virtual pins (4-bit pin select)", "rv_core.v",
     "wire [31:0] bit_m = 32'd1 << osel;", "wire [31:0] bit_m = 32'd1 << osel[3:0];"),
    ("FLAGS: lane 1's flags are lane 0's", "kairos_core.v",
     "wire [15:0] c_flags = {irq, l_rxfull[1], l_txe[1], ~l_txfull[1], l_rxv[1],", "wire [15:0] c_flags = {irq, l_rxfull[0], l_txe[0], ~l_txfull[0], l_rxv[0],"),
    ("an event wait ignores FMASK", "rv_core.v",
     "wire        ev           = (|evdiff) | (|(flags & fmask));", "wire        ev           = (|evdiff);"),
    ("CTL cannot clear IRQ flags", "rv_core.v",
     "assign irq_clr = {8{pw_ctl}} & alu_res[15:8];", "assign irq_clr = 8'd0;"),
    ("a push by the core is not held back when the FIFO has one free word", "rv_core.v",
     "(|(d_wr_tx & (tx_full | (tx_afull & tx_push))))", "(|(d_wr_tx & tx_full))"),
    ("a read of RX0/RX1 does not wait for a word", "rv_core.v",
     "wire d_block   = (|(d_rd_rx & ~rx_valid)) |", "wire d_block   = 1'b0 |"),
    ("the core pops a lane FIFO for an instruction that is squashed", "rv_core.v",
     "assign rx_pop  = {2{d_adv & run}} & d_rd_rx;", "assign rx_pop  = {2{x_done & ir_valid & ~d_block & run}} & d_rd_rx;"),
    ("the core's push goes to the other lane", "rv_core.v",
     "assign tx_push = {pw & (pw_idx == 4'd7), pw & (pw_idx == 4'd6)};", "assign tx_push = {pw & (pw_idx == 4'd6), pw & (pw_idx == 4'd7)};"),
    ("a host push wins over a push by the core", "kairos_lane.v",
     "wire [31:0] tx_wd = c_push ? c_wdata : bus_wdata;", "wire [31:0] tx_wd = host_push ? bus_wdata : c_wdata;"),
    ("host memory write served while the core uses the port", "kairos_core.v",
     "wire        g_w    = mp_w && !c_req;", "wire        g_w    = mp_w;"),
    ("host memory read served while the core uses the port", "kairos_core.v",
     "wire        g_r    = mp_r && !c_req;", "wire        g_r    = mp_r;"),
    ("the core's requests are not announced for loads and stores", "rv_core.v",
     "assign mem_req = issue | x_memacc;", "assign mem_req = issue;"),
    ("the read-ahead register is loaded a cycle late", "kairos_core.v",
     "      if (mp_take) begin\n        mcap <= mem_dout;", "      if (mcap_v ^ mp_take) begin\n        mcap <= mem_dout;"),
    ("a lost host access is not flagged", "kairos_core.v",
     "        if (mp_left) memerr <= 1'b1;\n      end else if (h_rd) begin", "      end else if (h_rd) begin"),
    ("the core executes in the cycle in which run falls", "rv_core.v",
     "wire x_first = run & (xst == XS_RUN) & x_valid;", "wire x_first = (xst == XS_RUN) & x_valid;"),
    # ---- the core itself (from P3's list, where the text still exists) ----
    ("load takes its data one byte lane off (lb/lbu select)", "rv_core.v",
     "la[0] ? mem_rdata[15:8]  : mem_rdata[7:0]", "la[0] ? mem_rdata[7:0]  : mem_rdata[15:8]"),
    ("taken branch does not squash the instruction in D", "rv_core.v",
     "wire d_adv     = x_done & ir_valid & ~d_block & ~x_redirect;", "wire d_adv     = x_done & ir_valid & ~d_block;"),
    ("no forwarding into rs2", "rv_core.v",
     "wire        fwd2  = x_wreg & (x_rd[3:0] == d_rs2[3:0]) & ~d_rs2[4];", "wire        fwd2  = 1'b0;"),
    ("skid register not used after a load or store (in-flight word lost)", "rv_core.v",
     "end else if (fl_valid) begin", "end else if (1'b0) begin"),
    ("deadline wait ends one cycle late", "rv_core.v",
     "wire        time_reached = ~t_sign;", "wire        time_reached = ~t_sign & ~t_equal;"),
    ("LATE flag not forwarded to FLAGS", "rv_core.v",
     "{15'd0, late_q | late_set, flags}", "{15'd0, late_q, flags}"),
    ("DL not forwarded after a write to x17", "rv_core.v",
     "wire [31:0] p_dl     = dl_fwd ? alu_res : dl;", "wire [31:0] p_dl     = dl;"),
    ("sra shifts in zeros", "rv_core.v",
     "wire [32:0] sh_ext = {x_sha & sh_in[31], sh_in};", "wire [32:0] sh_ext = {1'b0, sh_in};"),
    ("store byte strobes ignore the address", "rv_core.v",
     "(4'b0001 << aa[1:0])", "4'b0001"),
    ("jal resolved one cycle late (fetch of the fall-through not squashed)", "rv_core.v",
     "wire redirect  = x_redirect | d_jal_go;", "wire redirect  = x_redirect;"),
    ("event wait ignores EVMASK bit 0", "rv_core.v",
     "wire [31:0] evdiff       = (pins ^ snap) & evmask;", "wire [31:0] evdiff       = (pins ^ snap) & evmask & 32'hFFFFFFFE;"),
    ("x0 can be written", "rv_core.v",
     "wire        x_wreg   = x_valid & x_wr & ~x_rd[4] & (x_rd[3:0] != 4'd0);", "wire        x_wreg   = x_valid & x_wr & ~x_rd[4];"),
    ("load into a port register writes the port", "rv_core.v",
     "wire        pw       = x_first & x_wr & x_rd[4] & ~x_load;", "wire        pw       = x_first & x_wr & x_rd[4];"),
    ("EVT not forwarded in the cycle of the change", "rv_core.v",
     "wire [31:0] p_evt    = {pin_chg ? tcnt : evt, 4'd0};", "wire [31:0] p_evt    = {evt, 4'd0};"),
    ("auipc adds 4", "rv_core.v",
     "wire [31:0] d_a = d_auipc ? {21'd0, ir_pc, 2'b00} : rs1v;", "wire [31:0] d_a = d_auipc ? {21'd0, ir_pc + 9'd1, 2'b00} : rs1v;"),
]


def main():
    seeds = sys.argv[1] if len(sys.argv) > 1 else "20"
    cycles = sys.argv[2] if len(sys.argv) > 2 else "1000"
    only = sys.argv[3] if len(sys.argv) > 3 else ""       # regular expression: run only matching bugs
    bugs = [b for b in BUGS if re.search(only, b[0])]
    caught = 0
    for name, fname, old, new in bugs:
        d = tempfile.mkdtemp(prefix="planted_")
        for f in os.listdir(SRC):
            if f.endswith(".v"):
                shutil.copy(os.path.join(SRC, f), d)
        p = os.path.join(d, fname)
        text = open(p).read()
        if old not in text:
            print(f"{name}: BUG DID NOT APPLY (RTL text changed)")
            continue
        open(p, "w").write(text.replace(old, new, 1))
        env = dict(os.environ, SEEDS=seeds, CYCLES=cycles, SRC=d, SIM_BUILD=os.path.join(d, "sim_build"),
                   COCOTB_RESULTS_FILE=os.path.join(d, "results.xml"))
        out = subprocess.run(["make", "-C", HERE], env=env, capture_output=True, text=True).stdout
        m = re.search(r"mismatch at seed (\d+) cycle (\d+)", out) or re.search(r"(memory) mismatch at the end of seed (\d+)", out)
        if m:
            caught += 1
            print(f"{name}: caught at seed {m.group(1)} cycle {m.group(2)}", flush=True)
        elif "matched the model" in out:
            print(f"{name}: MISSED", flush=True)
        else:
            caught += 1 if "FAIL" in out else 0
            print(f"{name}: " + ("caught (test failed)" if "FAIL" in out else "ERROR running the test"), flush=True)
        shutil.rmtree(d, ignore_errors=True)
    print(f"planted bugs caught: {caught}/{len(bugs)}")


if __name__ == "__main__":
    main()
