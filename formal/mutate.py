#!/usr/bin/env python3
"""Non-vacuity check of the formal proofs: every property must FAIL on a
deliberately broken design. Portable (no GNU sed): run `python3 mutate.py`
with the OSS CAD Suite environment loaded. Exit status 0 only if every
mutant was rejected by its proof."""
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "src")
MUTANTS = [
    # name, proof, file, old text, new text
    ("tx_bound", "lane", "kairos_lane.v", "assert(tx_cnt <= txcap);", "assert(tx_cnt < txcap);"),
    ("rx_bound", "lane", "kairos_lane.v", "wire        rx_full_w  = (rx_cnt >= rxcap);", "wire        rx_full_w  = (rx_cnt > rxcap);"),
    ("pop_empty", "lane", "kairos_lane.v", "(osc >= pull_thresh) && !tx_empty_w;", "(osc >= pull_thresh);"),
    ("push_full", "lane", "kairos_lane.v", "push_en = !rx_full_w;", "push_en = 1'b1;"),
    ("core_pop_empty", "lane", "kairos_lane.v", "wire rx_pop_ok  = (c_pop || host_pop) && (rx_cnt != 4'd0);", "wire rx_pop_ok  = (c_pop || host_pop);"),
    ("core_push_full", "lane", "kairos_lane.v", "wire tx_push_ok = (c_push || host_push) && tx_room;", "wire tx_push_ok = (c_push || host_push);"),
    ("dt_parity", "lane", "kairos_lane.v", "wire [31:0] dt        = time_now - alarm;", "wire [31:0] dt        = time_now - alarm + 32'd1;"),
    ("delay_issue", "lane", "kairos_lane.v", "wire issue     = run && !in_delay && !bp_hit;", "wire issue     = run && !bp_hit;"),
    ("fetch_hold", "lane", "kairos_lane.v", "wire        live     = !fetch_busy;", "wire        live     = 1'b1;"),
    ("slot_exact", "lane", "kairos_lane.v", "wire        dt_edge   = (&dt[30:2]) && (dt[1] || alarm[0]);", "wire        dt_edge   = (&dt[30:3]) && (dt[1] || alarm[0]);"),
    ("open_drain", "core", "kairos_core.v", "pad_state = {(oe & ~od) | (oe & od & ~v[7:0]), v[15:8], v[7:0] & ~od};", "pad_state = {(oe & ~od) | (oe & od & ~v[7:0]), v[15:8], v[7:0]};"),
    ("reset_oe", "core", "kairos_core.v", "pin_out <= 32'd0; pin_oe <= 8'd0; pa <= 24'd0;", "pin_out <= 32'd0; pin_oe <= 8'd0; pa <= 24'hFF0000;"),
    ("reset_oe_neg", "core", "kairos_core.v", "      wn1 <= 24'd0;\n      pb <= 24'd0;", "      wn1 <= 24'd0;\n      pb <= 24'h010000;"),
    ("pad_both_edges", "core", "kairos_core.v", "always @(negedge clk or negedge rst_nn) begin", "always @(posedge clk or negedge rst_nn) begin"),
    ("core_drives_od", "core", "kairos_core.v", "      pa <= pad_state(val_h0, oe_h0, cfg_oinv, cfg_od) ^ pb;", "      pa <= (pad_state(val_h0, oe_h0, cfg_oinv, cfg_od) | {16'd0, c_pm[7:0] & c_pv[7:0]}) ^ pb;"),
    ("mem_write_grant", "core", "kairos_core.v", "wire        g_w    = mp_w && !c_req;", "wire        g_w    = mp_w;"),
    ("mem_read_grant", "core", "kairos_core.v", "wire        g_r    = mp_r && !c_req;", "wire        g_r    = mp_r;"),
    # shadow-execution monitor
    ("sh_stale_compare", "shadow", "kairos_core.v", "wire [15:0] sh_mm_b = sh_diff(wp2,", "wire [15:0] sh_mm_b = sh_diff(wp1,"),
    # V1: no uio compare, so the old sh_no_oe_gate mutant has nothing to mutate; replaced by a pin-pairing bug
    ("sh_wrong_pair", "shadow", "kairos_core.v", "(w[15:8] ^ s[15:8] ^ iv[15:8])", "(w[15:8] ^ {s[14:8], s[15]} ^ iv[15:8])"),
    ("sh_n_chain_short", "shadow", "kairos_core.v", "      wn3 <= wn2;", "      wn3 <= wn1;"),
    ("sh_record_moves", "core", "kairos_core.v", "      if (sh_new) begin\n        sh_fail <= 1'b1;", "      if (sh_fa || sh_fb) begin\n        sh_fail <= 1'b1;"),
    ("sh_flag_cleared", "core", "kairos_core.v", "      if (w_shclr) begin", "      if (w_shclr || w_ctrl) begin"),
    ("sh_spurious_fail", "core", "kairos_core.v", "wire        sh_new = !sh_fail && (sh_fa || sh_fb);", "wire        sh_new = !sh_fail && (sh_fa || sh_fb || w_ctrl);"),
    ("sh_pins_unmasked", "core", "kairos_core.v", "sh_diff = {m[15:8] & (w[15:8]", "sh_diff = {(w[15:8]"),
]


def run(name, proof, fname, old, new):
    d = tempfile.mkdtemp(prefix="mut_")
    try:
        for f in ("kairos_lane.v", "kairos_core.v", "kairos_mem.v", "rv_core.v"):
            shutil.copy(os.path.join(SRC, f), d)
        p = os.path.join(d, fname)
        text = open(p).read()
        if old not in text:
            return "mutation did not apply"
        open(p, "w").write(text.replace(old, new, 1))
        sby = open(os.path.join(HERE, proof + ".sby")).read().replace("../src/", d + "/")
        open(os.path.join(d, "m.sby"), "w").write(sby)
        res = []
        for task in (["full", "light"] if proof == "lane" else [None]):     # a lane mutant must fail for one of the two lanes
            cmd = ["sby", "-f", "m.sby"] + ([task] if task else [])
            out = subprocess.run(cmd, cwd=d, capture_output=True, text=True).stdout
            m = re.findall(r"DONE \((\w+)", out)
            res.append(m[-1] if m else "ERROR")
        for r in ("FAIL", "UNKNOWN", "ERROR"):
            if r in res:
                return r
        return "PASS"
    finally:
        shutil.rmtree(d, ignore_errors=True)


def main():
    bad = 0
    for mut in MUTANTS:
        r = run(*mut)
        ok = r in ("FAIL", "UNKNOWN")      # UNKNOWN = the induction step failed: not proved
        bad += not ok
        print(f"{mut[0]:16s} {mut[1]:5s} {r:8s} {'rejected, as it must be' if ok else '<<< NOT rejected'}", flush=True)
    print(f"{len(MUTANTS) - bad}/{len(MUTANTS)} mutants rejected")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
