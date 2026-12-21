#!/usr/bin/env python3
"""Every planted bug must make the core's proof FAIL.   python3 mutate_rv.py   (needs the OSS CAD Suite environment)

Each entry: (description, text in src/rv_core.v, replacement)."""
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
RTL = os.path.join(HERE, "..", "src")

MUTANTS = [
    ("skid register not used: the word in flight is lost when a load or store borrows the memory",
     "end else if (fl_valid) begin", "end else if (1'b0) begin"),
    ("a taken branch does not squash the instruction in D (the gap after a taken branch becomes 1)",
     "wire d_adv     = x_done & ir_valid & ~d_block & ~x_redirect;", "wire d_adv     = x_done & ir_valid & ~d_block;"),
    ("jal does not redirect the fetch (its gap becomes 1)",
     "wire redirect  = x_redirect | d_jal_go;", "wire redirect  = x_redirect;"),
    ("DATA-DEPENDENT TIMING: a shift by 16 or more takes an extra cycle",
     "wire x_multi = x_load | x_store | x_wait | x_halt;", "wire x_multi = x_load | x_store | x_wait | x_halt | (x_sel[6] & xb[4]);"),
    ("DATA-DEPENDENT TIMING: a branch whose operands are equal in the low byte resolves as jalr does, taken or not",
     "wire x_redirect = x_first & (x_jalr | (x_branch & cond));", "wire x_redirect = x_first & (x_jalr | (x_branch & (cond | (xa[7:0] == xb[7:0]))));"),
    ("MEMORY-DEPENDENT TIMING: no fetch is issued when the word just read has bit 31 set",
     "wire        issue    = redirect | (~x_memacc & (ir_free | ~in_valid));", "wire        issue    = redirect | (~x_memacc & (ir_free | ~in_valid) & ~(fl_valid & mem_rdata[31]));"),
    ("a store takes one cycle only",
     "wire x_multi = x_load | x_store | x_wait | x_halt;", "wire x_multi = x_load | x_wait | x_halt;"),
    ("x0 can be written",
     "wire        x_wreg   = x_valid & x_wr & ~x_rd[4] & (x_rd[3:0] != 4'd0);", "wire        x_wreg   = x_valid & x_wr & ~x_rd[4];"),
    ("a lane FIFO read does not block when the FIFO is empty",
     "wire d_block   = (|(d_rd_rx & ~rx_valid)) |", "wire d_block   = 1'b0 |"),
    ("MEMORY PORT: loads and stores are not announced as requests (a host access could collide with them)",
     "assign mem_req = issue | x_memacc;", "assign mem_req = issue;"),
    ("MEMORY PORT: the core takes the memory output as an instruction in a cycle after no request",
     "        fl_valid <= issue;", "        fl_valid <= 1'b1;"),
    ("FLAGS-DEPENDENT TIMING outside waits: an instruction is held while IRQ flag 0 is set",
     "wire d_adv     = x_done & ir_valid & ~d_block & ~x_redirect;", "wire d_adv     = x_done & ir_valid & ~d_block & ~x_redirect & ~flags[8];"),
]


def run(task_args, workdir):
    r = subprocess.run(["sby", "-f"] + task_args, cwd=workdir, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    return "DONE (PASS" in r.stdout, r.stdout


def main():
    src = open(os.path.join(RTL, "rv_core.v")).read()
    ok = True
    with tempfile.TemporaryDirectory() as wd:
        os.makedirs(os.path.join(wd, "src"))
        os.makedirs(os.path.join(wd, "formal"))
        shutil.copy(os.path.join(HERE, "rv_core.sby"), os.path.join(wd, "formal", "rv_core.sby"))
        fwd = os.path.join(wd, "formal")
        open(os.path.join(wd, "src", "rv_core.v"), "w").write(src)
        p1, _ = run(["rv_core.sby", "prove"], fwd)
        print(f"unmodified design: core proof {'PASS' if p1 else 'FAIL'}")
        ok = p1
        caught = 0
        for desc, old, new in MUTANTS:
            if src.count(old) != 1:
                print(f"NOT APPLIED (text found {src.count(old)} times): {desc}")
                ok = False
                continue
            open(os.path.join(wd, "src", "rv_core.v"), "w").write(src.replace(old, new))
            shutil.rmtree(os.path.join(fwd, "rv_core_prove"), ignore_errors=True)
            passed, _ = run(["rv_core.sby", "prove"], fwd)
            if passed:
                ok = False
                print(f"NOT caught: {desc}")
            else:
                caught += 1
                print(f"proof fails, as it must: {desc}")
        print(f"{caught}/{len(MUTANTS)} planted bugs make the proof fail")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
