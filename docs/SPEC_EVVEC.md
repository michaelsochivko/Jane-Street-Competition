# Chip A1: the event vector (EVVEC), as built

Chip A1 keeps chip A's RTL unchanged. This section replaces section 4 of `p5_model/ENCODING.md` for chip A1.
The model in `chip_a1/model/kairos/model.py` follows it. Read from `chip_a1/src/kairos_lane.v`: the `evv`, `issue`,
`stalling`, `tmo_arm` and `pc_stall` wires near line 1007, the latch update near line 1290, and the abandon block
near line 1349. Lockstep evidence is in `REPORT8_A1.md`, item 1.

## Register

Lane register 0x1E holds EVVEC. Bits `[7:0]` are the vector address. Bit `[8]` lets latch ev0 take the vector and
bit `[9]` lets latch ev1 take it. The register reads as 0. It is a configuration latch, so the host-write rules of
the configuration registers apply.

## The rule

Let `evv` mean that a latch which is set is also enabled: `(ev0 & EVVEC[8]) | (ev1 & EVVEC[9])`.

1. **The vector is taken only when an instruction would issue.** An issue happens on a lane tick when the lane is
   not counting down a delay, is not in the empty tick after a load or store, and has not hit a breakpoint. If
   `evv` holds at an issue, the instruction is abandoned and does not run. This covers every way a word can
   issue:
   - a fetched word;
   - a stalled instruction that issues again;
   - a word injected through INSTR or `out exec`/`mov exec`;
   - a host single step;
   - an instruction injected into a disabled lane.

   **There is no vector during a delay, during the empty tick, in a `fetch_busy` clock, while an anchor holds
   the lane frozen (it has no divider ticks), or while a disabled lane has nothing to run.** A single step
   or an injected word still issues on a frozen lane, so the vector can be taken there. An event that arrives in any of those states
   is taken at the next issue. A vector cannot shorten a delay.
2. **The breakpoint wins.** If the breakpoint matches at that tick (break enabled, PC = break address, not in a
   delay, no injected word pending, no skip, no step), the lane halts and no vector is taken. The latch stays
   set, so the vector is taken at the first issue after the host resumes the lane.
3. **What the vector does.** It acts as a timeout does at its expiry:
   - EPC gets the abandoned instruction's PC (for an injected word, the lane's PC);
   - PC gets EVVEC[7:0];
   - the delay of the abandoned instruction is not loaded;
   - the stalled state, any active timeout count, a pending injected word (it is lost), an IRQ wait and the
     breakpoint skip are cleared.

   The instruction at EVVEC issues at the lane's next tick, and the vector can pre-empt it too (rule 5).
4. **The vector clears the enabled latches.** In the clock the vector is taken, each latch whose enable bit is set
   is cleared. A latch whose enable is off keeps its value.
5. **An edge in the same clock wins.** If a watched edge arrives in the clock in which the vector clears its latch,
   the latch stays set. The vector is then taken again at the next issue, which is the first instruction at
   EVVEC. That second vector sets EPC = EVVEC. The first EPC is lost.
6. **The abandoned instruction keeps only these effects:**
   - **Side-set** is driven, as for a stalled instruction. That includes side-set pindirs.
   - **The TX/RX stall flags.** If the instruction would have stalled on its FIFO in that tick, the lane's
     TXSTALL or RXSTALL event is raised (FDEBUG).
   - **The TIMEOUT coincidence.** If the instruction is armed for a timeout (E[7] = 1) and is of a stallable
     kind (class 0, not JMP or SET), its timeout count advances as on a stalled tick. The count loads TMO if no
     count was active, or counts down if one was. If the count is 0, the TIMEOUT flag is set. This happens
     whether or not the instruction would really have stalled, so with TMO = 0 every abandoned T instruction
     sets TIMEOUT. PC still goes to EVVEC, not to TMO_VECTOR.
   - **Autopull.** No background refill happens in that tick if the abandoned instruction touches the OSR.

   Nothing else happens. There is no pin or pindir write, no FIFO push or pull, no register write, no load or
   store (the memory port is not used), no IRQ set or clear, and no RXDROP.
7. **Lost and merged events, stated explicitly:**
   - Two or more edges of one latch between two issues count as one event and give one vector.
   - If ev0 and ev1 are both enabled and both set at the issue, one vector clears both. After that the program
     cannot tell which event (or both) caused the vector. Give the two events different lanes, or enable only one
     latch, if the cause matters.
   - An edge in the vector's own clock gives a second vector (rule 5). The first EPC is lost.
   - An event on a latch whose enable is off sets the latch without a vector. If the program or the host turns
     the enable on later, the stale latch takes the vector at the next issue. The driver clears both latches
     whenever it writes EVVEC (`configure()` writes STATUS = 0xC26E).
   - A program read of the latch (`jmp ev0`, a completing `wait`) runs only if that instruction issues, and at
     that issue the vector pre-empts it while the latch is enabled. So a lane cannot poll a latch that is enabled
     in EVVEC.
   - A host clear (STATUS bit 14 or 15) in the clock of an edge loses to the edge.
8. **Lanes that are not running.** On a disabled lane, an instruction injected through INSTR issues, so rule 1
   applies to it. With an enabled latch set, the injected word is abandoned and PC moves to EVVEC. The quiescent
   drain of lane memory therefore writes EVVEC = 0 first, or must know that the enables are off (`REPORT8_A1.md`,
   item 3).

## Differences from `p5_model/ENCODING.md` section 4 (the model as first written)

| ENCODING.md section 4 (old) | Chip A / A1 (this section) |
|---|---|
| taken at the next tick in any state (stall, delay, empty tick, about to run) | taken only at an issue (rule 1) |
| the latch stays set until the program reads it; no second vector meanwhile | the vector clears the enabled latches (rule 4) |
| breakpoint precedence not stated | the breakpoint wins (rule 2) |
| side-set of the abandoned instruction not stated | applied (rule 6) |
| TIMEOUT not stated (REPORT2 said "not set") | set in the coincidence case (rule 6) |
| lost and merged events not stated | stated (rule 7) |

## Assembler

The assembler is unchanged: `.evvec LABEL ev0|ev1|both`.
