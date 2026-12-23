# P5 lane: instruction word, registers and rules, chip A1 edition (23 December 2026)

> **Chip A1 copy.** This is `p5_model/ENCODING.md` patched for chip A1 (`lean_lane_rtl/chip_a1`). The original is
> unchanged. Changes: section 4 (event vector) now states chip A's RTL rule (full text in `chip_a1/SPEC_EVVEC.md`);
> section 1 gains a second known INSTR-read difference; section 3 gains the driver rule for re-pointing a watcher
> (F2); section 2 marks EVVEC as built. Every change is marked **A1**. Evidence: `lean_lane_rtl/REPORT8_A1.md`.

This is the one description of both the Python model (`p5_model/sw/kairos/`) and the RTL prototype
(`lean_lane_rtl/variants/v4_lane.v`, "V4"). Where the RTL exists, the model follows it; every line marked
**model only** is in the model and not yet in any RTL. Section 7 lists the two places where the model
deliberately does not follow V4, and what V4 has that the model does not.

Evidence that the two agree: the directed program of the RTL bench (`lean_lane_rtl/tb/v4_directed_tb.v`,
phase 1, 22 words using every new instruction) runs on the model with the bench's expected registers,
memory, 30 ticks, and 30 / 88 / 73 clocks at dividers 1 / 3 / 2.5 (`tests/test_p5_lane.py v4_bench`);
phases 3 and 4 (track, anchor) are repeated at lane level in `tests/test_p5_sync.py`. That is a check of
one program and two scenarios, not a lockstep comparison.

## 1. The word

A lane's memory word is 32 bits. Bit 31 chooses the class. Nothing that exists in P4 moves.

### Class 0 (bit 31 = 0): every P4 word, unchanged

| Bits | Meaning (as in P4) |
|---|---|
| 15:0 | the PIO instruction: `[15:13]` opcode, `[12:8]` delay / side-set, `[7:0]` operands |
| 23:16 | extension byte E: `[23]` timeout, `[22]` at; JMP/WAIT `[21]` invert, `[20:16]` condition; 1-bit IN/OUT `[21]` crc `[20]` nrzi `[19]` stuff `[18]` man `[17]` noadopt; MOV `[21:19]` extended destination, `[18:16]` extended source or 1 = add, 2 = sub; SET `[21]` arithmetic `[20]` subtract |
| 26:24 | jump target bits 7:5 (JMP) |
| 27 | MOV: second destination table (empty) |
| 28 | JMP/WAIT: second condition table. Code 1 = `shfail` (P4). **New: code 2 = `ev0`, code 3 = `ev1`** |
| 30:29 | unused, 0 |

### Class 1 (bit 31 = 1): the extended class

| Bits | Field |
|---|---|
| 31 | 1 |
| 30:27 | xop |
| 26 | unused, 0 |
| 25:24 | r: 0 `x`, 1 `y`, 2 `isr`, 3 `osr` (the arithmetic and shift group uses bit 24 only: 0 `x`, 1 `y`) |
| 23:16 | k |
| 15:13 | m |
| 12:8 | delay / side-set, exactly as in a PIO word |
| 7:0 | a |

| xop | Mnemonic | Fields | Effect | Ticks |
|---|---|---|---|---|
| 0 | `ld REG, [A]` | REG = r; A = (base + k) mod 256; base = m[1:0]: 0 none, 1 `x`, 2 `y` | REG = mem[A]. `isr`: count 0; `osr`: count 0 (full), as `mov` | 2 |
| 1 | `st REG, [A]` | same | mem[A] = REG | 2 |
| 2 | `ldb REG, [A]` | byte address = (base + {a[1:0], k}) mod 1024 | REG = that byte, zero-extended (counts as `ld`) | 2 |
| 3 | `stb REG, [A]` | same | that byte = REG[7:0]; the other three bytes of the word keep their values | 2 |
| 4 | `and x\|y, S` | destination D = r[0]. m[2] = 1: S = the 16-bit constant {k, a}. m[2] = 0: S = a register chosen by a[2] and a[0] (PIO's source codes: 1 `x`, 2 `y`, 6 `isr`, 7 `osr`) | D = D AND S | 1 |
| 5 | `or x\|y, S` | same | OR | 1 |
| 6 | `xor x\|y, S` | same | XOR | 1 |
| 7 | `shl x\|y, N` | D = r[0]; N = a[4:0], 1-31 (the code 0 means 32 and gives 0; the assembler refuses it) | logical shift left | 1 |
| 8 | `shr x\|y, N` | same | logical shift right | 1 |
| 9 | `li REG, K16` | REG = r; K16 = {k, a} | REG = K16, zero-extended; `isr` / `osr`: count as after `mov` | 1 |
| 10 | `lih REG, K16` | same | REG[31:16] = K16, REG[15:0] kept; `isr` / `osr`: count as after `mov` (set to 0) | 1 |
| 11 | `call LABEL` | target = a | LR = address of the next instruction (wrap included; for an injected `call`, the PC); PC = target | 1 |
| 12 | `ret` | | PC = LR | 1 |
| 13 | `mov y, lr` (m[0] = 0), `mov lr, y` (m[0] = 1) | | Y = LR (8 bits, zero-extended), or LR = Y[7:0] | 1 |
| 14 | `add x\|y, S` | operands as `and` | D = D + S | 1 |
| 15 | `sub x\|y, S` | operands as `and` | D = D - S | 1 |

Assembler choices: `add`/`sub` with a constant 0-31 or with a register keep their P4 words (class 0); a
constant 32-65535 gives the class 1 word. `and`/`or`/`xor` take a register or a constant 0-65535.

### Rules of the memory instructions

- **Cost: exactly one tick more than a plain instruction, at any clock divider.** A delay `[N]` is added to
  that; the extra (empty) tick does not count the delay down.
- `st`/`stb`: the memory is written in the instruction's own tick (clock t). `ld`/`ldb`: the memory is read
  in clock t and the register is written at the end of clock t+1 (one clock later, whatever the divider).
  No lane instruction can see the difference, because the next tick is the empty one; the host and the
  core's `pget` can.
- In clock t the lane presents the data address to its memory instead of the next PC, which is why the
  next tick is empty. In the RTL the memory's output word in clock t+1 is the data word; a host read of
  INSTR in that clock returns it (the model returns the next instruction: **a known difference**).
  **A1:** a second case of the same kind. In a clock flagged `fetch_busy` (the clock after a host write of
  the lane's memory, which took the memory port from the lane's fetch), the RTL's INSTR read returns the memory's
  output register. That can be a stale word, for example the word of a store two clocks earlier. The lane
  itself holds in that clock and fetches again. The model returns the instruction at PC. The lockstep skips
  both cases and counts them.
- Bytes are little-endian in a word: byte address b is bits 8·(b mod 4)+7 : 8·(b mod 4) of word b div 4.
- A store into the running program is allowed, the word after the store included: the stored word is what
  the next fetch reads.
- If the host writes the lane's memory in the same clock (`pm_host`), the load or store waits (the lane
  shows "stalled") and runs at its next tick. No timeout applies. (In the RTL benches `pm_host` is tied
  to 0, so this path is untested there; the model tests it.)
- Background autopull refill: allowed in the instruction's tick unless r = `osr`; allowed in the empty tick,
  except in the clock in which a load's word is written (divider 1: the empty tick after `ld`/`ldb`).
- No class 1 instruction takes `timeout` or `at` (the assembler refuses them).
- `out exec` / `mov exec` inject 16 bits, so they cannot inject a class 1 word. The host's INSTR register
  takes all 32 bits; so does the core's `pio lane, rs` (**model only**).

### Assembler

- `[A]` is written `[K]`, `[x]`, `[y]`, `[x+K]`, `[y+K]`; K 0-255 for `ld`/`st`, 0-1023 for `ldb`/`stb`. K may
  be a label of the same program (the loader relocates it; in `ldb`/`stb` a label stands for the first byte
  of that word). A delay follows the address: `ld x, [y+3] [2]`.
- `li REG, LABEL` is relocated too. `.word V[, V...]` puts data words in the program image.

## 2. Lane registers (offsets in the lane's register block)

| Offset | Name | Fields | Status |
|---|---|---|---|
| 0x05 | ADDR | `[7:0]` PC (write: PC), `[15:8]` EPC, **`[23:16]` LR (read only)** | as V4 |
| 0x06 | INSTR | all 32 bits are taken (P4 took 29) | as V4 |
| 0x09 | STATUS | **`[13]` frozen (anchor, read only), `[14]` ev0, `[15]` ev1 (write 1 to clear; an edge in the same clock wins)** | as V4 |
| 0x1D | XCTRL2 | `[4:0]` resync pin, `[5]` rising edge, `[6]` falling edge, `[7]` anchor, `[8]` track; `[13:9]` ev0 pin, `[14]` rise, `[15]` fall; `[20:16]` ev1 pin, `[21]` rise, `[22]` fall | as V4 |
| 0x1D | XCTRL2, upper bits | `[23]` OUT_STICKY, `[24]` INLINE_OUT_EN, `[29:25]` OUT_EN_SEL, `[30]` TRACKX (experimental track rule) | **model only** |
| 0x1E | EVVEC | `[7:0]` vector, `[8]` ev0 takes the vector, `[9]` ev1 takes the vector | **A1: as chip A's RTL** (section 4) |

V4's lane has no read-back of configuration words (XCTRL2, EVVEC read as 0 in the model too).

Chip registers, all **model only**: `0x01C HOWN` (owner lane of crc `[1:0]`, edge `[3:2]`, slot `[5:4]`,
manrx `[7:6]`, match `[9:8]`); `PINCFG0` bit 3 of each uio pin's field = invert the output enable at the
pad; `0x100 + 256·lane + address`: host read of a lane's memory (the write exists in P4).

## 3. Event latches and conditions `ev0`, `ev1` (as V4)

Each latch watches one pin for a rising edge, a falling edge or both. The lane compares the pin's
synchronised level in this clock with its level in the clock before: **one sample a clock, at the rising
clock edge.** A pulse is caught if it covers a rising clock edge; a pulse of one full clock always does. (The
model's first version also used the half-clock sample; V4 does not, and the model now follows V4.)
A `jmp` or a completing `wait` that reads a latch as set clears it; an edge in that same clock sets it
again (set wins). Latency measured in the model, wire to pad: the pin write of the instruction after a
polling `jmp ev0` is on the pad 9 to 12 half clocks after the wire's edge.

**A1: re-pointing a watcher (REPORT5 F2; the driver rule).** The RTL keeps one previous sample per watcher
(resync, ev0, ev1). That sample comes from whatever pin the watcher selected in the clock before. A host
write of XCTRL2 in clock N changes the pin fields from clock N+1. In clock N+1 only, the watcher compares the
new pin's level with the old pin's previous level. If its edge enables are on, this gives a false edge or a
missed one. The rule below is ordinary programming practice, not a model feature, so the model was not
changed. **Never change a watched pin while that watcher's edge enables are on.** The driver function
`Kairos.repoint_watch(lane, value)` in `chip_a1/model/kairos/host.py` does five steps:
1. turn the edge enables off on the old pins and clear the latches (STATUS 0xC000);
2. write the new pins with the enables still off;
3. wait at least 2 clocks (`X2_SETTLE`);
4. clear the latches again;
5. write the full value, which arms the watchers.

An edge on a new pin before step 5 is not reported. A raw `set_xctrl2()` that changes a pin is allowed only
while that watcher's enables are off. The lockstep's PREWRITE guard is this rule.

## 4. Event vector (**A1: as chip A's RTL**; full rule in `chip_a1/SPEC_EVVEC.md`)

When an enabled event latch is set (`(ev0 & EVVEC[8]) | (ev1 & EVVEC[9])`), **the next time the lane would issue an
instruction** it abandons that instruction instead. The issue can be of a fetched word, a stalled instruction
issuing again, an injected word, a single step, or an instruction injected into a disabled lane. On abandoning:
- EPC gets the PC and PC gets the vector;
- no delay is loaded;
- the stalled state, the timeout count, a pending injected word, an IRQ wait and the breakpoint skip are cleared;
- **the enabled latches are cleared** (an edge in the same clock wins and gives a second vector at the next issue).

The instruction at the vector issues at the following tick. **No vector is taken during a delay, during the
empty tick of a load or store, in a `fetch_busy` clock, or on a lane with no tick** (frozen, or disabled with no
injected word). An event in any of these states is taken at the next issue. **A breakpoint wins:** the lane
halts and the vector waits until the lane resumes.

The abandoned instruction keeps three effects:
- its **side-set**;
- the **TX/RX stall flag**, if it would have stalled on its FIFO;
- **the TIMEOUT coincidence**: a T-armed stallable instruction advances its timeout count, and the TIMEOUT flag
  is set if the count reaches 0 (with TMO = 0, always).

It has no other effect.

Merged and lost events:
- several edges of one latch between issues give one vector;
- two enabled latches set together give one vector that clears both, so the cause is lost;
- an enabled latch cannot be polled;
- a latch set while its enable is off takes the vector as soon as the enable is turned on.

Assembler: `.evvec LABEL ev0|ev1|both`. (The model's first rule, used until chip A1, is kept in the original
`p5_model/ENCODING.md` section 4. It took the vector in any state and left the latch set until a read.)

## 5. Resynchronising divider

- **Track (bit 8), as V4:** every selected edge zeroes the divider (integer and fraction), so the next clock
  is a tick and the following ticks are one period apart. A tick that falls in the clock that sees the edge
  is followed by another in the next clock (two ticks in successive clocks; measured in 2 of 34 phases at
  divider 16).
- **Anchor (bit 7), as V4 except two points (section 7):** a PULL that loads the OSR freezes the lane: no
  divider ticks; single steps and an instruction injected into a stopped lane still run. The selected edge
  releases it on a divider restarted from zero, so the instruction after the pull runs in the clock after
  the one that sees the edge (start bit on the pad 7 or 8 half clocks after the wire's edge). A lane
  restart ends a freeze. Both bits may be set.
- **TRACKX (bit 30 with bit 8), model only, an experiment:** on a selected edge, tick in the next clock if
  the lane is stalled or less than half of the period remains; otherwise the next tick comes one whole
  period after the edge. Never two ticks within half a period.
- Assembler: `.resync pin=ui3 edge=rise|fall|both mode=anchor|track|both|trackx`.

## 6. The core (RV32E) additions: **model only, RTL to follow**

| Instruction | Encoding | Effect | Cost |
|---|---|---|---|
| `pget rd, lane, sel` | custom-0 (0x0B), funct3 0, I-type, imm[9:8] = lane, imm[4:0] = sel | rd = lane state, read one clock before the instruction executes (like a port) | 1 (+ blocked clocks for `fifo`) |
| `pput rs, lane, sel` | custom-0, funct3 1, rs in rs1, rd = 0 | lane state = rs, at the end of the executing clock | 1 (+ blocked clocks for `fifo`) |
| `pio lane, rs` | custom-1 (0x2B), funct3 0, word[8:7] = lane, rs in rs1 | the lane executes the 32-bit word in rs next, as after a host write to INSTR | 1 |
| `pio lane, K16` | custom-1, funct3 1, word[8:7] = lane, word[31:16] = K16 | the same with a 16-bit PIO word | 1 |

sel: 0 `x`, 1 `y`, 2 `isr`, 3 `osr`, 4 `cnt` (ISR count in bits 5:0, OSR count in 13:8), 5 `pc`, 6 `lr`,
7 `run` (the lane's enable bit), 8 `fifo` (`pget`: take a word from the lane's RX FIFO; `pput`: give one to
its TX FIFO; both sleep like RX0/TX0), 9 `status` (read only).
Port x22 read = `RX2` (lane 2's RX FIFO). There is no free write port for a TX2: `pput rs, 2, fifo`.
FLAGS bits 23:20 = lane 2 (RX has a word, TX has room, TX empty, RX full); FMASK takes the same bits.
The core is engine number NLANE (CTRL bit 3 with three lanes).

## 7. Where the model and V4 differ

**The model does not copy V4 (V4 looks wrong; details in REPORT.md):**
1. *Anchor release with a delay pending.* V4 keeps the pull's delay, so with the official `uart_tx`
   (`pull side 1 [7]`) the start bit would come 7 ticks after the wire's edge. The measured prototype N82
   (model and RTL, `lab/novelty_overnight/N82/SPEC.md` item 5) clears the delay at the release; the model
   does that. V4's bench used a pull without a delay, so it did not see the difference.
2. *Switching the anchor off while frozen.* In V4 the lane then stays frozen until a lane restart (or a
   track edge). N82 item 8 says a host write of ANCHOR = 0 disarms; the model does that.

**V4 has, the model does not model:**
- Storage in latches and the host-write hold contract: `bus_wdata` must keep its value for the clock after
  `bus_we`, so two host writes in successive clocks are not allowed. The real SPI bridge cannot produce
  them. The model's "fast" host timing (used by the unit tests) does; the model has no latches, so nothing
  breaks there, but those tests are not valid stimulus for the RTL.
- A future core instruction that writes lane *configuration* must keep the same contract. `pput` writes
  only lane state (X, Y, ISR, OSR, counts, PC, LR, run), which are flops.
- `pm_host` is modelled (section 1). The multiplexer between host and lane in front of the memory, and a
  host read of lane memory, are not in V4.

**Model only, RTL to follow:** (A1: EVVEC is now as built, section 4) OUT_STICKY and INLINE_OUT_EN (lowest priority: no
official program uses them); pad output-enable inversion; HOWN helper ownership and the shared helper
bank; `pget` / `pput` / `pio`; RX2 and the TX2 path; FLAGS bits 23:20; host read of lane memory; TRACKX;
the two conformance fixes below.

## 8. PIO conformance fixes (model only; off in the P4-exact configurations)

1. `mov pc` and `out pc` keep five bits when the lane runs with a 5-bit PC (XCTRL.PC5: a 32-word program
   on a page boundary): the page is kept, as on real PIO.
2. A non-blocking PUSH to a full RX FIFO sets the lane's RXSTALL flag in FDEBUG.
Autopull timing is unchanged.
