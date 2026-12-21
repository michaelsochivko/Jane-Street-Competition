<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

A reprogrammable protocol engine with three programmable engines that share the pins:

- **Two lanes.** A lane is a state machine in the style of the Raspberry Pi PIO: the same 16-bit
  instructions, registers, FIFOs, side-set and delays. Six of Raspberry Pi's official PIO example
  programs run unmodified in the chip tests. Each lane has a 256-instruction program store (an IHP
  SRAM macro), NRZI and bit-stuffing coders, a Manchester transmitter, half-cycle dividers and
  timeouts that branch. Lane 0 also has a CRC unit (any width up to 32 bits), a Manchester decoder,
  an edge time-stamp unit, a timed-write slot that lands a pin change on an exact half clock, and a
  masked match unit. Lanes place and sample edges; one instruction runs per tick.
- **One RV32E core** with 2 KB of memory (an IHP SRAM macro) for program and data. Every
  instruction has a fixed cost in clocks; there are no caches and no interrupts. Its registers
  x16 to x31 are I/O ports: pins, a 1/16-clock deadline timer, a pin-change time stamp, and the
  lanes' FIFOs. So one instruction can take a word from a lane, and the core can decide and reply
  within about 12 to 16 clocks. It checks addresses, computes checksums and stores packets while
  the external host is idle.
- **Glue.** All engines write one shared output word with a fixed priority. Open drain and
  inversion are applied after the merge. Two 4-input logic cells, 8 virtual pins and 8 IRQ flags
  connect the engines. The host can read and write the core's memory while the core runs, without
  changing the core's timing (this is proved formally).

The architecture, the instruction sets and the programming guide are in `docs/ARCHITECTURE.md`.
The design, verification and results are in `docs/WRITEUP.md`.

## How to test

The host (the RP2350 on the demo board) loads programs over SPI mode 0, most significant bit
first: CS_N on `ui[0]`, SCK on `ui[1]`, MOSI on `ui[2]`, MISO on `uo[3]`. Writes work at up to
clk/4 and reads at up to clk/8.

- Write: `0x02`, word address (2 bytes), then 32-bit words, MSB first.
- Read: `0x03`, word address, one dummy byte, then the words.
- Add `0x10` to the command to keep the address fixed (FIFO bursts).
- Register 0 reads `0x4B414952`; register 0x00C (VERSION) reads `0x00040000`.
- While CS_N is high, `uo[3]` is an interrupt line (IRQ flags enabled in register 0x007).

Programs are assembled on a computer with the tools in `sw/` (a pioasm-compatible lane assembler
with extensions, an RV32E assembler, a cycle-exact model and a host driver).
`sw/examples/ex8_host_writes.py` records the register writes for a set-up and prints the SPI
transfers to send.

A first test that needs no external hardware: load `sw/examples/ex3_square.s` into the core
(core memory starts at register 0x400), set bit 2 of CTRL (register 0x001) to start the core, and
`uo[0]` toggles every 25 clocks: a 1 MHz square wave at a 50 MHz clock.

The clock is signed off at 50 MHz. Most simulations ran at 60 MHz.

## External hardware

None for the first test. For protocols, connect the device to the pins a program uses. Engine pin
numbers: 0 to 7 are `uio[0..7]`, 8 to 15 are `uo[0..7]`, 16 to 23 are `ui[0..7]`. Pins 16, 17, 18
and 11 belong to the host link. Open-drain mode on the `uio` pins suits I2C and 1-Wire with
external pull-ups. USB low speed needs series resistors and the usual pull-up on D−; 10BASE-T needs
an isolation transformer and line driver. Nothing has been tested on hardware yet.
