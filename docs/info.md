<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

Kairos is a reprogrammable protocol engine. This version (P5, chip A1) has three programmable
engines that share the pins:

- **Two lanes.** A lane is a state machine in the style of the Raspberry Pi PIO: the same 16-bit
  instructions, registers, FIFOs, side-set and delays, so official PIO example programs run
  unmodified (the tests run Raspberry Pi's squarewave, UART, SPI and I2C programs). Each lane has
  a 256 x 32-bit memory (an IHP SRAM macro) that holds its program and data: a lane can load and
  store bytes in its own memory, so it can act as a register device on its own. Each lane also has
  NRZI, bit-stuffing and Manchester-transmit coders, timeouts that branch, half-cycle dividers and
  two event latches that watch a pin edge and can redirect the lane to an event vector (EVVEC),
  for example to abort a transfer when chip select rises. Lane 0 adds a CRC unit (any width up to
  32 bits), a Manchester decoder, edge time stamps, a timed-write slot and a masked match unit.
- **One RV32E core** with 2 KB of memory (an IHP SRAM macro). Every instruction has a fixed cost
  in clocks; there are no caches and no interrupts. Its registers x16 to x31 are I/O ports (pins,
  a deadline timer, a pin-change time stamp and the lanes' FIFOs).
- **Glue.** All engines write one shared output word with a fixed priority; open drain and
  inversion are applied after the merge. Two registered 4-input logic cells, virtual pins and IRQ
  flags connect the engines.

The lane instruction word and the event vector are described in `docs/ENCODING_A1.md` and
`docs/SPEC_EVVEC.md`.

## How to test

The host (the RP2350 on the demo board) loads programs over SPI mode 0, most significant bit
first: CS_N on `ui[0]`, SCK on `ui[1]`, MOSI on `ui[2]`, MISO on `uo[3]`. Writes work at up to
clk/4 and reads at up to clk/8.

- Write: `0x02`, word address (2 bytes), then 32-bit words, MSB first.
- Read: `0x03`, word address, one dummy byte, then the words.
- Add `0x10` to the command to keep the address fixed (FIFO bursts).
- Register 0 reads `0x4B414952` ("KAIR").
- While CS_N is high, `uo[3]` is an interrupt line.

Programs are assembled on a computer with the tools in `sw/` (a pioasm-compatible lane assembler
with extensions, an RV32E assembler, a cycle-exact model and a host driver; set
`KAIROS_CONFIG=p5two` for this two-lane chip). The chip tests in `test/` show complete set-ups.

A first test that needs no external hardware: load `sw/examples/ex3_square.s` into the core,
start it, and `uo[0]` toggles as a square wave.

The clock is signed off at 50 MHz. Most simulations run at 60 MHz.

## External hardware

None for the first test. For protocols, connect the device to the pins a program uses. Engine pin
numbers: 0 to 7 are `uio[0..7]`, 8 to 15 are `uo[0..7]`, 16 to 23 are `ui[0..7]`. Pins 16, 17, 18
and 11 belong to the host link. Open-drain mode on the `uio` pins suits I2C and 1-Wire with
external pull-ups. A CAN bus needs a transceiver. Nothing has been tested on hardware yet.
