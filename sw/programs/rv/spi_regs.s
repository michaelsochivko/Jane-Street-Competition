# spi_regs.s - the core turns lane 0 (program spi_dev in programs/p4.pio) into an SPI sensor with
# 128 one-byte registers. The outside SPI controller sends a command byte {read, address[6:0]};
#   read:  the registers from that address on come back in the bytes that follow, the first one in
#          the byte right after the command (no dummy byte);
#   write: the bytes that follow are stored in the registers from that address on.
# The address counts up and wraps from 127 to 0. Nothing in this path needs the external host: it
# only reads and writes the register file in the core's memory, at any time.
#
# Memory: REGS (128 bytes) the registers; WRCNT counts the bytes written by the SPI controller.
# IRQ flag 2 is set for the host after every transaction that wrote something.
# Reaction: a reply must be in the lane's TX FIFO half an SCK period after the last rising edge of
# the byte it answers; the core needs 16 clocks for that (measured, see the guide).
.equ REGS,  0x700
.equ WRCNT, 0x6FC
# FLAGS bits: 0 = lane 0 has a received byte, 13 = IRQ flag 5 (the lane: "transaction over")
        li      t0, 0x2001
        mv      FMASK, t0               # these two end every wait below
over:   li      CTL, 0x2000             # clear IRQ flag 5
cmd:    mv      WAITCHG, zero           # sleep until a byte arrives (or a transaction ends)
        andi    t0, FLAGS, 1
        beqz    t0, over
        mv      a0, RX0                 # the command byte
        andi    a1, a0, 0x7F            # register address
        andi    a0, a0, 0x80
        beqz    a0, wr

rd:     lbu     t2, REGS(a1)
        slli    TX0, t2, 24             # the lane takes the reply from bits 31:24
        addi    a1, a1, 1
        andi    a1, a1, 0x7F
        mv      WAITCHG, zero           # one more reply for every byte the controller clocks
        andi    t0, FLAGS, 1
        beqz    t0, over
        mv      zero, RX0               # (its value does not matter)
        j       rd

wr:     li      a2, 0                   # bytes written in this transaction
1:      mv      WAITCHG, zero
        andi    t0, FLAGS, 1
        beqz    t0, 2f
        mv      t2, RX0
        sb      t2, REGS(a1)
        addi    a1, a1, 1
        andi    a1, a1, 0x7F
        addi    a2, a2, 1
        j       1b
2:      beqz    a2, over
        lw      t2, WRCNT(zero)
        add     t2, t2, a2
        sw      t2, WRCNT(zero)
        li      CTL, 4                  # IRQ flag 2: the host may look
        j       over
