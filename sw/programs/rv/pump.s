# pump.s - the core as an on-chip host for two lanes: it feeds NTX words from its memory to the
# TX FIFO of lane TXL and stores NRX words from the RX FIFO of lane RXL into its memory, both at
# once and without the external host. When all NRX words are in, it sets IRQ flag 7 (the host's
# interrupt line, if enabled) and halts.
#
# Constants: TXL, RXL = lane numbers (0 or 1); NTX, NRX = word counts; TXBUF, RXBUF = byte
# addresses of the two buffers (the host writes TXBUF before the start and reads RXBUF after).
# Cost: the core sleeps in WAITCHG until a lane needs it; one word costs 9 to 12 clocks.
.equ TXL,   1
.equ RXL,   0
.equ NTX,   8
.equ NRX,   8
.equ TXBUF, 0x700
.equ RXBUF, 0x780
.equ F_RXV, 1 << (4 * RXL)              # FLAGS: RX FIFO of lane RXL has a word
.equ F_TXR, 2 << (4 * TXL)              # FLAGS: TX FIFO of lane TXL has room
        li      a2, TXBUF
        li      a3, RXBUF
        li      a4, NTX
        li      a5, NRX
        li      s0, F_RXV
        li      s1, F_TXR
        or      t0, s0, s1
        mv      FMASK, t0               # either flag ends the wait below
loop:   mv      WAITCHG, zero           # sleep until a lane needs something
        and     t1, FLAGS, s0
        beqz    t1, send
.if RXL == 0
        mv      t2, RX0                 # take the word (one clock)
.else
        mv      t2, RX1
.endif
        sw      t2, 0(a3)
        addi    a3, a3, 4
        addi    a5, a5, -1
        beqz    a5, done
send:   beqz    a4, loop
        and     t1, FLAGS, s1
        beqz    t1, loop
        lw      t2, 0(a2)
.if TXL == 0
        mv      TX0, t2                 # give the word to the lane (one clock)
.else
        mv      TX1, t2
.endif
        addi    a2, a2, 4
        addi    a4, a4, -1
        bnez    a4, loop
        mv      FMASK, s0               # nothing left to send: only received words wake the core
        j       loop
done:   li      CTL, 0x80               # IRQ flag 7: finished
        ebreak
