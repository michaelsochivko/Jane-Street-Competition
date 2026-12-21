# pipes.s - the core as a memory pump for the lanes ("soft DMA" with flow control).
#
#   TX stream: words the host has put in a ring in the core's memory go to the TX FIFO of lane
#              TXL as fast as the lane takes them.
#   RX stream: every word lane RXL pushes into its RX FIFO is stored in a second ring.
# The external host is not in the data path: it writes and reads the rings whenever it likes.
#
# Memory (byte addresses; all constants can be overridden when assembling):
#   CTLB + 0   TXWR  words the host has written into the TX ring so far   (host writes)
#   CTLB + 4   TXRD  words the core has given to the lane so far          (core writes)
#   CTLB + 8   RXWR  words the core has stored in the RX ring so far      (core writes)
#   TXRING, TXSIZE   TX ring: address and size in bytes (size a power of two, at most 0x800)
#   RXRING, RXSIZE   RX ring
# Word n of a stream is at ring address + (4 n mod size).
#   TXB = 1 makes the TX ring a ring of BYTES (byte n at ring address + (n mod size)); the lane gets
#           the byte shifted left by TXSH (0 for uart_tx, 24 for lanes that shift out from bit 31)
#   RXB = 1 does the same for the RX ring: bits RXSH+7..RXSH of each word are stored as one byte
#   With TXB or RXB the counters count bytes. A byte ring holds four times as much and costs the
#   host a quarter of the transfers.
# Host protocol: write the new words into the TX ring (never more than TXSIZE/4 - (TXWR - TXRD)),
# (TXB: TXSIZE - ...), then TXWR, then set IRQ flag 6. To start afresh: stop the core, write 0 to the three counters,
# start the core.
# Cost per word: 16 clocks (RX), 18 clocks (TX), one more with a shift; the core sleeps when no lane needs it.
.equ TXL,    1
.equ RXL,    0
.equ CTLB,   0x100
.equ TXRING, 0x200
.equ TXSIZE, 0x200
.equ RXRING, 0x400
.equ RXSIZE, 0x400
.equ TXB,    0
.equ TXSH,   0
.equ RXB,    0
.equ RXSH,   0
.equ TXWR,   CTLB
.equ TXRD,   CTLB + 4
.equ RXWR,   CTLB + 8
# registers: s0 = FLAGS bit "RX FIFO of lane RXL has a word", s1 = "TX FIFO of lane TXL has room",
#            gp = FLAGS bit of IRQ 6; a2 = TXRD, a4 = TXWR, a3 = RXWR
        li      s0, 1 << (4 * RXL)
        li      s1, 2 << (4 * TXL)
        lui     gp, 4                   # 0x4000 = IRQ flag 6 in FLAGS, and "clear IRQ 6" in CTL
        lw      a4, TXWR(zero)
        lw      a2, TXRD(zero)
        lw      a3, RXWR(zero)
setm:   or      t0, s0, gp              # what ends the wait: a received word, a note from the host,
        beq     a2, a4, 1f
        or      t0, t0, s1              # and room in the TX FIFO while there is something to send
1:      mv      FMASK, t0
loop:   mv      WAITCHG, zero           # sleep
        mv      t1, FLAGS
        and     t0, t1, s0
        beqz    t0, tx
.if RXL == 0
        mv      t2, RX0                 # take the word
.else
        mv      t2, RX1
.endif
.if RXB == 1
  .if RXSH > 0
        srli    t2, t2, RXSH
  .endif
        andi    t0, a3, RXSIZE - 1
        sb      t2, RXRING(t0)
.else
        slli    t0, a3, 2
        andi    t0, t0, RXSIZE - 4
        sw      t2, RXRING(t0)
.endif
        addi    a3, a3, 1
        sw      a3, RXWR(zero)
        j       loop
tx:     and     t0, t1, gp
        beqz    t0, 2f
        mv      CTL, gp                 # the host has written more: clear the flag, then read TXWR
        lw      a4, TXWR(zero)
        j       setm
2:      beq     a2, a4, loop
        and     t0, t1, s1
        beqz    t0, loop
.if TXB == 1
        andi    t0, a2, TXSIZE - 1
        lbu     t2, TXRING(t0)
  .if TXSH > 0
        slli    t2, t2, TXSH
  .endif
.else
        slli    t0, a2, 2
        andi    t0, t0, TXSIZE - 4
        lw      t2, TXRING(t0)
.endif
.if TXL == 0
        mv      TX0, t2                 # give the word to the lane
.else
        mv      TX1, t2
.endif
        addi    a2, a2, 1
        sw      a2, TXRD(zero)
        bne     a2, a4, loop
        j       setm                    # nothing left to send
