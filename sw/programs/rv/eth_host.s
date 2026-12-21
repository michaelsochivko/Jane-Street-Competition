# eth_host.s - the core as the on-chip host of a 10BASE-T station made of two lanes.
#
#   lane 0 runs eth_rx_fcs (programs/p1.pio): Manchester decoder, delimiter search, CRC-32 check
#          in hardware. It pushes the frame in 32-bit words, then a partial word, the number of
#          bits and its verdict (all ones = FCS right), and sets IRQ flag 1.
#   lane 1 runs eth_tx (programs/kairos.pio): it sends "bit count - 1" bits from its TX FIFO with
#          the Manchester coder and times every edge.
#   the core (this program)
#     receive:  stores the words in memory, and at the end of a frame works out the status:
#               bit 0 = FCS right and a whole number of bytes, bit 1 = the destination address is
#               MYMAC. It then sets IRQ flag 2 for the host (RXBITS, RXSTAT, RXCOUNT are valid and
#               the frame is at RXPTR).
#     transmit: on IRQ flag 4 (set by the host, or by the core itself for an automatic reply) it
#               computes the CRC-32 of the TXLEN bytes at TXPTR, appends it, and feeds lane 1 with
#               the bit count, the preamble, the start delimiter, the frame and the FCS. IRQ flag 4
#               is cleared when the last word has been handed over.
#     reply:    with AUTOREPLY = 1 a good frame addressed to MYMAC is sent back to its sender
#               (addresses swapped, new FCS) without any help from the host. The reply is built
#               in the receive buffer, so the host sees the frame with the addresses swapped.
# The receiver is served all the time, also while a CRC is computed or a frame is fed, so the
# station is full duplex.
#
# Memory (byte addresses): control block at CB
#   CB + 0   MYMAC    6 bytes (the host writes them)
#   CB + 8   TXLEN    bytes to send, without the FCS         CB + 12  TXPTR  where they are (word aligned)
#   CB + 16  RXBITS   bits of the last frame, FCS included   CB + 20  RXSTAT its status
#   CB + 24  RXCOUNT  frames received so far                 CB + 28  RXPTR  receive buffer (word aligned;
#                                                                     the host writes it before the start)
# A received frame may use the memory from RXPTR up to CB; longer ones are cut.
# Cost: receive 9 clocks per word; transmit feed 13 clocks per word; CRC-32 about 80 clocks per byte.
.equ AUTOREPLY, 0
.equ CB,      0x7C0
.equ MYMAC,   CB
.equ TXLEN,   CB + 8
.equ TXPTR,   CB + 12
.equ RXBITS,  CB + 16
.equ RXSTAT,  CB + 20
.equ RXCOUNT, CB + 24
.equ RXPTR,   CB + 28
# FLAGS bits: 0 = lane 0 RX has a word, 5 = lane 1 TX has room, 9 = IRQ 1, 12 = IRQ 4
# registers: s0 receive pointer, sp its limit, s1 transmit pointer, a4 words still to feed,
#            gp = 0x1000 (IRQ 4), tp = FMASK while idle
        lw      s0, RXPTR(zero)
        li      sp, CB
        li      a4, 0
        lui     gp, 1
        addi    tp, gp, 0x201           # wake on: received word, end of frame, transmit request
idle:   mv      FMASK, tp
main:   mv      WAITCHG, zero           # sleep until a lane or the host needs something
        mv      t1, FLAGS
        andi    t0, t1, 1
        beqz    t0, 1f
        mv      t2, RX0                 # a received word
        bgeu    s0, sp, main            # (buffer full: dropped)
        sw      t2, 0(s0)
        addi    s0, s0, 4
        j       main
1:      andi    t0, t1, 0x200
        bnez    t0, rxdone
        beqz    a4, 2f
        andi    t0, t1, 0x20            # feeding: room in lane 1's FIFO?
        beqz    t0, main
        lw      t2, 0(s1)
        mv      TX1, t2
        addi    s1, s1, 4
        addi    a4, a4, -1
        bnez    a4, main
        mv      CTL, gp                 # the whole frame is handed over: clear IRQ 4
        j       idle
2:      and     t0, t1, gp
        beqz    t0, main

# ---- transmit request: FCS, then start feeding ------------------------------------------------
        lw      a1, TXLEN(zero)
        lw      s1, TXPTR(zero)
        mv      a0, s1
        add     a1, a0, a1              # end of the frame
        li      a2, -1                  # CRC-32, reflected form
        li      a3, 0xEDB88320
crc:    andi    t0, FLAGS, 1            # keep the receiver served meanwhile
        beqz    t0, 3f
        mv      t2, RX0
        bgeu    s0, sp, 3f
        sw      t2, 0(s0)
        addi    s0, s0, 4
3:      lbu     t0, 0(a0)
        xor     a2, a2, t0
        li      t1, 8
4:      andi    t0, a2, 1
        sub     t0, zero, t0
        srli    a2, a2, 1
        and     t0, t0, a3
        xor     a2, a2, t0
        addi    t1, t1, -1
        bnez    t1, 4b
        addi    a0, a0, 1
        bne     a0, a1, crc
        not     a2, a2                  # the FCS, least significant byte first
        sb      a2, 0(a1)
        srli    a2, a2, 8
        sb      a2, 1(a1)
        srli    a2, a2, 8
        sb      a2, 2(a1)
        srli    a2, a2, 8
        sb      a2, 3(a1)
        lw      a1, TXLEN(zero)
        addi    a1, a1, 4               # bytes with the FCS
        slli    t0, a1, 3
        addi    t0, t0, 63              # bits to send - 1: 64 of preamble and delimiter + 8 per byte
        mv      TX1, t0
        li      t0, 0x55555555          # preamble
        mv      TX1, t0
        lui     t1, 0x80000
        add     t0, t0, t1              # ... and the delimiter 0xD5 as its last byte
        mv      TX1, t0
        addi    a4, a1, 3
        srli    a4, a4, 2               # words to feed
        li      t0, 0x221               # wake on: received word, end of frame, room in lane 1's FIFO
        mv      FMASK, t0
        j       main

# ---- end of a received frame --------------------------------------------------------------------
rxdone: li      CTL, 0x200              # clear IRQ 1
        lw      t0, RXPTR(zero)
        lw      t2, -4(s0)              # the lane's verdict
        lw      a0, -8(s0)              # the number of bits
        sw      a0, RXBITS(zero)
        addi    t2, t2, 1
        seqz    t2, t2
        andi    a1, a0, 7
        seqz    a1, a1
        and     t2, t2, a1              # bit 0: FCS right, whole bytes
        lw      a1, 0(t0)               # destination address = MYMAC?
        lw      a2, MYMAC(zero)
        xor     a1, a1, a2
        lhu     a2, 4(t0)
        lhu     a3, MYMAC + 4(zero)
        xor     a2, a2, a3
        or      a1, a1, a2
        seqz    a1, a1
        slli    a1, a1, 1
        or      t2, t2, a1              # bit 1: for this station
        sw      t2, RXSTAT(zero)
        lw      a1, RXCOUNT(zero)
        addi    a1, a1, 1
        sw      a1, RXCOUNT(zero)
        mv      s0, t0                  # the next frame starts at RXPTR again
        li      CTL, 4                  # IRQ 2: a frame is ready for the host
.if AUTOREPLY == 1
        addi    t2, t2, -3
        bnez    t2, main                # not good, or not for us
        bnez    a4, main                # the transmitter is busy
        lw      a1, 0(t0)               # swap destination and source address in place
        lw      a2, 4(t0)
        lw      a3, 8(t0)
        srli    t1, a2, 16
        slli    t2, a3, 16
        or      t1, t1, t2
        sw      t1, 0(t0)
        srli    t1, a3, 16
        slli    t2, a1, 16
        or      t1, t1, t2
        sw      t1, 4(t0)
        srli    t1, a1, 16
        slli    t2, a2, 16
        or      t1, t1, t2
        sw      t1, 8(t0)
        srli    a0, a0, 3
        addi    a0, a0, -4              # its length without the FCS
        sw      a0, TXLEN(zero)
        sw      t0, TXPTR(zero)
        li      CTL, 0x10               # ask ourselves to send it: IRQ 4
.endif
        j       main
