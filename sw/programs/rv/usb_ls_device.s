# usb_ls_device.s - USB low-speed device (1.5 Mbit/s), all bit work in software.
#
# Receives packets (NRZI decoding and clock recovery from the edges, bit unstuffing, CRC16 on the
# fly), answers a SETUP or OUT token for its address plus a good 8-byte DATA0/DATA1 with ACK, and
# answers an IN token with DATA1 (8 bytes from the host FIFO, CRC16 made here) or NAK when the host
# has given nothing. A token with a wrong address, endpoint or CRC5, or a data packet with a wrong
# CRC16 or length, gets no answer.
#
#   ADDR, EP   device address and endpoint
#   T          bit time in 1/16 clock units (60 MHz: 640, 50 MHz: 533)
#   D+ is uio[0], D- is uio[1] (fixed: the program uses PIN bits 1:0 and OUT bits 1:0).
#
# Host protocol (through the core's memory, which the host reads and writes while this runs)
#   host -> core: the 8 bytes for the next IN token at INBUF, then 1 in INRDY (one burst write).
#                 The core clears INRDY when it sends them. With INRDY = 0 an IN token gets NAK.
#   core -> host: the 8 bytes of every accepted DATA packet go to OUTRING + 8 * (OUTCNT mod 4)
#                 after the ACK, then OUTCNT is incremented.
#
# This is the P3 program lab/p3_rv32e/sw/programs/usb_ls_device.s with the host FIFO replaced by
# the memory mailbox and the P4 names of the output-enable bits (bits 17:16 of SET/CLR).
#
# How a bit is received: the core sleeps in WAITCHGT until D+/D- change or until 1.5 bit times
# have passed since the last edge (then every further bit time). An edge is a 0, a time-out is
# a 1. Every edge restarts the 1.5-bit timer from the edge's time stamp (EVT), so the receiver
# follows the host's clock even when the program looks at the edge a few clocks late.
.equ ADDR, 5
.equ EP,   0
.equ T,    640

.equ X15,    T * 3 / 2               # from an edge (its time stamp EVT) to "no edge for 1.5 bit times"
.equ RXEND,  0x7E0                   # receive buffer: PID at RXEND-29, payload from RXEND-28 (word aligned)
.equ PIDAT,  RXEND - 29
.equ PAYLD,  RXEND - 28
.equ INBUF,  0x7E0                   # 8 bytes
.equ INRDY,  0x7E8
.equ OUTCNT, 0x7EC
.equ OUTRING, 0x7A0                  # 4 x 8 bytes
.equ J, 2
.equ K, 1

# registers while receiving
#   s0  line state (PIN bits 1:0)    s1  T            tp  the 16 token bits we answer (with CRC5)
#   a0  byte being collected (bits enter at bit 31, marker reaches bit 0 after 8 bits)
#   a1  number of 1s in a row        a2  CRC16, in bits 31:16    a3  polynomial 0x8005 << 16
#   a4  buffer index, counts up to 0 a5  0x80000000   gp  6      sp  1 after a token for us

# ---- start: work out the token bits for (ADDR, EP), CRC5 included --------------------------------
        li      t0, ADDR | (EP << 7)    # the 11 token bits, first bit on the wire = bit 0
        mv      tp, t0
        li      t1, 0x1F                # CRC5 register
        li      t2, 11
1:      srli    a0, t1, 4
        xor     a0, a0, t0              # feedback = top bit of the register xor the data bit
        andi    a0, a0, 1
        slli    t1, t1, 1
        andi    t1, t1, 0x1F
        beqz    a0, 2f
        xori    t1, t1, 0x05
2:      srli    t0, t0, 1
        addi    t2, t2, -1
        bnez    t2, 1b
        xori    t1, t1, 0x1F            # the complement is sent, highest bit first
        li      t2, 5
3:      srli    a0, t1, 4               # move the 5 bits to token bits 11..15, reversed
        andi    a0, a0, 1
        sub     a1, zero, t2            # 5 - t2 = position
        addi    a1, a1, 16
        sll     a0, a0, a1
        or      tp, tp, a0
        slli    t1, t1, 1
        addi    t2, t2, -1
        bnez    t2, 3b
        li      t0, 3
        mv      EVMASK, t0              # wake on D+ or D-
        li      s1, T
        li      sp, 0
        sw      zero, OUTCNT(zero)
        sw      zero, INRDY(zero)

# ---- idle: wait for the first K of a packet -------------------------------------------------------
idle:   lui     a3, 0x80050             # constants of the receiver (the transmitter reuses the registers)
        lui     a5, 0x80000
        li      gp, 6
idle1:  li      s0, J
        mv      WAITCHG, s0             # sleep until the bus is not J
        nop                             # let both lines settle
        andi    t1, PIN, 3
        li      t0, K
        bne     t1, t0, idle1           # SE0 (keep-alive) or a glitch
        mv      s0, t1
        addi    DLSET, EVT, X15 
sync:   mv      WAITCHGT, s0
        andi    t1, PIN, 3
        beq     t1, s0, sync1           # no edge for 1.5 bits: the 1 that ends SYNC
        andi    t1, PIN, 3              # an edge; read the lines again, settled
        beq     t1, s0, sync
        mv      s0, t1
        addi    DLSET, EVT, X15 
        bnez    s0, sync
        j       idle1                   # SE0 inside SYNC: not a packet
sync1:  add     DLSET, DL, s1
        li      a1, 1                   # the 1 of SYNC counts for bit stuffing
        li      a0, 0x100
# ---- the 8 PID bits (no CRC) ----------------------------------------------------------------------
pid:    mv      WAITCHGT, s0
        andi    t1, PIN, 3
        beq     t1, s0, pid1
        andi    t1, PIN, 3
        beq     t1, s0, pid
        mv      s0, t1
        addi    DLSET, EVT, X15 
        beqz    s0, idle1               # end of packet before the PID is complete
        li      a1, 0
        srli    a0, a0, 1
        j       pid2
pid1:   add     DLSET, DL, s1
        addi    a1, a1, 1
        srli    a0, a0, 1
        or      a0, a0, a5
pid2:   andi    t0, a0, 1
        beqz    t0, pid
        srli    t0, a0, 24
        sb      t0, PIDAT(zero)
        lui     a2, 0xFFFF0             # CRC16 starts at all ones
        li      a4, -28
        li      a0, 0x100
# ---- data bits: unstuff, collect bytes, CRC16 -----------------------------------------------------
bit:    mv      WAITCHGT, s0
        andi    t1, PIN, 3
        beq     t1, s0, one             # time-out: a 1
        andi    t1, PIN, 3              # an edge: a 0. Read the lines again, settled
        beq     t1, s0, bit             # (a glitch)
        mv      s0, t1
        addi    DLSET, EVT, X15         # restart the 1.5-bit timer from this edge
        beqz    s0, eop                 # both lines low: end of packet
        beq     a1, gp, stuffed         # a 0 after six 1s is a stuff bit
        li      a1, 0
        srli    a0, a0, 1
        srai    t0, a2, 31              # CRC16 step for a 0
        slli    a2, a2, 1
        and     t0, t0, a3
        xor     a2, a2, t0
        andi    t0, a0, 1
        beqz    t0, bit
        srli    t0, a0, 24              # eight bits collected (same code as at `byte`)
        sb      t0, RXEND(a4)
        li      a0, 0x100
        addi    a4, a4, 1
        bltz    a4, bit
        j       idle1
stuffed:
        li      a1, 0
        j       bit
one:    add     DLSET, DL, s1           # next look one bit time later
        beq     a1, gp, idle1           # a seventh 1: stuffing error, drop the packet
        addi    a1, a1, 1
        srli    a0, a0, 1
        or      a0, a0, a5
        xor     a2, a2, a5              # CRC16 step for a 1
        srai    t0, a2, 31
        slli    a2, a2, 1
        and     t0, t0, a3
        xor     a2, a2, t0
        andi    t0, a0, 1
        beqz    t0, bit
byte:   srli    t0, a0, 24              # eight bits collected
        sb      t0, RXEND(a4)
        li      a0, 0x100
        addi    a4, a4, 1
        bltz    a4, bit
        j       idle1                   # longer than the buffer: drop

# ---- end of packet: decide ------------------------------------------------------------------------
# DL is now 1.5 bit times after the start of SE0. Move it to 4.5 bit times: the reply's first K
# then comes 5.5 bit times after the start of SE0, i.e. about 3.5 bit times after the host's SE0 ends.
eop:    slli    t0, s1, 1
        add     t0, t0, s1
        add     DLSET, DL, t0
        li      t1, 0x100
        bne     a0, t1, drop            # not a whole number of bytes
        lbu     t0, PIDAT(zero)
        li      t1, 0xC3
        beq     t0, t1, data            # DATA0
        li      t1, 0x4B
        beq     t0, t1, data            # DATA1
        li      t1, -26
        bne     a4, t1, drop            # a token has exactly two bytes after the PID
        lhu     t2, PAYLD(zero)
        bne     t2, tp, drop            # other address or endpoint, or a bad CRC5
        li      t1, 0x69
        beq     t0, t1, in_tok          # IN
        li      t1, 0x2D
        beq     t0, t1, out_tok         # SETUP
        li      t1, 0xE1
        beq     t0, t1, out_tok         # OUT
drop:   li      sp, 0
        j       idle1
out_tok:
        li      sp, 1                   # the next data packet is for us
        j       idle1

data:   beqz    sp, idle1               # no token for us before it
        li      sp, 0
        li      t1, -18
        bne     a4, t1, idle1           # 8 bytes and the CRC16
        lui     t1, 0x800D0
        bne     a2, t1, idle1           # CRC16 residual
        li      a0, 0xD280              # SYNC, ACK
        jal     ra, tx_begin
        jal     ra, tx_end
        lw      t0, OUTCNT(zero)        # hand the 8 bytes to the host
        andi    t1, t0, 3
        slli    t1, t1, 3
        lw      t2, PAYLD(zero)
        sw      t2, OUTRING(t1)
        lw      t2, PAYLD + 4(zero)
        sw      t2, OUTRING + 4(t1)
        addi    t0, t0, 1
        sw      t0, OUTCNT(zero)
        j       idle

in_tok: li      sp, 0
        lw      t0, INRDY(zero)
        bnez    t0, in_data
        li      a0, 0x5A80              # SYNC, NAK: the host has given us nothing to send
        jal     ra, tx_begin
        jal     ra, tx_end
        j       idle
in_data:
        sw      zero, INRDY(zero)       # the 8 bytes at INBUF are used once
        li      a0, 0x4B80              # SYNC, DATA1
        jal     ra, tx_begin
        li      a2, -1
        srli    a2, a2, 16              # CRC16 = 0xFFFF
        lw      a0, INBUF(zero)
        li      a1, 32
        jal     ra, send
        lw      a0, INBUF + 4(zero)
        li      a1, 32
        jal     ra, send
        xori    a0, a2, -1              # the complemented CRC16, low bit first
        li      a1, 16
        jal     ra, send
        jal     ra, tx_end
        j       idle

# ---- transmitter ----------------------------------------------------------------------------------
# registers: a0 bits (low bit first), a1 count, a2 CRC16 (reflected), a3 = 3 (both lines),
#            s0 = 3 << 16 (their output enables), a5 1s in a row, gp 0xA001, t2 = 6
tx_begin:                               # a0 = SYNC and PID (16 bits)
        li      a3, 3
        lui     s0, 0x30
        li      gp, 0xA001
        li      t2, 6
        li      a5, 0
        mv      CLR, a3
        li      t0, J
        mv      SET, t0                 # OUT = J
tx_slot:
        mv      DL, DL                  # wait for the reply slot
        mv      SET, s0                 # drive J for one bit time, then the first K of SYNC
        li      a1, 16
send:   andi    t0, a0, 1               # next bit
        srli    a0, a0, 1
        xor     t1, a2, t0              # CRC16 step (reflected form)
        andi    t1, t1, 1
        sub     t1, zero, t1
        and     t1, t1, gp
        srli    a2, a2, 1
        xor     a2, a2, t1
        beqz    t0, send0
        addi    a5, a5, 1               # a 1: no change on the lines
        add     DL, DL, s1
        bne     a5, t2, send2
        add     DL, DL, s1              # six 1s: a stuff bit follows (a 0: toggle)
        mv      TGL, a3
        li      a5, 0
        j       send2
send0:  li      a5, 0
        add     DL, DL, s1
        mv      TGL, a3                 # a 0: toggle both lines exactly on the bit boundary
send2:  addi    a1, a1, -1
        bnez    a1, send
        ret
tx_end: add     DL, DL, s1
        mv      CLR, a3                 # SE0 for two bit times
        li      t0, J
        add     DL, DL, s1
        add     DL, DL, s1
        mv      SET, t0                 # J for one bit time
        add     DL, DL, s1
        mv      CLR, s0                 # release the bus
        ret
