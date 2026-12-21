# i2c_target.s - I2C target (7-bit address) with START/STOP detection at any time.
#
#   ADDR   the 7-bit address this chip answers
#   SCL    clock pin (uio 1..7)      SDA must be the pin just below it (SCL - 1)
#
# Host protocol (through the core's memory, which the host reads and writes while this runs)
#   Bytes the controller writes to ADDR are stored in a 64-byte ring at RXBUF, one per byte,
#   in the ACK slot of the byte; RXCNT counts them. A byte cut short by STOP or START is dropped.
#   Bytes for the controller to read: the host writes them to TXBUF and their number to TXLEN.
#   Every read transaction starts at TXBUF, takes TXLEN and sets it to 0 (so the bytes are used
#   once); when they are used up the target sends 0xFF.
#
# This is the P3 program lab/p3_rv32e/sw/programs/i2c_target.s with the host FIFO replaced by
# the memory mailbox, and without the clock stretch that the FIFO hand-over needed.
#
# The program never polls: it sleeps in WAITCHG until SCL or SDA differs from the last state it
# handled, so no edge can be lost between two looks at the pins.
# SCL fall to SDA valid: 7 clocks (2 synchroniser stages, wake-up, 3 instructions).
# The target never stretches the clock.
.equ ADDR, 0x42
.equ RXBUF, 0x780                       # 64 bytes
.equ RXCNT, 0x7C0
.equ TXLEN, 0x7C4
.equ TXBUF, 0x7C8                       # up to 56 bytes
.equ SCL,  3
.equ SDA,  SCL - 1
.equ M_SCL,  1 << SCL
.equ M_SDA,  1 << SDA
.equ M_BOTH, M_SCL | M_SDA

# registers
#   s0  M_SCL (a pin state >= s0 means SCL is high)     s1  ADDR      gp  M_BOTH
#   tp  the last pin state handled (SCL and SDA bits of PIN)
#   a0  receive shift register (bits enter at the SDA position)   a1  bits left in the byte
#   a2  transmit shift register (bit 31 first)     a3  level SDA gets at the next SCL fall (1 = released)
#   a4  0 while the address byte is received, 1 for data bytes
#   a5  bytes stored so far (RXCNT)     sp  index of the next byte to send     t2  bytes there are to send

# wait until SCL is high; tp = pin state at that moment (so its SDA bit is the bit on the bus)
.macro WAIT_HIGH
1:      andi    tp, PIN, M_BOTH
        bgeu    tp, s0, 2f
        mv      WAITCHG, tp
        j       1b
2:
.endm
# SCL is high (state tp). Wait until it falls and put a3 on SDA. START and STOP go to `ss`.
.macro WAIT_FALL again spur
\again: mv      WAITCHG, tp
        andi    t1, PIN, M_BOTH
        bgeu    t1, s0, \spur           # SCL still high: SDA moved (START or STOP)
        mv      ODB, a3
.endm
.macro SPUR again spur
\spur:  beq     t1, tp, \again          # nothing changed after all (a glitch): keep waiting
        j       ss
.endm

        li      t0, M_BOTH
        mv      EVMASK, t0
        li      t0, SDA << 24
        mv      PINSEL, t0              # ODB drives SDA
        li      s0, M_SCL
        li      s1, ADDR
        li      gp, M_BOTH
        li      a5, 0
        sw      zero, RXCNT(zero)
        sw      zero, TXLEN(zero)

# ---- not addressed: release SDA and look for a START -------------------------------------------
idle:   li      a3, 1
        mv      ODB, a3
        andi    tp, PIN, M_BOTH
hunt:   mv      WAITCHG, tp             # sleep until SCL or SDA changes
        andi    t1, PIN, M_BOTH
        bne     tp, gp, 1f              # before the change: both high?
        beq     t1, s0, start           # after it: SCL high, SDA low -> START
1:      mv      tp, t1
        j       hunt

ss:     andi    t0, t1, M_SDA           # SDA moved while SCL was high
        bnez    t0, idle                # it rose: STOP
                                        # it fell: START (also a repeated START)
start:  li      a3, 1
        mv      ODB, a3
        li      a4, 0
        mv      tp, s0                  # state now: SCL high, SDA low
newbyte:
        li      a1, 8
        li      a0, 0
        j       rfall

# ---- receive one byte --------------------------------------------------------------------------
rbit:   WAIT_HIGH
        slli    a0, a0, 1
        andi    t0, tp, M_SDA
        or      a0, a0, t0              # the byte builds up shifted left by SDA bits
        addi    a1, a1, -1
        bnez    a1, rfall
        bnez    a4, 3f                  # eight bits in. A data byte is always acknowledged
        srli    t0, a0, SDA + 1         # an address byte only when it is ours
        bne     t0, s1, idle
3:      li      a3, 0                   # ACK: SDA low from the next SCL fall
        WAIT_FALL rfall, rspur
        bnez    a1, rbit
        # ---- ACK slot: SDA is low now ----
        bnez    a4, 4f
        li      a4, 1                   # it was the address byte
        andi    t0, a0, M_SDA           # R/W bit
        bnez    t0, rd_first
        j       5f
4:      srli    t0, a0, SDA             # data byte: into the ring, and count it
        andi    t1, a5, 63
        sb      t0, RXBUF(t1)
        addi    a5, a5, 1
        sw      a5, RXCNT(zero)
5:      li      a3, 1                   # release SDA at the end of the ACK slot
        WAIT_HIGH
        li      a1, 8
        li      a0, 0
        j       rfall

# ---- controller reads: send bytes ---------------------------------------------------------------
.macro NEXT_BYTE
        li      a2, 0xFF                # anything left of what the host gave us?
        bgeu    sp, t2, 1f
        lbu     a2, TXBUF(sp)
        addi    sp, sp, 1
1:      slli    a2, a2, 24
        li      a1, 8
.endm
rd_first:
        li      sp, 0
        lw      t2, TXLEN(zero)         # take the bytes of this read; they are used once
        sw      zero, TXLEN(zero)
        NEXT_BYTE
        WAIT_HIGH                       # the controller reads our ACK
tbit:   srli    a3, a2, 31              # next data bit (1 = release, 0 = pull low)
        slli    a2, a2, 1
        WAIT_FALL tfall, tspur
        addi    a1, a1, -1
        WAIT_HIGH                       # the controller reads the bit
        bnez    a1, tbit
        li      a3, 1                   # after eight bits: release SDA for the controller's ACK
        WAIT_FALL afall, aspur
        WAIT_HIGH
        andi    t0, tp, M_SDA
        bnez    t0, nack                # NACK: the controller wants no more
        NEXT_BYTE
        j       tbit
nack:   li      a4, 1                   # stay quiet until STOP or START
        j       quiet
# after a NACK the next bits are not ours; keep following the bus so that STOP/START are seen
quiet:  li      a3, 1
        j       idle

        SPUR    rfall, rspur
        SPUR    tfall, tspur
        SPUR    afall, aspur
