# uart_tx_mem.s - the core sends a zero-terminated text from its memory as UART characters
# (8N1, least significant bit first) and halts. Derived from the P3 example ex2_hello.s
# (lab/p3_rv32e/sw/examples); only the port names of P4 differ.
#
# Constants: BITT = bit time in 1/16 clock (60 MHz / 1 Mbaud = 60 clocks = 960), TXPIN = pin.
# Cost: 8 clocks per bit, so any bit time of 8 clocks or more works.
.equ BITT,  60 * 16
.equ TXPIN, 12
        li      t0, 1 << TXPIN
        mv      SET, t0                 # line idles high
        li      t0, TXPIN << 16
        mv      PINSEL, t0              # BIT writes go to TXPIN
        li      s0, BITT
        la      a2, text
        slli    t1, s0, 2
        add     DL, TIME, t1            # four bit times of idle first
char:   lbu     a0, 0(a2)               # next character
        beqz    a0, done
        addi    a2, a2, 1
        ori     a0, a0, 0x100           # stop bit above the 8 data bits
        slli    a0, a0, 1               # start bit (0) below them
        li      a1, 10
        addi    DLSET, TIME, 32
bit:    add     DL, DL, s0              # one bit time
        mv      BIT, a0                 # low bit of a0 to the pin
        srli    a0, a0, 1
        addi    a1, a1, -1
        bnez    a1, bit
        j       char
done:   ebreak
text:   .asciz  "abc"
