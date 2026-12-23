# Six-stream schedule for Kairos P5 two lanes. Based on Claude's l2c_core_r1.s.
# Core CPU service loop. 50-cycle bit frames, fixed TX first. Two logic cells remember which
# SDA levels occurred with SCL high. Holding SCL low lets the core defer W4 until UART slack.
.equ BITT,800
.equ XORV,0x5A
.equ GOMASK,0x12
.equ W2LAST,950
.equ W4MEM,0x6A0
.equ W4PTR,0x7C0
.equ W5RET,0x7C4
.equ W2CMD,  0x7C8
.equ W2BUF,  0x7D0
.equ W5W,    0x7A0
.equ W5BUF,  0x7A8
.equ W5N,    0x7B0
.equ SV0,    0x7B4                      # I2C coroutine registers s0, a1, a5 while in UART mode
.equ SV1,    0x7B8
.equ SV2,    0x7BC
.equ RING,   0x7E0                      # 16 halfwords: echo frames (start bit 0 ... stop bit 9, a 1 at bit 10)
.equ SCLM,   1 << 22                    # output enable of pin 6 (SCL of W5): 1 = pull low


.macro Y
        jal s0, gapservice
.endm
.macro HOLD
        andi t0,PIN,4
        bnez t0,1f
        lui SET,0x80040
1:
.endm
.macro EDGE t, nf
        sub t0, \t, ra
        srli t0,t0,7
        sltiu a5,t0,60
        beqz a5,\nf
        lbu t0,TAB(t0)
        xor a2,a2,t0
.endm
.macro NEWF t
        mv      a1, a2
        mv      ra, \t
        li      a2, 0x200               # marker: a frame is open; all its bits 0 (the start bit)
.endm
.macro LD_W5 off
        lbu     a5, W5W + \off(zero)
        slli    a5, a5, 24
        li      t1, 0x00C00000          # acknowledge bit released, sentinel
        or      a5, a5, t1
.endm
.macro LD_RD
        lw      t1, W5N(zero)
        addi    t1, t1, -7
        seqz    t1, t1                  # the eighth byte gets a NACK
        slli    t1, t1, 23
        li      a5, 0xFF400000
        or      a5, a5, t1
.endm


        li t0, (7<<24)|(8<<16)|(19<<8)|23
        mv PINSEL,t0
        lui EVMASK,0x80
        li sp, idle
        sw zero,W4PTR(zero)
        li t0,c5idle
        sw t0,SV0(zero)
        li a0,1
        li gp,0
        li tp,0
        li ra,0
        li a1,0
        li a2,0
        li a4,0
        or a3,EVT,INB
        addi DLSET,TIME,64
        j tick
rx2:    addi    t2, t1, -BITT           # two edges: the first one bit before EVT
        EDGE    t2, nf2a
r2b:    EDGE    t1, nf2b
r2c:    bnez    a0, tick                # (no tail in this tick: the next one does it)
        li      a0, 1                   # but TX stays high
        j       tick
nf2a:   andi    t0, a3, 1               # first edge falling iff the level now is 1
        beqz    t0, r2b
        NEWF    t2
        j       r2b
nf2b:   andi    t0, a3, 1               # second edge falling iff the level now is 0
        bnez    t0, r2c
        NEWF    t1
        j       r2c

tick:   addi DL,DL,BITT
        or t1,EVT,INB
        mv BIT,a0
        HOLD
        srli a0,a0,1

        beq t1,a3,noedge
rxe:    xor t0,t1,a3
        mv a3,t1
        andi t0,t0,1
        andi t1,t1,-2
        beqz t0,rx2
        EDGE t1,nf1
tail:   andi t0,PIN,GOMASK
        or a4,a4,t0
        bnez a1,finish
        sltiu t0,a0,2
        bnez t0,needs
service:
        bgez PIN,tick
        li t2,tick
service4:
        srli t0,PIN,24
        andi t0,t0,3
        beqz t0,release
        li t1,3
        beq t0,t1,start
        andi t0,t0,1
        jr sp
release:
        slli t0,PIN,2
        bgez t0,hold2
        slli t0,t0,1
        bgez t0,hold1
        lui CLR,0xF0040
wdone:  jr t2
hold2:  lui SET,0x20000
        jr t2
hold1:  lui SET,0x10000
        jr t2
start:  li sp,addr
        li s1,1
idle:   lui CLR,0x80
clear:  lui SET,0x40000
        jr t2
addr:   slli s1,s1,1
        or s1,s1,t0
        srli t1,s1,8
        beqz t1,clear
        addi t0,s1,-0x1A0
        beqz t0,addrw
        li sp,addrnext
        jr t2
addrnext: addi t0,s1,-0x1A1
        beqz t0,addrr
        li sp,idle
        j clear
addrw:  li sp,ackptr
ack:    lui SET,0x40080
        jr t2
addrr:  li sp,ackread
        j ack
ackptr: li sp,ptr
        li s1,1
        j idle
ptr:    slli s1,s1,1
        or s1,s1,t0
        srli t1,s1,8
        beqz t1,clear
        sb s1,W4PTR(zero)
        li sp,ackdata
        lui SET,0x40080
        jr t2
ackdata:
        li sp,data
        li s1,1
        j idle
data:   slli s1,s1,1
        or s1,s1,t0
        srli t1,s1,8
        beqz t1,clear
        li sp,storedata
        jr t2
storedata: lbu t0,W4PTR(zero)
        sb s1,W4MEM(t0)
        addi t0,t0,1
        sb t0,W4PTR(zero)
        li sp,ackdata
        lui SET,0x40080
        jr t2
readack:
        bnez t0,nack
ackread:
        lbu t0,W4PTR(zero)
        lbu s1,W4MEM(t0)
        addi t0,t0,1
        sb t0,W4PTR(zero)
        li sp,sendread
        jr t2
sendread: slli s1,s1,24
        lui t0,0x800
        or s1,s1,t0
        li sp,txnext
txbit:  bltz s1,idle
        j ack
txnext: slli s1,s1,1
        lui t0,0x80000
        bne s1,t0,txbit
        li sp,readack
        j idle
nack:   li sp,idle
        j idle

nf1:    andi t0,a3,1
        bnez t0,tail
        NEWF t1
        j finish
noedge: beqz a2,rxidle
        sub t0,DL,ra
        srli t0,t0,7
        sltiu t0,t0,68
        bnez t0,tail
        mv a1,a2
        li a2,0
finish: beqz a1,tail
        xori t0,a1,XORV
        slli t0,t0,1
        ori t0,t0,0x600
        sh t0,RING(gp)
        addi gp,gp,2
        andi gp,gp,31
        li a1,0
        sltiu t0,a0,2
        beqz t0,tick
needs:  beq gp,tp,empty
refill: lhu a0,RING(tp)
        addi tp,tp,2
        andi tp,tp,31
        j tick
empty:  li a0,31    # idle ones, service W4 before testing an empty ring again
        j tick
rxidle: andi t0,PIN,GOMASK
        or a4,a4,t0
        sltiu t0,a0,2
        beqz t0,service
        li a0,1
        bne gp,tp,refill
        beqz a4,service
        bltz PIN,service
        sub t0,DL,ra
        srli t0,t0,5
        sltiu t1,t0,300
        bnez t1,service
        andi t1,a4,0x10
        beqz t1,6f
        sltiu t1,t0,W2LAST
        bnez t1,w2run
6:      andi t0,a4,2
        beqz t0,tick
        lw s0,SV0(zero)
        lw a1,SV1(zero)
        lw a5,SV2(zero)
gap:    addi DL,DL,BITT
        or t1,EVT,INB
        HOLD
        bne t1,a3,gapx
        andi t0,PIN,GOMASK
        or t0,a4,t0
        bne t0,a4,8f
        jr s0
8:      mv a4,t0              # W5 in progress, W2 newly latched once
        sub t0,DL,ra
        srli t0,t0,5
        sltiu t0,t0,W2LAST
        bnez t0,gapw2
        jr s0
gapx:   sw s0,SV0(zero)
        sw a1,SV1(zero)
        sw a5,SV2(zero)
        li a1,0
        j rxe
gapw2:  sw s0,SV0(zero)
        sw a1,SV1(zero)
        sw a5,SV2(zero)
        li a1,0
        bltz PIN,service        # complete an existing W4 stretch before W2 command bits
# W2 in a UART gap. Check SCL every command bit / two bits. Drain W4 at each byte boundary.
.macro SAMPLE
        mv SET,a2
        slli a1,a1,1
        nop
        mv CLR,a2
        or a1,a1,INA
        nop
.endm
w2run:  andi a4,a4,-17
        lui CLR,1
        lw a1,W2CMD(zero)
        lui a2,2
        li a5,24
cmd:    HOLD
        srli t1,a1,31
        slli t1,t1,14
        lui CLR,4
        mv SET,t1
        slli a1,a1,1
        mv SET,a2
        addi a5,a5,-1
        nop
        mv CLR,a2
        bnez a5,cmd
        li a5,W2BUF
        li t2,w2r
        bltz PIN,service4
w2r:    li a1,1
w2bits: HOLD
        SAMPLE
        SAMPLE
        srli t1,a1,8
        beqz t1,w2bits
        sb a1,0(a5)
        addi a5,a5,1
        andi t1,PIN,2
        or a4,a4,t1
        li t2,w2next
        bltz PIN,service4
w2next: li t1,W2BUF+16
        bne a5,t1,w2r
        lui SET,1
        li a1,0
        li a2,0
        addi DLSET,TIME,-512    # next poll 18 clocks after W2, within 65-clock SCL low
        j tick

# W5 coroutine, 50 cycles per phase.
xfer:   sw t0,W5RET(zero)
        li      a1, 0
1:      srli    ODB, a5, 31             # B: SDA = the bit
        slli    a5, a5, 1
        Y
        li      t1, SCLM                # C: SCL released
        mv      CLR, t1
        nop
        nop
        nop
        andi    t1, PIN, 1 << 6
        bnez    t1, 4f
3:      Y                               # the target holds SCL low: wait
        andi    t1, PIN, 1 << 6
        beqz    t1, 3b
4:      Y
        srli    t1, PIN, 7              # A: SDA, SCL high for a step
        andi    t1, t1, 1
        slli    a1, a1, 1
        or      a1, a1, t1
        li      t1, SCLM
        mv      SET, t1                 # SCL low
        li      t1, 1 << 31
        beq     a5, t1, 6f
        Y
        j       1b

6:      lw t0,W5RET(zero)
        jr t0
c5idle: Y
        andi    t0, a4, 2
        beqz    t0, c5idle
        mv      ODB, zero               # START: SDA low while SCL is high
        Y
        Y
        li      t1, SCLM
        mv      SET, t1                 # SCL low (START hold 2 steps)
        Y
        LD_W5   0                       # address + W
        jal t0,xfer
        Y
        LD_W5   1                       # pointer
        jal t0,xfer
        Y                               # repeated START
        li      t1, 1
        mv      ODB, t1                 # SDA released
        Y
        li      t1, SCLM
        mv      CLR, t1                 # SCL released
        nop
        nop
        nop
        andi    t1, PIN, 1 << 6
        bnez    t1, 2f
1:      Y
        andi    t1, PIN, 1 << 6
        beqz    t1, 1b
2:      Y
        Y
        mv      ODB, zero               # 2 steps after SCL rose: SDA low
        Y
        Y
        li      t1, SCLM
        mv      SET, t1                 # SCL low (hold 2 steps)
        Y
        LD_W5   2                       # address + R
        jal t0,xfer
        sw      zero, W5N(zero)
c5rd:   Y
        LD_RD
        jal t0,xfer                            # a data byte
        Y
        lw      t1, W5N(zero)
        srli    t0, a1, 1
        sb      t0, W5BUF(t1)
        addi    t1, t1, 1
        sw      t1, W5N(zero)
        li      t0, 8
        bne     t1, t0, c5rd
        Y                               # STOP
        mv      ODB, zero               # SDA low
        Y
        li      t1, SCLM
        mv      CLR, t1                 # SCL released
        nop
        nop
        nop
        andi    t1, PIN, 1 << 6
        bnez    t1, 4f
3:      Y
        andi    t1, PIN, 1 << 6
        beqz    t1, 3b
4:      Y
        Y
        li      t1, 1
        mv      ODB, t1                 # 2 steps after SCL rose: SDA released = STOP
        andi    a4, a4, -3              # W5 done
        li      s0, c5idle



done5:  sw s0,SV0(zero)
        li a1,0
        j tick
gapservice:
        bgez PIN,gap
        li t2,gap
        slli t0,PIN,1
        bltz t0,release         # the LUTs have been cleared, fixed-cost W4 hold or release
        sub t0,TIME,DL
        sltiu t0,t0,388         # compensate for the three preceding instructions
        beqz t0,gap
        j service4
TAB:
        .byte 255,255,255,255,255,255,255,255,255,254,254,254,254,254,254,254,252,252,252,252,252,252,248,248,248,248,248,248,240,240,240,240,240,240,224,224,224,224,224,224,224,192,192,192,192,192,192,128,128,128,128,128,128,0,0,0,0,0,0,0
