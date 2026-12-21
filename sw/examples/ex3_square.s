        li      t0, 1 << 8
        addi    DLSET, TIME, 64
loop:   addi    DL, DL, 400
        mv      TGL, t0
        j       loop
