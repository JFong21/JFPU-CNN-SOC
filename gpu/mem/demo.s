    spr   r1, t
    spr   r3, sw
    andi  r2, r3, 7
    seq   r3, r2, r0
    bz    r3, else2, endif1
    slli  r4, r1, 16
    li    r5, 262
    mul   r3, r4, r5, 16
    spr   r5, x
    slli  r5, r5, 16
    li    r6, 328
    mul   r4, r5, r6, 16
    spr   r6, y
    slli  r6, r6, 16
    li    r7, 328
    mul   r5, r6, r7, 16
    add   r7, r4, r3
    srai  r7, r7, 7
    andi  r7, r7, 511
    ld    r7, 512(r7)
    li    r8, 85197
    mul   r8, r5, r8, 16
    li    r9, 45875
    mul   r9, r3, r9, 16
    sub   r8, r8, r9
    srai  r8, r8, 7
    andi  r8, r8, 511
    ld    r8, 512(r8)
    add   r7, r7, r8
    add   r8, r4, r5
    li    r9, 45875
    mul   r8, r8, r9, 16
    li    r9, 85197
    mul   r9, r3, r9, 16
    add   r8, r8, r9
    srai  r8, r8, 7
    andi  r8, r8, 511
    ld    r8, 512(r8)
    add   r6, r7, r8
    li    r7, 16384
    mul   r7, r6, r7, 16
    li    r8, 32768
    mul   r8, r3, r8, 16
    add   r6, r7, r8
    srai  r7, r6, 7
    andi  r7, r7, 511
    ld    r7, 512(r7)
    li    r8, 32768
    mul   r7, r7, r8, 16
    addi  r7, r7, 32768
    addi  r8, r6, 21627
    srai  r8, r8, 7
    andi  r8, r8, 511
    ld    r8, 512(r8)
    li    r9, 32768
    mul   r8, r8, r9, 16
    addi  r8, r8, 32768
    addi  r9, r6, 43909
    srai  r9, r9, 7
    andi  r9, r9, 511
    ld    r9, 512(r9)
    li    r10, 32768
    mul   r9, r9, r10, 16
    addi  r9, r9, 32768
    li    r10, 15
    mul   r7, r7, r10, 16
    max   r7, r7, r0
    li    r10, 15
    min   r7, r7, r10
    slli  r7, r7, 8
    li    r10, 15
    mul   r8, r8, r10, 16
    max   r8, r8, r0
    li    r10, 15
    min   r8, r8, r10
    slli  r8, r8, 4
    li    r10, 15
    mul   r9, r9, r10, 16
    max   r9, r9, r0
    li    r10, 15
    min   r9, r9, r10
    or    r7, r7, r8
    or    r7, r7, r9
    pix   r7
    j     endif1
else2:
    li    r6, 1
    seq   r6, r2, r6
    li    r5, 5
    seq   r5, r2, r5
    or    r6, r6, r5
    bz    r6, else4, endif3
    spr   r5, x
    addi  r6, r5, -160
    spr   r4, y
    addi  r5, r4, -120
    ld    r3, 0(r0)
    mul   r4, r1, r3, 0
    srai  r7, r4, 6
    andi  r7, r7, 15
    li    r9, 335544
    sra   r3, r9, r7
    andi  r9, r4, 63
    mul   r9, r3, r9, 0
    srai  r9, r9, 7
    sub   r3, r3, r9
    mul   r9, r6, r3, 0
    li    r7, -24952548
    add   r6, r9, r7
    mul   r9, r5, r3, 0
    li    r7, 4423343
    add   r5, r9, r7
    li    r3, 0
    li    r4, 0
    li    r9, 0
    li    r7, 0
    li    r8, 0
loop5:
    slti  r10, r8, 40
    add   r11, r9, r7
    li    r12, 134217728
    slt   r11, r11, r12
    and   r10, r10, r11
    bz    r10, done6, done6
    mul   r10, r3, r4, 24
    add   r4, r10, r5
    sub   r10, r9, r7
    add   r3, r10, r6
    mul   r9, r3, r3, 25
    mul   r7, r4, r4, 25
    addi  r8, r8, 1
    j     loop5
done6:
    li    r10, 5
    seq   r10, r2, r10
    bz    r10, else8, endif7
    srai  r10, r8, 2
    li    r11, 40
    seq   r11, r8, r11
    max   r12, r10, r0
    li    r13, 15
    min   r12, r12, r13
    slli  r12, r12, 8
    max   r13, r10, r0
    li    r14, 15
    min   r13, r13, r14
    slli  r13, r13, 4
    max   r14, r10, r0
    li    r15, 15
    min   r14, r14, r15
    or    r12, r12, r13
    or    r12, r12, r14
    sub   r11, r0, r11
    li    r14, 3840
    xor   r13, r14, r12
    and   r13, r13, r11
    xor   r12, r12, r13
    pix   r12
    j     endif7
else8:
    li    r10, 40
    seq   r10, r8, r10
    bz    r10, else10, endif9
    mv    r10, r0
    pix   r10
    j     endif9
else10:
    srai  r10, r1, 2
    add   r10, r8, r10
    andi  r10, r10, 15
    ld    r10, 1(r10)
    pix   r10
endif9:
endif7:
    j     endif3
else4:
    li    r8, 2
    seq   r8, r2, r8
    bz    r8, else12, endif11
    slli  r7, r1, 16
    li    r9, 131
    mul   r8, r7, r9, 16
    addi  r9, r8, 16384
    srai  r9, r9, 7
    andi  r9, r9, 511
    ld    r9, 512(r9)
    li    r4, 51675
    mul   r7, r9, r4, 16
    srai  r4, r8, 7
    andi  r4, r4, 511
    ld    r4, 512(r4)
    li    r3, 51675
    mul   r9, r4, r3, 16
    spr   r3, x
    addi  r3, r3, -160
    slli  r3, r3, 16
    li    r5, 623
    mul   r4, r3, r5, 16
    spr   r5, y
    addi  r5, r5, -120
    slli  r5, r5, 16
    li    r6, 623
    mul   r3, r5, r6, 16
    li    r5, 0
    mul   r6, r4, r4, 16
    mul   r10, r3, r3, 16
loop13:
    slti  r12, r5, 32
    add   r13, r6, r10
    li    r11, 262144
    slt   r13, r13, r11
    and   r12, r12, r13
    bz    r12, done14, done14
    mul   r12, r4, r3, 16
    slli  r12, r12, 1
    add   r3, r12, r9
    sub   r12, r6, r10
    add   r4, r12, r7
    mul   r6, r4, r4, 16
    mul   r10, r3, r3, 16
    addi  r5, r5, 1
    j     loop13
done14:
    srai  r12, r5, 1
    mul   r13, r5, r5, 0
    srai  r13, r13, 6
    srai  r11, r5, 1
    li    r14, 15
    sub   r14, r14, r11
    max   r12, r12, r0
    li    r11, 15
    min   r12, r12, r11
    slli  r12, r12, 8
    max   r13, r13, r0
    li    r11, 15
    min   r13, r13, r11
    slli  r13, r13, 4
    max   r14, r14, r0
    li    r11, 15
    min   r14, r14, r11
    or    r12, r12, r13
    or    r12, r12, r14
    pix   r12
    j     endif11
else12:
    li    r10, 3
    seq   r10, r2, r10
    bz    r10, else16, endif15
    slli  r6, r1, 16
    li    r5, 655
    mul   r10, r6, r5, 16
    spr   r5, x
    addi  r5, r5, -160
    li    r3, 19661
    mul   r3, r10, r3, 16
    srai  r3, r3, 7
    andi  r3, r3, 511
    ld    r3, 512(r3)
    li    r4, 5242880
    mul   r3, r3, r4, 16
    srai  r3, r3, 16
    sub   r6, r5, r3
    spr   r3, y
    addi  r5, r3, -120
    spr   r4, x
    addi  r4, r4, -160
    li    r9, 15073
    mul   r9, r10, r9, 16
    srai  r9, r9, 7
    andi  r9, r9, 511
    ld    r9, 512(r9)
    li    r7, 5242880
    mul   r9, r9, r7, 16
    srai  r9, r9, 16
    add   r3, r4, r9
    spr   r9, y
    addi  r9, r9, -120
    li    r7, 11141
    mul   r7, r10, r7, 16
    addi  r7, r7, 16384
    srai  r7, r7, 7
    andi  r7, r7, 511
    ld    r7, 512(r7)
    li    r8, 3932160
    mul   r7, r7, r8, 16
    srai  r7, r7, 16
    sub   r4, r9, r7
    mul   r7, r6, r6, 0
    mul   r8, r5, r5, 0
    add   r7, r7, r8
    slli  r7, r7, 16
    li    r8, 26
    mul   r7, r7, r8, 16
    sub   r7, r7, r10
    srai  r7, r7, 7
    andi  r7, r7, 511
    ld    r9, 512(r7)
    mul   r8, r3, r3, 0
    mul   r12, r4, r4, 0
    add   r8, r8, r12
    slli  r8, r8, 16
    li    r12, 26
    mul   r8, r8, r12, 16
    li    r12, 91750
    mul   r12, r10, r12, 16
    sub   r8, r8, r12
    srai  r8, r8, 7
    andi  r8, r8, 511
    ld    r7, 512(r8)
    li    r8, 32768
    mul   r8, r9, r8, 16
    addi  r8, r8, 32768
    add   r12, r9, r7
    li    r14, 16384
    mul   r12, r12, r14, 16
    addi  r12, r12, 16384
    li    r14, 32768
    mul   r14, r7, r14, 16
    addi  r14, r14, 32768
    li    r13, 15
    mul   r8, r8, r13, 16
    max   r8, r8, r0
    li    r13, 15
    min   r8, r8, r13
    slli  r8, r8, 8
    li    r13, 15
    mul   r12, r12, r13, 16
    max   r12, r12, r0
    li    r13, 15
    min   r12, r12, r13
    slli  r12, r12, 4
    li    r13, 15
    mul   r14, r14, r13, 16
    max   r14, r14, r0
    li    r13, 15
    min   r14, r14, r13
    or    r8, r8, r12
    or    r8, r8, r14
    pix   r8
    j     endif15
else16:
    li    r7, 4
    seq   r7, r2, r7
    bz    r7, else18, endif17
    slli  r9, r1, 16
    li    r4, 197
    mul   r7, r9, r4, 16
    li    r4, 45875
    mul   r4, r7, r4, 16
    srai  r4, r4, 7
    andi  r4, r4, 511
    ld    r4, 512(r4)
    li    r3, 58982
    mul   r4, r4, r3, 16
    addi  r9, r4, 78643
    addi  r3, r7, 16384
    srai  r3, r3, 7
    andi  r3, r3, 511
    ld    r3, 512(r3)
    mul   r4, r3, r9, 16
    srai  r5, r7, 7
    andi  r5, r5, 511
    ld    r5, 512(r5)
    mul   r3, r5, r9, 16
    spr   r6, x
    addi  r6, r6, -160
    slli  r5, r6, 16
    spr   r10, y
    addi  r10, r10, -120
    slli  r6, r10, 16
    mul   r8, r5, r4, 16
    mul   r14, r6, r3, 16
    sub   r8, r8, r14
    srai  r8, r8, 16
    slli  r14, r1, 1
    add   r10, r8, r14
    mul   r14, r5, r3, 16
    mul   r12, r6, r4, 16
    add   r14, r14, r12
    srai  r14, r14, 16
    add   r8, r14, r1
    xor   r12, r10, r8
    andi  r14, r12, 32
    srai  r12, r10, 3
    andi  r12, r12, 15
    srai  r13, r8, 3
    andi  r13, r13, 15
    max   r12, r12, r0
    li    r11, 15
    min   r12, r12, r11
    slli  r12, r12, 8
    max   r13, r13, r0
    li    r11, 15
    min   r13, r13, r11
    ori   r12, r12, 64
    or    r12, r12, r13
    sltu  r13, r0, r14
    sub   r13, r0, r13
    li    r11, 273
    xor   r15, r12, r11
    and   r15, r15, r13
    xor   r11, r11, r15
    pix   r11
    j     endif17
else18:
    spr   r14, x
    srai  r14, r14, 4
    andi  r14, r14, 15
    ld    r14, 1(r14)
    pix   r14
endif17:
endif15:
endif11:
endif3:
endif1:
    exit  
.data 0, 0x00000001
.data 1, 0x00000000
.data 2, 0x00000103
.data 3, 0x00000206
.data 4, 0x0000030a
.data 5, 0x0000041d
.data 6, 0x0000063f
.data 7, 0x0000086f
.data 8, 0x00000a9f
.data 9, 0x00000ccf
.data 10, 0x00000fec
.data 11, 0x00000fc8
.data 12, 0x00000f94
.data 13, 0x00000f60
.data 14, 0x00000d30
.data 15, 0x00000a10
.data 16, 0x00000500
.data 512, 0x00000000
.data 513, 0x00000324
.data 514, 0x00000648
.data 515, 0x0000096c
.data 516, 0x00000c90
.data 517, 0x00000fb3
.data 518, 0x000012d5
.data 519, 0x000015f7
.data 520, 0x00001918
.data 521, 0x00001c38
.data 522, 0x00001f56
.data 523, 0x00002274
.data 524, 0x00002590
.data 525, 0x000028ab
.data 526, 0x00002bc4
.data 527, 0x00002edc
.data 528, 0x000031f1
.data 529, 0x00003505
.data 530, 0x00003817
.data 531, 0x00003b27
.data 532, 0x00003e34
.data 533, 0x0000413f
.data 534, 0x00004447
.data 535, 0x0000474d
.data 536, 0x00004a50
.data 537, 0x00004d50
.data 538, 0x0000504d
.data 539, 0x00005348
.data 540, 0x0000563e
.data 541, 0x00005932
.data 542, 0x00005c22
.data 543, 0x00005f0f
.data 544, 0x000061f8
.data 545, 0x000064dd
.data 546, 0x000067be
.data 547, 0x00006a9b
.data 548, 0x00006d74
.data 549, 0x00007049
.data 550, 0x0000731a
.data 551, 0x000075e6
.data 552, 0x000078ad
.data 553, 0x00007b70
.data 554, 0x00007e2f
.data 555, 0x000080e8
.data 556, 0x0000839c
.data 557, 0x0000864c
.data 558, 0x000088f6
.data 559, 0x00008b9a
.data 560, 0x00008e3a
.data 561, 0x000090d4
.data 562, 0x00009368
.data 563, 0x000095f7
.data 564, 0x00009880
.data 565, 0x00009b03
.data 566, 0x00009d80
.data 567, 0x00009ff7
.data 568, 0x0000a268
.data 569, 0x0000a4d2
.data 570, 0x0000a736
.data 571, 0x0000a994
.data 572, 0x0000abeb
.data 573, 0x0000ae3c
.data 574, 0x0000b086
.data 575, 0x0000b2c9
.data 576, 0x0000b505
.data 577, 0x0000b73a
.data 578, 0x0000b968
.data 579, 0x0000bb8f
.data 580, 0x0000bdaf
.data 581, 0x0000bfc7
.data 582, 0x0000c1d8
.data 583, 0x0000c3e2
.data 584, 0x0000c5e4
.data 585, 0x0000c7de
.data 586, 0x0000c9d1
.data 587, 0x0000cbbc
.data 588, 0x0000cd9f
.data 589, 0x0000cf7a
.data 590, 0x0000d14d
.data 591, 0x0000d318
.data 592, 0x0000d4db
.data 593, 0x0000d696
.data 594, 0x0000d848
.data 595, 0x0000d9f2
.data 596, 0x0000db94
.data 597, 0x0000dd2d
.data 598, 0x0000debe
.data 599, 0x0000e046
.data 600, 0x0000e1c6
.data 601, 0x0000e33c
.data 602, 0x0000e4aa
.data 603, 0x0000e610
.data 604, 0x0000e76c
.data 605, 0x0000e8bf
.data 606, 0x0000ea0a
.data 607, 0x0000eb4b
.data 608, 0x0000ec83
.data 609, 0x0000edb3
.data 610, 0x0000eed9
.data 611, 0x0000eff5
.data 612, 0x0000f109
.data 613, 0x0000f213
.data 614, 0x0000f314
.data 615, 0x0000f40c
.data 616, 0x0000f4fa
.data 617, 0x0000f5df
.data 618, 0x0000f6ba
.data 619, 0x0000f78c
.data 620, 0x0000f854
.data 621, 0x0000f913
.data 622, 0x0000f9c8
.data 623, 0x0000fa73
.data 624, 0x0000fb15
.data 625, 0x0000fbad
.data 626, 0x0000fc3b
.data 627, 0x0000fcc0
.data 628, 0x0000fd3b
.data 629, 0x0000fdac
.data 630, 0x0000fe13
.data 631, 0x0000fe71
.data 632, 0x0000fec4
.data 633, 0x0000ff0e
.data 634, 0x0000ff4e
.data 635, 0x0000ff85
.data 636, 0x0000ffb1
.data 637, 0x0000ffd4
.data 638, 0x0000ffec
.data 639, 0x0000fffb
.data 640, 0x00010000
.data 641, 0x0000fffb
.data 642, 0x0000ffec
.data 643, 0x0000ffd4
.data 644, 0x0000ffb1
.data 645, 0x0000ff85
.data 646, 0x0000ff4e
.data 647, 0x0000ff0e
.data 648, 0x0000fec4
.data 649, 0x0000fe71
.data 650, 0x0000fe13
.data 651, 0x0000fdac
.data 652, 0x0000fd3b
.data 653, 0x0000fcc0
.data 654, 0x0000fc3b
.data 655, 0x0000fbad
.data 656, 0x0000fb15
.data 657, 0x0000fa73
.data 658, 0x0000f9c8
.data 659, 0x0000f913
.data 660, 0x0000f854
.data 661, 0x0000f78c
.data 662, 0x0000f6ba
.data 663, 0x0000f5df
.data 664, 0x0000f4fa
.data 665, 0x0000f40c
.data 666, 0x0000f314
.data 667, 0x0000f213
.data 668, 0x0000f109
.data 669, 0x0000eff5
.data 670, 0x0000eed9
.data 671, 0x0000edb3
.data 672, 0x0000ec83
.data 673, 0x0000eb4b
.data 674, 0x0000ea0a
.data 675, 0x0000e8bf
.data 676, 0x0000e76c
.data 677, 0x0000e610
.data 678, 0x0000e4aa
.data 679, 0x0000e33c
.data 680, 0x0000e1c6
.data 681, 0x0000e046
.data 682, 0x0000debe
.data 683, 0x0000dd2d
.data 684, 0x0000db94
.data 685, 0x0000d9f2
.data 686, 0x0000d848
.data 687, 0x0000d696
.data 688, 0x0000d4db
.data 689, 0x0000d318
.data 690, 0x0000d14d
.data 691, 0x0000cf7a
.data 692, 0x0000cd9f
.data 693, 0x0000cbbc
.data 694, 0x0000c9d1
.data 695, 0x0000c7de
.data 696, 0x0000c5e4
.data 697, 0x0000c3e2
.data 698, 0x0000c1d8
.data 699, 0x0000bfc7
.data 700, 0x0000bdaf
.data 701, 0x0000bb8f
.data 702, 0x0000b968
.data 703, 0x0000b73a
.data 704, 0x0000b505
.data 705, 0x0000b2c9
.data 706, 0x0000b086
.data 707, 0x0000ae3c
.data 708, 0x0000abeb
.data 709, 0x0000a994
.data 710, 0x0000a736
.data 711, 0x0000a4d2
.data 712, 0x0000a268
.data 713, 0x00009ff7
.data 714, 0x00009d80
.data 715, 0x00009b03
.data 716, 0x00009880
.data 717, 0x000095f7
.data 718, 0x00009368
.data 719, 0x000090d4
.data 720, 0x00008e3a
.data 721, 0x00008b9a
.data 722, 0x000088f6
.data 723, 0x0000864c
.data 724, 0x0000839c
.data 725, 0x000080e8
.data 726, 0x00007e2f
.data 727, 0x00007b70
.data 728, 0x000078ad
.data 729, 0x000075e6
.data 730, 0x0000731a
.data 731, 0x00007049
.data 732, 0x00006d74
.data 733, 0x00006a9b
.data 734, 0x000067be
.data 735, 0x000064dd
.data 736, 0x000061f8
.data 737, 0x00005f0f
.data 738, 0x00005c22
.data 739, 0x00005932
.data 740, 0x0000563e
.data 741, 0x00005348
.data 742, 0x0000504d
.data 743, 0x00004d50
.data 744, 0x00004a50
.data 745, 0x0000474d
.data 746, 0x00004447
.data 747, 0x0000413f
.data 748, 0x00003e34
.data 749, 0x00003b27
.data 750, 0x00003817
.data 751, 0x00003505
.data 752, 0x000031f1
.data 753, 0x00002edc
.data 754, 0x00002bc4
.data 755, 0x000028ab
.data 756, 0x00002590
.data 757, 0x00002274
.data 758, 0x00001f56
.data 759, 0x00001c38
.data 760, 0x00001918
.data 761, 0x000015f7
.data 762, 0x000012d5
.data 763, 0x00000fb3
.data 764, 0x00000c90
.data 765, 0x0000096c
.data 766, 0x00000648
.data 767, 0x00000324
.data 768, 0x00000000
.data 769, 0xfffffcdc
.data 770, 0xfffff9b8
.data 771, 0xfffff694
.data 772, 0xfffff370
.data 773, 0xfffff04d
.data 774, 0xffffed2b
.data 775, 0xffffea09
.data 776, 0xffffe6e8
.data 777, 0xffffe3c8
.data 778, 0xffffe0aa
.data 779, 0xffffdd8c
.data 780, 0xffffda70
.data 781, 0xffffd755
.data 782, 0xffffd43c
.data 783, 0xffffd124
.data 784, 0xffffce0f
.data 785, 0xffffcafb
.data 786, 0xffffc7e9
.data 787, 0xffffc4d9
.data 788, 0xffffc1cc
.data 789, 0xffffbec1
.data 790, 0xffffbbb9
.data 791, 0xffffb8b3
.data 792, 0xffffb5b0
.data 793, 0xffffb2b0
.data 794, 0xffffafb3
.data 795, 0xffffacb8
.data 796, 0xffffa9c2
.data 797, 0xffffa6ce
.data 798, 0xffffa3de
.data 799, 0xffffa0f1
.data 800, 0xffff9e08
.data 801, 0xffff9b23
.data 802, 0xffff9842
.data 803, 0xffff9565
.data 804, 0xffff928c
.data 805, 0xffff8fb7
.data 806, 0xffff8ce6
.data 807, 0xffff8a1a
.data 808, 0xffff8753
.data 809, 0xffff8490
.data 810, 0xffff81d1
.data 811, 0xffff7f18
.data 812, 0xffff7c64
.data 813, 0xffff79b4
.data 814, 0xffff770a
.data 815, 0xffff7466
.data 816, 0xffff71c6
.data 817, 0xffff6f2c
.data 818, 0xffff6c98
.data 819, 0xffff6a09
.data 820, 0xffff6780
.data 821, 0xffff64fd
.data 822, 0xffff6280
.data 823, 0xffff6009
.data 824, 0xffff5d98
.data 825, 0xffff5b2e
.data 826, 0xffff58ca
.data 827, 0xffff566c
.data 828, 0xffff5415
.data 829, 0xffff51c4
.data 830, 0xffff4f7a
.data 831, 0xffff4d37
.data 832, 0xffff4afb
.data 833, 0xffff48c6
.data 834, 0xffff4698
.data 835, 0xffff4471
.data 836, 0xffff4251
.data 837, 0xffff4039
.data 838, 0xffff3e28
.data 839, 0xffff3c1e
.data 840, 0xffff3a1c
.data 841, 0xffff3822
.data 842, 0xffff362f
.data 843, 0xffff3444
.data 844, 0xffff3261
.data 845, 0xffff3086
.data 846, 0xffff2eb3
.data 847, 0xffff2ce8
.data 848, 0xffff2b25
.data 849, 0xffff296a
.data 850, 0xffff27b8
.data 851, 0xffff260e
.data 852, 0xffff246c
.data 853, 0xffff22d3
.data 854, 0xffff2142
.data 855, 0xffff1fba
.data 856, 0xffff1e3a
.data 857, 0xffff1cc4
.data 858, 0xffff1b56
.data 859, 0xffff19f0
.data 860, 0xffff1894
.data 861, 0xffff1741
.data 862, 0xffff15f6
.data 863, 0xffff14b5
.data 864, 0xffff137d
.data 865, 0xffff124d
.data 866, 0xffff1127
.data 867, 0xffff100b
.data 868, 0xffff0ef7
.data 869, 0xffff0ded
.data 870, 0xffff0cec
.data 871, 0xffff0bf4
.data 872, 0xffff0b06
.data 873, 0xffff0a21
.data 874, 0xffff0946
.data 875, 0xffff0874
.data 876, 0xffff07ac
.data 877, 0xffff06ed
.data 878, 0xffff0638
.data 879, 0xffff058d
.data 880, 0xffff04eb
.data 881, 0xffff0453
.data 882, 0xffff03c5
.data 883, 0xffff0340
.data 884, 0xffff02c5
.data 885, 0xffff0254
.data 886, 0xffff01ed
.data 887, 0xffff018f
.data 888, 0xffff013c
.data 889, 0xffff00f2
.data 890, 0xffff00b2
.data 891, 0xffff007b
.data 892, 0xffff004f
.data 893, 0xffff002c
.data 894, 0xffff0014
.data 895, 0xffff0005
.data 896, 0xffff0000
.data 897, 0xffff0005
.data 898, 0xffff0014
.data 899, 0xffff002c
.data 900, 0xffff004f
.data 901, 0xffff007b
.data 902, 0xffff00b2
.data 903, 0xffff00f2
.data 904, 0xffff013c
.data 905, 0xffff018f
.data 906, 0xffff01ed
.data 907, 0xffff0254
.data 908, 0xffff02c5
.data 909, 0xffff0340
.data 910, 0xffff03c5
.data 911, 0xffff0453
.data 912, 0xffff04eb
.data 913, 0xffff058d
.data 914, 0xffff0638
.data 915, 0xffff06ed
.data 916, 0xffff07ac
.data 917, 0xffff0874
.data 918, 0xffff0946
.data 919, 0xffff0a21
.data 920, 0xffff0b06
.data 921, 0xffff0bf4
.data 922, 0xffff0cec
.data 923, 0xffff0ded
.data 924, 0xffff0ef7
.data 925, 0xffff100b
.data 926, 0xffff1127
.data 927, 0xffff124d
.data 928, 0xffff137d
.data 929, 0xffff14b5
.data 930, 0xffff15f6
.data 931, 0xffff1741
.data 932, 0xffff1894
.data 933, 0xffff19f0
.data 934, 0xffff1b56
.data 935, 0xffff1cc4
.data 936, 0xffff1e3a
.data 937, 0xffff1fba
.data 938, 0xffff2142
.data 939, 0xffff22d3
.data 940, 0xffff246c
.data 941, 0xffff260e
.data 942, 0xffff27b8
.data 943, 0xffff296a
.data 944, 0xffff2b25
.data 945, 0xffff2ce8
.data 946, 0xffff2eb3
.data 947, 0xffff3086
.data 948, 0xffff3261
.data 949, 0xffff3444
.data 950, 0xffff362f
.data 951, 0xffff3822
.data 952, 0xffff3a1c
.data 953, 0xffff3c1e
.data 954, 0xffff3e28
.data 955, 0xffff4039
.data 956, 0xffff4251
.data 957, 0xffff4471
.data 958, 0xffff4698
.data 959, 0xffff48c6
.data 960, 0xffff4afb
.data 961, 0xffff4d37
.data 962, 0xffff4f7a
.data 963, 0xffff51c4
.data 964, 0xffff5415
.data 965, 0xffff566c
.data 966, 0xffff58ca
.data 967, 0xffff5b2e
.data 968, 0xffff5d98
.data 969, 0xffff6009
.data 970, 0xffff6280
.data 971, 0xffff64fd
.data 972, 0xffff6780
.data 973, 0xffff6a09
.data 974, 0xffff6c98
.data 975, 0xffff6f2c
.data 976, 0xffff71c6
.data 977, 0xffff7466
.data 978, 0xffff770a
.data 979, 0xffff79b4
.data 980, 0xffff7c64
.data 981, 0xffff7f18
.data 982, 0xffff81d1
.data 983, 0xffff8490
.data 984, 0xffff8753
.data 985, 0xffff8a1a
.data 986, 0xffff8ce6
.data 987, 0xffff8fb7
.data 988, 0xffff928c
.data 989, 0xffff9565
.data 990, 0xffff9842
.data 991, 0xffff9b23
.data 992, 0xffff9e08
.data 993, 0xffffa0f1
.data 994, 0xffffa3de
.data 995, 0xffffa6ce
.data 996, 0xffffa9c2
.data 997, 0xffffacb8
.data 998, 0xffffafb3
.data 999, 0xffffb2b0
.data 1000, 0xffffb5b0
.data 1001, 0xffffb8b3
.data 1002, 0xffffbbb9
.data 1003, 0xffffbec1
.data 1004, 0xffffc1cc
.data 1005, 0xffffc4d9
.data 1006, 0xffffc7e9
.data 1007, 0xffffcafb
.data 1008, 0xffffce0f
.data 1009, 0xffffd124
.data 1010, 0xffffd43c
.data 1011, 0xffffd755
.data 1012, 0xffffda70
.data 1013, 0xffffdd8c
.data 1014, 0xffffe0aa
.data 1015, 0xffffe3c8
.data 1016, 0xffffe6e8
.data 1017, 0xffffea09
.data 1018, 0xffffed2b
.data 1019, 0xfffff04d
.data 1020, 0xfffff370
.data 1021, 0xfffff694
.data 1022, 0xfffff9b8
.data 1023, 0xfffffcdc
