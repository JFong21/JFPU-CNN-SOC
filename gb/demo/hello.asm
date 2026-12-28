; hello: a tiny test cartridge for the console (gb/). Sends a line of text out of the serial
; (link) port, then plays two steady tones: ch1 pulse at 131072 / (2048 - 1750) = 439.8 Hz
; and ch3 wave (a sine-like table) at 65536 / (2048 - 1949) = 662.0 Hz. The test bench checks
; the text and the two frequencies in the sound output. Copyright (c) 2026 Joseph Fong, MIT.

INCLUDE "hw.inc"
DEF rSB EQU $FF01
DEF rSC EQU $FF02

SECTION "header", ROM0[$100]
    nop
    jp Start
    ds $150 - @, 0

SECTION "main", ROM0[$150]
Start:
    di
    ld sp, $E000
    ld hl, Msg
.next
    ld a, [hl+]
    or a
    jr z, .sound
    ldh [rSB], a
    ld a, $81                        ; start, internal clock
    ldh [rSC], a
.wait
    ldh a, [rSC]
    bit 7, a
    jr nz, .wait
    jr .next
.sound
    ld a, $80
    ldh [rNR52], a
    ld a, $77
    ldh [rNR50], a
    ld a, $FF
    ldh [rNR51], a
    xor a
    ldh [rNR10], a                   ; no sweep
    ld a, $80
    ldh [rNR11], a                   ; 50 % duty
    ld a, $A0
    ldh [rNR12], a                   ; volume 10, no envelope
    ld a, LOW(1750)
    ldh [rNR13], a
    ld a, $80 | HIGH(1750)
    ldh [rNR14], a
    xor a
    ldh [rNR30], a
    ld hl, Wave
    ld de, $FF30
    ld c, 16
.w
    ld a, [hl+]
    ld [de], a
    inc de
    dec c
    jr nz, .w
    ld a, $80
    ldh [rNR30], a
    ld a, $20                        ; 100 %
    ldh [rNR32], a
    ld a, LOW(1949)
    ldh [rNR33], a
    ld a, $80 | HIGH(1949)
    ldh [rNR34], a
.forever
    halt                             ; IE = 0: HALT with nothing pending just waits forever
    jr .forever

Msg:  db "HELLO FROM THE FPGA CONSOLE\n", 0
Wave: db $89, $BC, $DE, $FF, $FF, $ED, $CB, $98, $76, $43, $21, $00, $00, $12, $34, $67
