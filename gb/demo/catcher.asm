; Star Catcher: a small original game for the FPGA console (gb/). RGBDS 0.9 source.
;
;   d-pad left/right  move the ship          Start  begin / restart
;   catch falling stars (+1), dodge rocks (3 hearts), the high score is kept in
;   battery-backed cartridge RAM (MBC1 + RAM), so it survives a reset on a real cartridge.
;
; It exercises most of the console: background map + vertical scroll, window (status bar),
; 9 sprites with OAM DMA from HRAM, VBlank and timer-free main loop with HALT, joypad,
; all four sound channels (music on ch2 + ch3 wave, effects on ch1 sweep and ch4 noise),
; MBC1 RAM enable and cartridge RAM.
;
; Copyright (c) 2026 Joseph Fong. MIT licence (see ../README.md). All graphics and music are
; original (gfx.py, the tables below). No boot ROM logo: the header's logo area stays empty.

INCLUDE "hw.inc"

DEF PLAYER_Y   EQU 120              ; screen y of the ship
DEF NOBJ       EQU 8                ; falling things
DEF STATUS_Y   EQU 136              ; window (status bar) top line

; tile numbers (gfx.inc)
DEF T_SHIP  EQU 4
DEF T_STAR  EQU 5
DEF T_ROCK  EQU 6
DEF T_HEART EQU 7
DEF T_DIGIT EQU 16

; text: characters -> tile numbers
CHARMAP " ", 0
CHARMAP "0", 16
CHARMAP "1", 17
CHARMAP "2", 18
CHARMAP "3", 19
CHARMAP "4", 20
CHARMAP "5", 21
CHARMAP "6", 22
CHARMAP "7", 23
CHARMAP "8", 24
CHARMAP "9", 25
CHARMAP "-", 26
CHARMAP "!", 27
CHARMAP ":", 28
CHARMAP "A", 32
CHARMAP "B", 33
CHARMAP "C", 34
CHARMAP "D", 35
CHARMAP "E", 36
CHARMAP "F", 37
CHARMAP "G", 38
CHARMAP "H", 39
CHARMAP "I", 40
CHARMAP "J", 41
CHARMAP "K", 42
CHARMAP "L", 43
CHARMAP "M", 44
CHARMAP "N", 45
CHARMAP "O", 46
CHARMAP "P", 47
CHARMAP "Q", 48
CHARMAP "R", 49
CHARMAP "S", 50
CHARMAP "T", 51
CHARMAP "U", 52
CHARMAP "V", 53
CHARMAP "W", 54
CHARMAP "X", 55
CHARMAP "Y", 56
CHARMAP "Z", 57
CHARMAP "@", 7                      ; heart

; ---------------------------------------------------------------------------------------------
SECTION "rst_vblank", ROM0[$40]
    jp VBlank

SECTION "header", ROM0[$100]
    nop
    jp Start
    ds $150 - @, 0                  ; header: filled in by rgbfix (title, type, checksums)

; ---------------------------------------------------------------------------------------------
SECTION "main", ROM0[$150]
Start:
    di
    ld sp, $E000
    call LcdOff

    ; copy the OAM DMA routine to HRAM
    ld hl, DmaCode
    ld de, hDma
    ld c, DmaCodeEnd - DmaCode
.dma
    ld a, [hl+]
    ld [de], a
    inc de
    dec c
    jr nz, .dma

    ; tiles to $8000
    ld hl, TileData
    ld de, $8000
    ld bc, TileDataEnd - TileData
    call Copy

    ; clear WRAM variables and shadow OAM
    ld hl, wStart
    ld bc, wEnd - wStart
    xor a
    call Fill
    ld a, $5A
    ld [wSeed], a

    ; sound on, both speakers, full volume
    ld a, $80
    ldh [rNR52], a
    ld a, $77
    ldh [rNR50], a
    ld a, $FF
    ldh [rNR51], a
    call WaveInit

    ; palettes: colour 0 = black sky, 3 = white
    ld a, %00011011
    ldh [rBGP], a
    ldh [rOBP0], a
    ld a, %00100111
    ldh [rOBP1], a

    ; window = status bar on the bottom 8 lines
    ld a, STATUS_Y
    ldh [rWY], a
    ld a, 7
    ldh [rWX], a

    call LoadHigh
    call EnterTitle

    ld a, IEF_VBLANK
    ldh [rIE], a
    xor a
    ldh [rIF], a
    ei

MainLoop:
    call WaitFrame
    call ReadJoy
    call Music
    ld a, [wState]
    cp ST_TITLE
    jp z, Title
    cp ST_PLAY
    jp z, Play
    jp Over

DEF ST_TITLE EQU 0
DEF ST_PLAY  EQU 1
DEF ST_OVER  EQU 2

; ---------------------------------------------------------------------------------------------
; title
EnterTitle:
    call LcdOff
    call Starfield
    xor a
    ldh [rSCY], a
    ld [wScy], a
    ld hl, TxtTitle
    ld de, $9800 + 5 * 32 + 4
    call Text
    ld hl, TxtPress
    ld de, $9800 + 10 * 32 + 4
    call Text
    ld hl, TxtHelp
    ld de, $9800 + 13 * 32 + 2
    call Text
    ld hl, TxtHelp2
    ld de, $9800 + 14 * 32 + 2
    call Text
    call StatusBar
    call ClearOam
    ld a, ST_TITLE
    ld [wState], a
    jp LcdOnGame

Title:
    ld hl, wFrame
    inc [hl]
    ld a, [hl]
    ld hl, wShadowOam                ; ship bobbing in the middle
    and $10
    rrca
    rrca
    rrca
    add 16 + 64
    ld [hl+], a
    ld a, 8 + 76
    ld [hl+], a
    ld a, T_SHIP
    ld [hl+], a
    xor a
    ld [hl], a
    ldh a, [hJoyNew]
    and PAD_START
    jp z, MainLoop
    ; start: seed the random numbers from the frame counter and DIV
    ldh a, [rDIV]
    ld b, a
    ld a, [wFrame]
    xor b
    or 1
    ld [wSeed], a
    call EnterPlay
    jp MainLoop

; ---------------------------------------------------------------------------------------------
; play
EnterPlay:
    call LcdOff
    call Starfield
    xor a
    ld [wScore], a
    ld [wScore + 1], a
    ld [wFlash], a
    ld [wSpawn], a
    ld hl, wKind
    ld c, NOBJ
.clr
    ld [hl+], a
    dec c
    jr nz, .clr
    ld a, 3
    ld [wLives], a
    ld a, 76
    ld [wPx], a
    call StatusBar
    call ClearOam
    ld a, ST_PLAY
    ld [wState], a
    jp LcdOnGame

Play:
    ld hl, wFrame
    inc [hl]
    ; scroll the stars down one line every other frame
    ld a, [hl]
    and 1
    jr z, .noscroll
    ld hl, wScy
    dec [hl]
.noscroll
    ; move the ship
    ldh a, [hJoy]
    ld b, a
    ld a, [wPx]
    bit PADB_LEFT, b
    jr z, .nl
    cp 10
    jr c, .nl
    sub 2
.nl
    bit PADB_RIGHT, b
    jr z, .nr
    cp 150
    jr nc, .nr
    add 2
.nr
    ld [wPx], a

    ; spawn
    ld hl, wSpawn
    ld a, [hl]
    or a
    jr z, .spawn
    dec [hl]
    jr .moved
.spawn
    call SpawnRate
    ld [wSpawn], a
    call Spawn
.moved
    call MoveObjects
    ld a, [wFlash]
    or a
    jr z, .nf
    dec a
    ld [wFlash], a
.nf
    call DrawSprites
    ld a, [wLives]
    or a
    jp nz, MainLoop
    ; game over
    call SfxOver
    call SaveHigh
    call LcdOff
    ld a, [wScy]
    ldh [rSCY], a
    ; "GAME OVER" on the row in the middle of the visible screen
    srl a
    srl a
    srl a
    add 8
    and 31
    ld l, a
    ld h, 0
    add hl, hl
    add hl, hl
    add hl, hl
    add hl, hl
    add hl, hl
    ld de, $9800 + 5
    add hl, de
    ld d, h
    ld e, l
    ld hl, TxtOver
    call Text
    call StatusBar
    ld a, ST_OVER
    ld [wState], a
    ld a, 60
    ld [wFlash], a
    call LcdOnGame
    jp MainLoop

Over:
    call DrawSprites
    ld a, [wFlash]                   ; ignore Start for a second
    or a
    jr z, .ok
    dec a
    ld [wFlash], a
    jp MainLoop
.ok
    ldh a, [hJoyNew]
    and PAD_START
    jp z, MainLoop
    call EnterTitle
    jp MainLoop

; frames between spawns: 28, faster as the score grows (min 12)
SpawnRate:
    ld a, [wScore + 1]
    or a
    ld a, 12
    ret nz
    ld a, [wScore]
    swap a
    and $0F                          ; tens
    add a
    ld b, a
    ld a, 28
    sub b
    cp 12
    ret nc
    ld a, 12
    ret

Spawn:
    ld hl, wKind
    ld c, 0
.find
    ld a, [hl]
    or a
    jr z, .free
    inc hl
    inc c
    ld a, c
    cp NOBJ
    jr nz, .find
    ret
.free
    call Rand
    and 3
    ld a, 1                          ; star
    jr nz, .kind
    inc a                            ; rock 1 in 4
.kind
    ld [hl], a
    ld b, 0
    ld hl, wOy
    add hl, bc
    ld [hl], 0
    call Rand
    and $7F
    ld d, a
    call Rand
    and $0F
    add d
    add 12                           ; 12..154
    cp 150
    jr c, .x
    ld a, 150
.x
    ld hl, wOx
    add hl, bc
    ld [hl], a
    ret

; move falling things, catch and hit tests
MoveObjects:
    ld c, 0
.loop
    ld b, 0
    ld hl, wKind
    add hl, bc
    ld a, [hl]
    or a
    jp z, .next
    ld e, a                          ; kind
    ; speed: 1, 2 once the score reaches 20
    ld a, [wScore + 1]
    or a
    ld d, 2
    jr nz, .sp
    ld a, [wScore]
    cp $20
    jr nc, .sp
    ld d, 1
.sp
    ld hl, wOy
    add hl, bc
    ld a, [hl]
    add d
    ld [hl], a
    cp STATUS_Y - 7                  ; 8 lines tall: gone before it reaches the status bar
    jr c, .onscreen
    ld hl, wKind                     ; fell off the bottom
    add hl, bc
    ld [hl], 0
    jr .next
.onscreen
    ; |y - PLAYER_Y| < 7 and |x - px| < 8 ?
    sub PLAYER_Y
    jr nc, .dy
    cpl
    inc a
.dy
    cp 7
    jr nc, .next
    ld hl, wOx
    add hl, bc
    ld a, [wPx]
    sub [hl]
    jr nc, .dx
    cpl
    inc a
.dx
    cp 8
    jr nc, .next
    ; touched
    ld hl, wKind
    add hl, bc
    ld [hl], 0
    ld a, e
    cp 1
    jr nz, .rock
    call AddPoint
    call SfxCatch
    jr .next
.rock
    ld a, [wFlash]                   ; still blinking from the last hit: no damage
    or a
    jr nz, .next
    ld hl, wLives
    dec [hl]
    ld a, 60
    ld [wFlash], a
    call SfxHit
.next
    inc c
    ld a, c
    cp NOBJ
    jp nz, .loop
    ret

AddPoint:
    ld a, [wScore]
    add 1
    daa
    ld [wScore], a
    ld a, [wScore + 1]
    adc 0
    daa
    ld [wScore + 1], a
    ret

; shadow OAM: ship (blinks after a hit), then the falling things
DrawSprites:
    ld hl, wShadowOam
    ld a, [wFlash]
    and 4
    jr nz, .hide
    ld a, [wState]
    cp ST_OVER
    jr z, .hide
    ld a, PLAYER_Y + 16
    jr .y
.hide
    xor a
.y
    ld [hl+], a
    ld a, [wPx]
    add 8
    ld [hl+], a
    ld a, T_SHIP
    ld [hl+], a
    xor a
    ld [hl+], a
    ld c, 0
.loop
    ld b, 0
    push hl
    ld hl, wKind
    add hl, bc
    ld a, [hl]
    ld e, a
    ld hl, wOy
    add hl, bc
    ld d, [hl]
    ld hl, wOx
    add hl, bc
    ld a, [hl]
    pop hl
    ld b, a                          ; x
    ld a, e
    or a
    jr nz, .show
    ld [hl+], a                      ; y = 0: hidden
    inc hl
    inc hl
    inc hl
    jr .next
.show
    ld a, d
    add 16
    ld [hl+], a
    ld a, b
    add 8
    ld [hl+], a
    ld a, e
    cp 1
    ld a, T_STAR
    jr z, .t
    ld a, T_ROCK
.t
    ld [hl+], a
    ld a, e
    cp 1
    ld a, 0
    jr z, .p
    ld a, $10                        ; rocks use OBP1
.p
    ld [hl+], a
.next
    inc c
    ld a, c
    cp NOBJ
    jr nz, .loop
    ret

ClearOam:
    ld hl, wShadowOam
    ld bc, 160
    xor a
    jp Fill

; ---------------------------------------------------------------------------------------------
; screen helpers (LCD off)
LcdOff:
    ldh a, [rLCDC]
    bit 7, a
    ret z
.wait
    ldh a, [rLY]
    cp 144
    jr c, .wait
    xor a
    ldh [rLCDC], a
    ret

LcdOnGame:
    ld a, LCDCF_ON | LCDCF_WIN9C00 | LCDCF_WINON | LCDCF_BG8000 | LCDCF_OBJON | LCDCF_BGON
    ldh [rLCDC], a
    ret

; fill the 32x32 background map with a random starfield
Starfield:
    ld hl, $9800
    ld bc, 32 * 32
.loop
    call Rand
    ld d, a
    and %00111000
    jr z, .star
    xor a
    jr .put
.star
    ld a, d
    and 3
    jr nz, .put
    inc a
.put
    ld [hl+], a
    dec bc
    ld a, b
    or c
    jr nz, .loop
    ret

; status bar in the window map: SCORE0000 HI0000 @@@
StatusBar:
    ld hl, TxtStatus
    ld de, $9C00
    call Text
    jp StatusNumbers

StatusNumbers:
    ld hl, $9C00 + 5
    ld a, [wScore + 1]
    call PutBcd
    ld a, [wScore]
    call PutBcd
    ld hl, $9C00 + 12
    ld a, [wHigh + 1]
    call PutBcd
    ld a, [wHigh]
    call PutBcd
    ld hl, $9C00 + 17
    ld a, [wLives]
    ld b, a
    ld c, 3
.h
    ld a, b
    or a
    ld a, 0
    jr z, .e
    dec b
    ld a, T_HEART
.e
    ld [hl+], a
    dec c
    jr nz, .h
    ret

PutBcd:
    ld b, a
    swap a
    and $0F
    add T_DIGIT
    ld [hl+], a
    ld a, b
    and $0F
    add T_DIGIT
    ld [hl+], a
    ret

; hl = zero-terminated text, de = map address
Text:
    ld a, [hl+]
    cp $FF
    ret z
    ld [de], a
    inc de
    jr Text

; ---------------------------------------------------------------------------------------------
; high score in cartridge RAM ("JF", low BCD, high BCD)
LoadHigh:
    ld a, $0A
    ld [$0000], a                    ; MBC1: RAM on
    ld a, [$A000]
    cp $4A
    jr nz, .none
    ld a, [$A001]
    cp $46
    jr nz, .none
    ld a, [$A002]
    ld [wHigh], a
    ld a, [$A003]
    ld [wHigh + 1], a
    jr .off
.none
    xor a
    ld [wHigh], a
    ld [wHigh + 1], a
.off
    xor a
    ld [$0000], a                    ; RAM off
    ret

SaveHigh:
    ld a, [wScore + 1]
    ld b, a
    ld a, [wHigh + 1]
    cp b
    jr c, .new
    ret nz
    ld a, [wScore]
    ld b, a
    ld a, [wHigh]
    cp b
    ret nc
.new
    ld a, [wScore]
    ld [wHigh], a
    ld a, [wScore + 1]
    ld [wHigh + 1], a
    ld a, $0A
    ld [$0000], a
    ld a, $4A
    ld [$A000], a
    ld a, $46
    ld [$A001], a
    ld a, [wHigh]
    ld [$A002], a
    ld a, [wHigh + 1]
    ld [$A003], a
    xor a
    ld [$0000], a
    ret

; ---------------------------------------------------------------------------------------------
; frame, joypad, random
WaitFrame:
    halt
    ldh a, [hVbl]
    or a
    jr z, WaitFrame
    xor a
    ldh [hVbl], a
    ret

; hJoy: 7 down 6 up 5 left 4 right 3 start 2 select 1 B 0 A; hJoyNew: just pressed
ReadJoy:
    ld a, $20                        ; P14 low: d-pad
    ldh [rP1], a
    ldh a, [rP1]
    ldh a, [rP1]
    cpl
    and $0F
    swap a
    ld b, a
    ld a, $10                        ; P15 low: buttons
    ldh [rP1], a
    ldh a, [rP1]
    ldh a, [rP1]
    ldh a, [rP1]
    ldh a, [rP1]
    cpl
    and $0F
    or b
    ld b, a
    ld a, $30
    ldh [rP1], a
    ldh a, [hJoy]
    xor b
    and b
    ldh [hJoyNew], a
    ld a, b
    ldh [hJoy], a
    ret

Rand:
    push bc
    ld a, [wSeed]
    ld b, a
    add a
    add a
    add b
    add 37
    ld [wSeed], a
    ld b, a
    ld a, [wSeed + 1]
    rlca
    xor b
    ld [wSeed + 1], a
    pop bc
    ret

Copy:                                ; hl -> de, bc bytes
    ld a, [hl+]
    ld [de], a
    inc de
    dec bc
    ld a, b
    or c
    jr nz, Copy
    ret

Fill:                                ; a -> hl, bc bytes
    ld d, a
.l
    ld a, d
    ld [hl+], a
    dec bc
    ld a, b
    or c
    jr nz, .l
    ret

; ---------------------------------------------------------------------------------------------
; VBlank: sprites, scroll, status numbers
VBlank:
    push af
    push bc
    push de
    push hl
    ld a, HIGH(wShadowOam)
    call hDma
    ld a, [wScy]
    ldh [rSCY], a
    call StatusNumbers
    ld a, 1
    ldh [hVbl], a
    pop hl
    pop de
    pop bc
    pop af
    reti

DmaCode:
    ldh [rDMA], a
    ld a, 40
.w
    dec a
    jr nz, .w
    ret
DmaCodeEnd:

; ---------------------------------------------------------------------------------------------
; sound: effects on ch1 (sweep) and ch4 (noise), music on ch2 (melody) and ch3 (bass)
SfxCatch:
    ld a, $16                        ; sweep up, step 1, shift 6
    ldh [rNR10], a
    ld a, $80                        ; 50 % duty
    ldh [rNR11], a
    ld a, $F2                        ; loud, fading
    ldh [rNR12], a
    ld a, LOW(1750)
    ldh [rNR13], a
    ld a, $80 | HIGH(1750)
    ldh [rNR14], a
    ret

SfxHit:
    ld a, $3F
    ldh [rNR41], a
    ld a, $F3
    ldh [rNR42], a
    ld a, $64
    ldh [rNR43], a
    ld a, $80
    ldh [rNR44], a
    ret

SfxOver:
    ld a, $7F                        ; sweep down, slow
    ldh [rNR10], a
    ld a, $40
    ldh [rNR11], a
    ld a, $F7
    ldh [rNR12], a
    ld a, LOW(1900)
    ldh [rNR13], a
    ld a, $80 | HIGH(1900)
    ldh [rNR14], a
    ret

WaveInit:
    xor a
    ldh [rNR30], a                   ; DAC off while writing wave RAM
    ld hl, WaveTable
    ld de, $FF30
    ld c, 16
.l
    ld a, [hl+]
    ld [de], a
    inc de
    dec c
    jr nz, .l
    ld a, $80
    ldh [rNR30], a
    ret

; one step per frame: a note lasts 8 frames (melody) / 16 (bass); 0 = rest
Music:
    ld a, [wState]
    cp ST_OVER
    ret z
    ld hl, wMusT
    ld a, [hl]
    or a
    jr z, .step
    dec [hl]
    ret
.step
    ld [hl], 7
    ld a, [wMusI]
    inc a
    and 31
    ld [wMusI], a
    ld c, a
    ld b, 0
    ld hl, Melody
    add hl, bc
    add hl, bc
    ld a, [hl+]
    ld d, [hl]
    ld e, a
    ld a, d
    or e
    jr z, .bass
    ld a, $80
    ldh [rNR21], a
    ld a, $83                        ; quiet, short fade
    ldh [rNR22], a
    ld a, e
    ldh [rNR23], a
    ld a, d
    or $80
    ldh [rNR24], a
.bass
    ld a, c
    and 1
    ret nz
    srl c
    ld hl, Bass
    add hl, bc
    add hl, bc
    ld a, [hl+]
    ld d, [hl]
    ld e, a
    ld a, $40                        ; 50 % volume
    ldh [rNR32], a
    ld a, e
    ldh [rNR33], a
    ld a, d
    or $80
    ldh [rNR34], a
    ret

; period = 2048 - 131072 / f   (pulse);   2048 - 65536 / f  (wave)
MACRO SQ
    dw 2048 - 131072 / (\1)
ENDM
MACRO WV
    dw 2048 - 65536 / (\1)
ENDM
DEF C4 EQU 262
DEF D4 EQU 294
DEF E4 EQU 330
DEF G4 EQU 392
DEF A4 EQU 440
DEF C5 EQU 523
DEF D5 EQU 587
DEF E5 EQU 659
DEF G5 EQU 784

Melody:                              ; 32 steps, pentatonic, original
    SQ E5
    SQ G4
    SQ C5
    SQ G4
    SQ D5
    SQ G4
    SQ E5
    dw 0
    SQ G5
    SQ E5
    SQ D5
    SQ C5
    SQ A4
    SQ C5
    SQ D5
    dw 0
    SQ E5
    SQ G4
    SQ C5
    SQ G4
    SQ D5
    SQ E5
    SQ G5
    dw 0
    SQ A4
    SQ G4
    SQ E4
    SQ G4
    SQ C5
    dw 0
    SQ C5
    dw 0
Bass:                                ; 16 steps
    WV C4 / 2
    WV C4 / 2
    WV A4 / 4
    WV A4 / 4
    WV E4 / 2
    WV E4 / 2
    WV G4 / 4
    WV G4 / 4
    WV C4 / 2
    WV C4 / 2
    WV A4 / 4
    WV A4 / 4
    WV D4 / 2
    WV G4 / 4
    WV C4 / 2
    WV C4 / 2

WaveTable:                           ; soft triangle
    db $01, $23, $45, $67, $89, $AB, $CD, $EF, $FE, $DC, $BA, $98, $76, $54, $32, $10

TxtTitle:  db "STAR  CATCHER", $FF
TxtPress:  db "PRESS  START", $FF
TxtHelp:   db "CATCH THE STARS", $FF
TxtHelp2:  db "DODGE THE ROCKS", $FF
TxtStatus: db "SCORE0000 HI0000 @@@", $FF
TxtOver:   db "GAME  OVER", $FF

INCLUDE "gfx.inc"

; ---------------------------------------------------------------------------------------------
SECTION "shadow_oam", WRAM0, ALIGN[8]
wShadowOam: ds 160

SECTION "vars", WRAM0
wStart:
wState: db
wFrame: db
wSeed:  ds 2
wScy:   db
wPx:    db
wScore: ds 2                         ; BCD, low byte first
wHigh:  ds 2
wLives: db
wFlash: db
wSpawn: db
wKind:  ds NOBJ                      ; 0 none, 1 star, 2 rock
wOx:    ds NOBJ
wOy:    ds NOBJ
wMusT:  db
wMusI:  db
wEnd:

SECTION "hram", HRAM
hDma:    ds DmaCodeEnd - DmaCode
hVbl:    db
hJoy:    db
hJoyNew: db
