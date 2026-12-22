; A synthetic game frame, for timing a Z80 core on code shaped like a game's.
; Build with sjasmplus: sjasmplus --raw=game.bin game.asm
;
; Entry at 8000h with A = the kernel to run, 0 for the whole frame, and
; DE = the number of times to run it. HALTs when done.

            org     0x8000

SCREEN      equ     0x4000              ; 6144 bytes in the Spectrum's layout
BACK        equ     0xc000              ; linear 32-byte rows, 128 of them
NUMENT      equ     16
ENTSIZE     equ     12

start:      di
            ld      sp,0xbff0
            ld      (count),de
            ld      l,a
            ld      h,0
            add     hl,hl
            ld      de,kernels
            add     hl,de
            ld      e,(hl)
            inc     hl
            ld      d,(hl)
            ld      (kernel),de
            call    setup
.loop:      ld      hl,.next
            push    hl
            ld      hl,(kernel)
            jp      (hl)
.next:      ld      hl,(count)
            dec     hl
            ld      (count),hl
            ld      a,h
            or      l
            jr      nz,.loop
            halt

kernels:    dw      frame, tiles, sprites, entities, collide, blit, status, clear, shift

frame:      call    clear
            call    tiles
            call    entities
            call    sprites
            call    collide
            call    shift
            call    status
            jp      blit

; Tile map, 32 x 8 cells of 8 x 8 pixels, through a tile address table.
tiles:      ld      de,map
            ld      hl,BACK
            ld      c,8
.row:       ld      b,32
.cell:      push    bc
            push    hl
            ld      a,(de)
            inc     de
            push    de
            or      a
            jr      z,.skip
            ld      l,a
            ld      h,0
            add     hl,hl
            add     hl,hl
            add     hl,hl
            ld      bc,gfx
            add     hl,bc
            ex      de,hl
            pop     bc
            pop     hl
            push    hl
            push    bc
            ld      bc,32
            rept    7
            ld      a,(de)
            ld      (hl),a
            inc     de
            add     hl,bc
            endr
            ld      a,(de)
            ld      (hl),a
.skip:      pop     de
            pop     hl
            pop     bc
            inc     hl
            djnz    .cell
            ld      b,0
            push    bc
            ld      bc,7*32             ; seven more pixel rows down
            add     hl,bc
            pop     bc
            dec     c
            jr      nz,.row
            ret

; Masked 16 x 16 sprites, preshifted to 3 bytes, one per entity.
sprites:    ld      ix,ents
            ld      b,NUMENT
.next:      push    bc
            ld      a,(ix+3)            ; y
            ld      l,a
            ld      h,0
            rept    5
            add     hl,hl
            endr
            ld      a,(ix+1)            ; x
            rrca
            rrca
            rrca
            and     31
            add     a,l
            ld      l,a
            ld      a,h
            adc     a,BACK/256
            ld      h,a
            ld      a,(ix+1)
            and     6                   ; preshift 0, 2, 4 or 6 -> frame * 96
            ld      c,a
            add     a,a
            add     a,c                 ; * 3 -> * 6, then * 16
            ld      e,a
            ld      d,0
            ex      de,hl
            rept    4
            add     hl,hl
            endr
            ld      bc,sprite
            add     hl,bc
            ex      de,hl
            ld      b,16
.line:      push    bc
            rept    2
            ld      a,(de)
            and     (hl)
            inc     de
            ld      c,a
            ld      a,(de)
            or      c
            ld      (hl),a
            inc     de
            inc     l
            endr
            ld      a,(de)
            and     (hl)
            inc     de
            ld      c,a
            ld      a,(de)
            or      c
            ld      (hl),a
            inc     de
            ld      bc,30
            add     hl,bc
            pop     bc
            djnz    .line
            ld      bc,ENTSIZE
            add     ix,bc
            pop     bc
            djnz    .next
            ret

; Entity: 0 state, 1 x, 2 dx, 3 y, 4 dy, 5 timer, 6 anim, 7 hits, 8-9 speed.
entities:   ld      ix,ents
            ld      b,NUMENT
.next:      push    bc
            ld      a,(ix+0)
            add     a,a
            ld      e,a
            ld      d,0
            ld      hl,states
            add     hl,de
            ld      a,(hl)
            inc     hl
            ld      h,(hl)
            ld      l,a
            ld      de,.back
            push    de
            jp      (hl)
.back:      dec     (ix+5)
            jr      nz,.notimer
            call    random
            and     31
            or      16
            ld      (ix+5),a
            ld      a,(ix+0)
            inc     a
            cp      4
            jr      c,.setst
            xor     a
.setst:     ld      (ix+0),a
.notimer:   ld      a,(ix+6)
            inc     a
            and     7
            ld      (ix+6),a
            ld      bc,ENTSIZE
            add     ix,bc
            pop     bc
            djnz    .next
            ret

states:     dw      stmove, stchase, stsine, stmove

stmove:     ld      a,(ix+1)
            add     a,(ix+2)
            cp      232
            jr      c,.okx
            ld      a,(ix+2)
            neg
            ld      (ix+2),a
            ld      a,(ix+1)
.okx:       ld      (ix+1),a
            ld      a,(ix+3)
            add     a,(ix+4)
            cp      110
            jr      c,.oky
            ld      a,(ix+4)
            neg
            ld      (ix+4),a
            ld      a,(ix+3)
.oky:       ld      (ix+3),a
            ret

stchase:    ld      hl,player
            ld      a,(ix+1)
            cp      (hl)
            jr      z,.samex
            jr      nc,.left
            inc     (ix+1)
            jr      .samex
.left:      dec     (ix+1)
.samex:     inc     hl
            ld      a,(ix+3)
            cp      (hl)
            ret     z
            jr      nc,.up
            inc     (ix+3)
            ret
.up:        dec     (ix+3)
            ret

stsine:     ld      a,(ix+6)
            add     a,(ix+5)
            and     31
            ld      e,a
            ld      d,0
            ld      hl,sine
            add     hl,de
            ld      a,(hl)
            add     a,48
            ld      (ix+3),a
            ld      a,(ix+1)
            add     a,(ix+2)
            cp      232
            ret     nc
            ld      (ix+1),a
            ret

; 16-bit shift register.
random:     ld      hl,(seed)
            ld      a,h
            rrca
            ld      a,l
            rra
            xor     h
            ld      h,a
            ld      a,l
            rra
            ld      a,h
            rra
            xor     l
            ld      l,a
            xor     h
            ld      h,a
            ld      (seed),hl
            ld      a,l
            ret

; Bounding boxes, every pair.
collide:    ld      ix,ents
            ld      b,NUMENT-1
.outer:     push    bc
            push    ix
            pop     iy
            ld      de,ENTSIZE
.inner:     add     iy,de
            ld      a,(ix+1)
            sub     (iy+1)
            jr      nc,.posx
            neg
.posx:      cp      14
            jr      nc,.miss
            ld      a,(ix+3)
            sub     (iy+3)
            jp      p,.posy
            neg
.posy:      cp      14
            jr      nc,.miss
            inc     (ix+7)
            inc     (iy+7)
.miss:      djnz    .inner
            add     ix,de
            pop     bc
            djnz    .outer
            ret

; Back buffer to the screen layout, 128 lines with LDIR.
blit:       ld      hl,BACK
            ld      de,SCREEN
            ld      a,128
.line:      push    de
            ld      bc,32
            ldir
            pop     de
            inc     d                   ; next pixel line down
            ex      af,af'
            ld      a,d
            and     7
            jr      nz,.same
            ld      a,e
            add     a,32
            ld      e,a
            jr      c,.same
            ld      a,d
            sub     8
            ld      d,a
.same:      ex      af,af'
            dec     a
            jr      nz,.line
            ret

; Add to a BCD score, then draw its 8 digits.
status:     ld      hl,score+3
            ld      a,(hl)
            add     a,0x25
            daa
            ld      (hl),a
            ld      b,3
.carry:     dec     hl
            ld      a,(hl)
            adc     a,0
            daa
            ld      (hl),a
            djnz    .carry
            ld      hl,score
            ld      de,SCREEN+0x1000
            ld      b,4
.digits:    ld      a,(hl)
            rrca
            rrca
            rrca
            rrca
            call    digit
            ld      a,(hl)
            call    digit
            inc     hl
            djnz    .digits
            ret

digit:      push    hl
            push    bc
            push    de
            and     15
            add     a,a
            add     a,a
            add     a,a
            ld      c,a
            ld      b,0
            ld      hl,gfx+8
            add     hl,bc
            ld      b,8
.line:      ld      a,(hl)
            ld      (de),a
            inc     hl
            inc     d
            djnz    .line
            pop     de
            inc     e
            pop     bc
            pop     hl
            ret

; Clear the back buffer with PUSH.
clear:      ld      (.sp+1),sp
            ld      sp,BACK+4096
            ld      hl,0
            ld      b,128
.loop:      rept    16
            push    hl
            endr
            djnz    .loop
.sp:        ld      sp,0
            ret

; Shift a 24 x 16 pixel block right by a pixel at a time, 4 times.
shift:      ld      c,4
.again:     ld      hl,work
            ld      b,16
.line:      srl     (hl)
            inc     hl
            rr      (hl)
            inc     hl
            rr      (hl)
            jr      nc,.no
            dec     hl
            dec     hl
            set     7,(hl)
            inc     hl
            inc     hl
.no:        inc     hl
            djnz    .line
            dec     c
            jr      nz,.again
            ret

; Fill in the tile map, the graphics, the sprites and the entities.
setup:      ld      hl,0x1234
            ld      (seed),hl
            ld      hl,map
            ld      bc,256
.map:       push    hl
            call    random
            pop     hl
            and     15
            ld      (hl),a
            inc     hl
            dec     bc
            ld      a,b
            or      c
            jr      nz,.map
            ld      hl,gfx
            ld      bc,gfxend-gfx
.gfx:       push    hl
            call    random
            pop     hl
            ld      (hl),a
            inc     hl
            dec     bc
            ld      a,b
            or      c
            jr      nz,.gfx
            ld      ix,ents
            ld      b,NUMENT
.ent:       call    random
            and     3
            ld      (ix+0),a
            call    random
            and     127
            ld      (ix+1),a
            call    random
            and     3
            inc     a
            ld      (ix+2),a
            call    random
            and     63
            ld      (ix+3),a
            ld      (ix+4),1
            call    random
            and     31
            inc     a
            ld      (ix+5),a
            ld      (ix+6),0
            ld      (ix+7),0
            ld      de,ENTSIZE
            add     ix,de
            djnz    .ent
            ret

sine:       db      0,6,12,18,23,27,30,31,32,31,30,27,23,18,12,6
            db      0,-6,-12,-18,-23,-27,-30,-31,-32,-31,-30,-27,-23,-18,-12,-6
player:     db      120,60
score:      db      0,0,0,0
seed:       dw      0
count:      dw      0
kernel:     dw      0

            align   256
ents:       ds      NUMENT*ENTSIZE
            align   256
map:        ds      256
gfx:        ds      256                 ; 32 tiles, digits at 1..10
work:       ds      64
sprite:     ds      4*96
gfxend:
