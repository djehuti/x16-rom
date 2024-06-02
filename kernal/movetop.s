;----------------------------------------------------------------------
; movetop - Adjust bank allocation bitmap for rambks changes
;----------------------------------------------------------------------
; (C)2026 Ben Cox, License: 2-clause BSD

.include "regs.inc"
.include "io.inc"
.include "mac.inc"

.import rambks
.import mem_bank_bitmap, hw_bank_cnt

.export movetop

.segment "MOVETOP"

;---------------------------------------------------------------
; movetop
;
; Function:  Adjust the bank allocation bitmap when the number
;            of available RAM banks changes. Only modifies the
;            bits between the old and new values of rambks.
;
; Pass:      x    new number of RAM banks (0 means 256)
;
; Return:    rambks is updated to x
;            bitmap bits between old and new rambks are updated
;
; Affects:   a, x, y
;---------------------------------------------------------------
; Lookup tables for byte-aligned bitmap range operations.
; mask_lo[n] has bits n..7 set: the mask for the first byte
;   of a range starting at bit n within that byte.
; mask_hi[n] has bits 0..n set: the mask for the last byte
;   of a range ending at bit n within that byte.
mask_lo_tbl:
	.byte $FF, $FE, $FC, $F8, $F0, $E0, $C0, $80
mask_hi_tbl:
	.byte $01, $03, $07, $0F, $1F, $3F, $7F, $FF

movetop:
	lda ram_bank
	pha
	stz ram_bank
	PushW r0
	; Cap X at hw_bank_cnt (don't grow past hardware limit)
	lda hw_bank_cnt
	beq @no_cap         ; 0 means 256, no cap needed
	cpx hw_bank_cnt
	beq @no_cap
	bcc @no_cap         ; X <= hw_bank_cnt, ok
	ldx hw_bank_cnt     ; X > hw_bank_cnt, cap it
@no_cap:
	cpx rambks
	bne @changed        ; X != rambks, go change it
	jmp @done           ; X == rambks, nothing to do
@changed:
	; Determine direction, accounting for 0-means-256
	lda rambks
	beq @shrink         ; rambks=0 (256), any X != 0 means shrink
	cpx #0
	beq @grow           ; X=0 (256), rambks < 256 means grow
	cpx rambks
	bcc @shrink         ; X < rambks -> shrink (mark as allocated)
	; fall through to grow
@grow:
	; X > rambks: mark banks rambks..X-1 as free (clear bits)
	phx                       ; push new rambks
	dex                       ; hi = X-1 (wraps 0->255, correct)
	lda rambks                ; lo = old rambks
	jsr setup_range           ; Y=lo_byte, r0L=hi_byte, r0H=hi_bit, A=lo_mask
	cpy r0L
	bne @g_multi
	; Single byte: combine lo and hi masks, then clear
	ldx r0H
	and mask_hi_tbl,x
	eor #$ff
	and mem_bank_bitmap,y
	sta mem_bank_bitmap,y
	bra @set_rambks
@g_multi:
	; First byte: clear bits lo_bit..7
	eor #$ff
	and mem_bank_bitmap,y
	sta mem_bank_bitmap,y
	iny
@g_mid:
	cpy r0L
	beq @g_last
	lda #0                    ; clear entire byte
	sta mem_bank_bitmap,y
	iny
	bra @g_mid
@g_last:
	; Last byte: clear bits 0..hi_bit
	ldx r0H
	lda mask_hi_tbl,x
	eor #$ff
	and mem_bank_bitmap,y
	sta mem_bank_bitmap,y
	bra @set_rambks
@shrink:
	; X < rambks: mark banks X..rambks-1 as allocated (set bits)
	phx                       ; push new rambks
	txa                       ; lo = X (new rambks)
	ldx rambks
	dex                       ; hi = rambks-1 (wraps 0->255, correct)
	jsr setup_range           ; Y=lo_byte, r0L=hi_byte, r0H=hi_bit, A=lo_mask
	cpy r0L
	bne @s_multi
	; Single byte: combine lo and hi masks, then set
	ldx r0H
	and mask_hi_tbl,x
	ora mem_bank_bitmap,y
	sta mem_bank_bitmap,y
	bra @set_rambks
@s_multi:
	; First byte: set bits lo_bit..7
	ora mem_bank_bitmap,y
	sta mem_bank_bitmap,y
	iny
@s_mid:
	cpy r0L
	beq @s_last
	lda #$ff                  ; set entire byte
	sta mem_bank_bitmap,y
	iny
	bra @s_mid
@s_last:
	; Last byte: set bits 0..hi_bit
	ldx r0H
	lda mask_hi_tbl,x
	ora mem_bank_bitmap,y
	sta mem_bank_bitmap,y
@set_rambks:
	pla
	sta rambks
@done:
	PopW r0
	pla
	sta ram_bank
	rts

;---------------------------------------------------------------
; setup_range
;
; Function:  Compute byte indices and masks for a bit range
;            within the bank allocation bitmap.
;
; Pass:      a    lo (first bit index in range)
;            x    hi (last bit index in range, inclusive)
;
; Return:    y    lo_byte (byte index of first bit)
;            r0L  hi_byte (byte index of last bit)
;            r0H  hi_bit  (bit index within last byte)
;            a    lo_mask (mask_lo_tbl[lo & 7])
;
; Affects:   x
;---------------------------------------------------------------
setup_range:
	pha                       ; save lo
	txa
	lsr
	lsr
	lsr
	sta r0L                   ; r0L = hi >> 3 = hi_byte
	txa
	and #7
	sta r0H                   ; r0H = hi & 7 = hi_bit
	pla                       ; A = lo
	pha                       ; save lo again
	lsr
	lsr
	lsr
	tay                       ; Y = lo >> 3 = lo_byte
	pla                       ; A = lo
	and #7
	tax
	lda mask_lo_tbl,x         ; A = lo_mask
	rts
