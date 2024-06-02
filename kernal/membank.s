;----------------------------------------------------------------------
; Memory Bank allocator/deallocator, cooperating with MEMTOP
;----------------------------------------------------------------------
; (C)2026 Ben Cox, License: 2-clause BSD

.include "regs.inc"
.include "io.inc"
.include "mac.inc"

.import rambks
.import memory_copy

.import movetop
.export memory_bank_alloc, memory_bank_init, mem_bank_bitmap, hw_bank_cnt

.segment "KVARSB0"

mem_bank_bitmap:
	; This bitmap needs 256 bits, and is thus 32 bytes long.
	.res 32

hw_bank_cnt:
	.res 1		; Don't let rambks get bigger than this

.segment "MEMBANK"

;---------------------------------------------------------------
; memory_bank_init
;
; Sets up the bitmap before first use.
;---------------------------------------------------------------
memory_bank_init:
	lda ram_bank
	pha
	stz ram_bank
	lda rambks
	sta hw_bank_cnt
	lda #0
	ldy #$1f
:	sta mem_bank_bitmap,y
	dey
	bpl :-
	lda #%00000011     ; banks 0-1 always allocated
	sta mem_bank_bitmap
	; Mark banks above rambks as allocated
	ldx hw_bank_cnt
	beq @skip_mark      ; 0 = 256 banks, all exist
	stz rambks          ; pretend all 256 banks exist
	jsr movetop         ; shrink to actual count
@skip_mark:
	pla
	sta ram_bank
	rts

;---------------------------------------------------------------
; memory_bank_alloc
;
; Function:  Allocate, deallocate, or check RAM bank allocation
;            (for the bank at $A000-BFFF).
;
; Pass:      y    operation: 1: dealloc 2: alloc 3: copymap
;   When y=1 (op=dealloc):
;            x    bank to be deallocated
;   When y=2 (op=alloc):
;            <no other args>
;   When y=3 (op=copymap):
;            r1   address of destination buffer (yes r1)
;
; Return:
;            c    set on failure (and a=0), clear on ok
;   When y=1 (dealloc):
;            a    new value of rambks
;            Carry will be set (indicating failure) if bank was already free
;   When y=2 (alloc):
;            a    allocated bank (0=failure, with carry set)
;   When y=3 (copymap):
;            No other return value; a will be 0
;---------------------------------------------------------------
memory_bank_alloc:
	lda ram_bank
	pha
	stz ram_bank
	dey
	beq mem_bank_dealloc
	dey
	beq mem_bank_alloc
	dey
	bne mem_bank_fail
	jmp mem_bank_copymap
mem_bank_fail:
	pla
	sta ram_bank
	lda #0
	sec
	rts
mem_bank_success:
	plx
	stx ram_bank
	clc           ; return with carry clear
	rts

; mem_bank_dealloc: called from memory_bank_alloc when y=1 (op=dealloc)
; x is the bank to deallocate
mem_bank_dealloc:
	; reject banks < 2 and banks >= hw_bank_cnt
	cpx #2
	bcc mem_bank_fail
	lda hw_bank_cnt
	beq @hw_ok          ; 0 = 256, all banks valid
	cpx hw_bank_cnt
	bcs mem_bank_fail   ; X >= hw_bank_cnt, invalid
@hw_ok:
	jsr mem_bank_computemask
	tax                       ; save mask in X
	PushB r0L                 ; (clobbers A)
	txa                       ; restore mask
	ldx mem_bank_bitmap,y
	stx r0L
	trb r0L
	bne :+
	PopB r0L
	bra mem_bank_fail
:	lda r0L               ; the bit was 1; we're good.
	sta mem_bank_bitmap,y ; store it back to the bitmap
	PopB r0L
	lda #0
	; Now we may have just deallocated the lowest-numbered
	; allocated bank, in which case we can bump rambks.
	; but the next one might have been already free, so call
	; first_allocated to set it correctly.
	jsr first_allocated  ; find first allocated bank
	bcs mem_bank_success ; can't find? don't touch rambks
	sta rambks           ; otherwise set rambks to it
	bra mem_bank_success

; mem_bank_alloc: called from memory_bank_alloc when y=2 (op=alloc)
mem_bank_alloc:
	PushW r0
	; Start scan from highest byte that could contain valid banks
	ldy #$1f
	lda hw_bank_cnt
	beq @byte_loop             ; 0 = 256 banks, scan all 32 bytes
	dea                        ; A = hw_bank_cnt - 1 (highest valid bank)
	lsr
	lsr
	lsr
	tay                        ; Y = byte index of highest valid bank
@byte_loop:
	lda mem_bank_bitmap,y      ; load that byte
	cmp #%11111111             ; is it all allocated?
	bne @find_bit              ; no! let's go find a free bit.
	dey                        ; try the previous byte
	bne @byte_loop             ; skip the load/compare for byte 0
@find_bit:
	tya                        ; do some math on the byte index
	asl                        ; (multiply it by 8)
	asl
	asl
	ora #%00000111             ; and add 7 - this is the bank index we're testing
	sta r0L                    ; store it in r0L
	lda #%10000000             ; start the mask (in A) with the MSB set
@bit_loop:
	ldx mem_bank_bitmap,y      ; tsb has no indexed addr mode; put the map byte
	stx r0H                    ; in r0H temporarily
	tsb r0H  			       ; test&set that bit
	beq @found                 ; it was 0: found one
	dec r0L                    ; else decrement the bank index (r0L)
	lsr                        ; shift the mask bit right by one
	bne @bit_loop              ; loop if there are still more bits to test
@bank_reject:
	PopW r0                    ; fail out.
	bra mem_bank_fail
@found:
	; Validate: bank must be < hw_bank_cnt (unless hw_bank_cnt=0 meaning 256)
	lda hw_bank_cnt
	beq @bank_ok               ; 0 = 256, all valid
	lda r0L
	cmp hw_bank_cnt            ; r0L >= hw_bank_cnt?
	bcs @bank_reject           ; yes, non-existent bank
@bank_ok:
	lda r0H                    ; Put the map byte (r0H) back into
	sta mem_bank_bitmap,y      ; the bitmap.
	jsr first_allocated	   ; adjust rambks?
	bcs :+                     ; failure, nope
	sta rambks
:	ldx r0L                    ; Grab the index from r0L before we restore it
	PopW r0                    ; (this destroys A so we put it in x for a sec)
	txa                        ; move the index to A
	jmp mem_bank_success

; mem_bank_copymap: called from memory_bank_alloc when y=3 (op=copymap)
; Copies the 32-byte bank bitmap to the address in r1.
; r1 must point below $A000 (i.e. r1H < $A0).
mem_bank_copymap:
	lda r1H                    ; only copy out to low ram
	cmp #$a0
	bcc :+
	jmp mem_bank_fail
:	PushW r0
	PushW r2
	lda #<mem_bank_bitmap
	sta r0L
	lda #>mem_bank_bitmap
	sta r0H
	lda #$20
	sta r2L
	stz r2H
	jsr memory_copy
	PopW r2
	PopW r0
	jmp mem_bank_success

;---------------------------------------------------------------
; mem_bank_computemask
;
; Function:  Compute a byte offset and bit mask within a bitmap
;
; Pass:      x    bit index
;
; Return:    a    bit mask for Nth bit
;            y    byte index within bitmap
; Affects:   x    is set to 0
;---------------------------------------------------------------
mem_bank_computemask:
	txa                 ; x holds the bit index argument
	lsr                 ; divide it by 8
	lsr
	lsr
	tay                 ; giving the byte index within the map
	txa
	and #7              ; remainder (index % 8)
	tax                 ; is how many times to shift a 1 left
	lda #%00000001
	bra @test
:	asl                 ; shift left and go again
@test:	dex                 ; when x wraps to $FF, N is set
	bpl :-              ; loop while x >= 0
	rts

first_allocated:
	; return the number of the lowest-numbered allocated bank
	; in A (other than 0 or 1). Carry clear on success, set if
	; none found (A=0).
	; NOTE: assumes ram_bank is already 0 (called from bankalloc).
	lda mem_bank_bitmap         ; check byte 0 (banks 0-7)
	and #%11111100              ; mask out banks 0 and 1
	bne @found_y0               ; has an allocated bank >= 2
	ldy #1
@scan:
	lda mem_bank_bitmap,y       ; check next byte
	bne @found                  ; any bit set = found one
	iny
	cpy #32
	bne @scan
	; not found
	lda #0
	sec
	rts
@found_y0:
	ldy #0
@found:
	; A = bitmap byte with at least one set bit, Y = byte index.
	; Find the lowest set bit. Bank number = Y*8 + bit position.
	pha                         ; save byte value
	tya
	asl
	asl
	asl
	tax                         ; X = Y*8 = base bank number
	pla                         ; restore byte value
@bit:
	lsr                         ; shift out lowest bit
	bcs @done                   ; carry set = this is the one
	inx
	bra @bit
@done:
	txa                         ; A = bank number
	clc
	rts
