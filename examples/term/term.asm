;----------------------------------------------------------------------------

; rutiny z Monitora
defc M_INKLAV   = 84A1h     ; test klavesnice s cakanim
defc M_INKEY    = 89C0h     ; test klavesnice bez cakani
defc M_PRTOUT	= 8500h     ; vypis znaku - kvoli zmazaniu obrazovky
defc M_WRCHAR	= 8584h     ; vypis jedneho znaku
defc M_TRANS	= 8C00h     ; rutina pre citanie z ROM Modulu
defc M_MONIT	= 8C40h     ; adresa pre navrat do Monitora

defc VRAM       = 0C000h     ; adresa VRAM

;----------------------------------------------------------------------------

    org 1000h

;----------------------------------------------------------------------------

ROM_HEADER:
LOAD_START:
    CALL    M_TRANS
    dw      LOAD_START - ROM_HEADER
    dw      LOAD_END - LOAD_START  -1 + 100h
    dw      LOAD_START
    JMP     M_MONIT ;PROG_START
    ; pad to 16 bytes
    dw      0, 0
;----------------------------------------------------------------------------

PROG_START:
    DI
    MVI     A, 1Ch      ; clear screen
	CALL	M_PRTOUT
    MVI     A, '#'      ; prompt
    CALL    M_PRTOUT    ; putc
    MVI     A, '#'      ; prompt
    CALL    M_PRTOUT    ; putc
    MVI     A, '#'      ; prompt
    CALL    M_PRTOUT    ; putc

loop:
    CALL    idle
    CALL    inbyte
    JZ      testkey     ; -> no pending RX byte
    CPI     0Ah         ; NL
    JNZ     l1
    ; translate NL to CR
    MVI     A, 0Dh
l1: CALL    M_PRTOUT    ; putc

testkey:
    CALL    M_INKEY
    JZ      loop     ; -> no key press

    ; some key was pressed
    CPI     88h         ; [K0] -> enter monitor
    JNZ     l2
    CALL    M_MONIT

l2: CPI     0Dh         ; [EOL] is CR
    JNZ     l3
    ; translate CR to NL
    MVI     A, 0Ah
l3: CALL    outbyte

    JMP     loop

;----------------------------------------------------------------------------
idle:
    LDA     VRAM+23
    INR     A
    ANI     3Fh
    STA     VRAM+23
    RET

;----------------------------------------------------------------------------
inbyte:
    IN  3EH
    ANI 2
    RZ
    IN  3FH
    RET

;----------------------------------------------------------------------------
outbyte:
    OUT     3Fh
    RET

; ;----------------------------------------------------------------------------
; putc:
;     ld      hl, (vaddr)
;     call    M_WRCHAR
;     inc     hl
;     ld      (vaddr),hl
;     ret

; ;----------------------------------------------------------------------------
; ; Variables

; row:
;     db      0
; column:
;     db      0

; lastc:
;     db      0

; vaddr:
;     dw      VRAM + 0 + 0*(64*9) + 64*10

;----------------------------------------------------------------------------

    align 256


LOAD_END:

;----------------------------------------------------------------------------
