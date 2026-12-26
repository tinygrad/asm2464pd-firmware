; crt0.s - Minimal startup code for clean firmware
;
; Simple startup: clear RAM, set stack, jump to main
;
; ISR vectors jump to SDCC-generated ISR functions (e.g. _int0_isr)
; If no ISR is defined, the weak symbol will just reti

    .module crt0
    .globl  _main

    ; ISR function symbols
    .globl  _int0_isr
    .globl  _int1_isr
    .globl  _tlp_r4, _tlp_r8, _tlp_w4, _tlp_w8, _tlp_copy, _tlp_fetch, _spx
    .globl  __start__stack

; Interrupt vectors in absolute area
    .area   VECTOR  (ABS,CODE)

; Reset vector (address 0x0000)
    .org    0x0000
__reset:
    ljmp    __sdcc_program_startup

; External interrupt 0 vector (address 0x0003)
    .org    0x0003
__ext0_vector:
    ljmp    _int0_isr

; External interrupt 1 vector (address 0x0013)
    .org    0x0013
__ext1_vector:
    ljmp    _int1_isr

    ; What programs of the host link with, in the order it knows
    .org    0x0020
    .dw     _tlp_r4, _tlp_r8, _tlp_w4, _tlp_w8, _tlp_copy, _tlp_fetch, _spx, _bpx, _bp

    ; The pointers of their external stack are in register bank 3
    .area   REG_BANK_3 (REL,OVR,DATA)
_spx:   .ds 1
_bpx:   .ds 1
_bp:    .ds 6

; Startup code in relocatable area
    .area   HOME    (CODE)
__sdcc_program_startup:
    ; Clear all internal RAM (IDATA 0x00-0xFF)
    mov     r0, #0xff
    clr     a
clear_ram_loop:
    mov     @r0, a
    djnz    r0, clear_ram_loop

    ; Initialize stack pointer
    mov     sp, #(__start__stack - 1)   ; programs of the host need all there is

    ; Initialize DPX = 0 (bank 0)
    mov     0x96, #0x00

    ; Jump to main
    ljmp    _main

    .area   GSINIT  (CODE)
    .area   GSFINAL (CODE)
    .area   HOME    (CODE)
