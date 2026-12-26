; the memory behind the pcie, a dword of the tlp engine at a time
;
; Called as C built with --stack-auto --xstack: the first argument is in dpl dph b a r4-r7, a result too, the others are on the
; external stack (page P2 of XDATA, _spx is its top, the second argument is the last pushed).  No register is kept.
;
; The engine: 0xB210 format, 0xB217 byte enables, 0xB218 address (two dwords, low first), 0xB220 data, all big endian.  It keeps
; them but the data.  A request: clear the status at 0xB296, write 0xB254.  Status bit 1: its completion is in, bit 0: it failed

    .module tlp
    .globl  _spx
    .globl  _tlp_w4
    .globl  _tlp_w8
    .globl  _tlp_r4
    .globl  _tlp_r8
    .globl  _tlp_copy
    .globl  _tlp_fetch

    .area   CSEG    (CODE)

; the format in r3 and the address of a call, to the engine
tlp_addr:
    mov     r0, a
    mov     r1, dpl
    mov     r2, dph
    mov     dptr, #0xB210
    mov     a, r3
    movx    @dptr, a
    mov     dptr, #0xB217
    mov     a, #0x0F
    movx    @dptr, a
    inc     dptr
    mov     a, r0
    movx    @dptr, a
    inc     dptr
    mov     a, b
    movx    @dptr, a
    inc     dptr
    mov     a, r2
    movx    @dptr, a
    inc     dptr
    mov     a, r1
    movx    @dptr, a
    inc     dptr
    mov     a, r7
    movx    @dptr, a
    inc     dptr
    mov     a, r6
    movx    @dptr, a
    inc     dptr
    mov     a, r5
    movx    @dptr, a
    inc     dptr
    mov     a, r4
    movx    @dptr, a
    ret

; the address in the engine goes up a dword, a carry through its bytes there
tlp_step:
    mov     dptr, #0xB21B
    movx    a, @dptr
    add     a, #4
    movx    @dptr, a
    jnc     tlp_step_done
    mov     r0, #3
tlp_step_low:
    dec     dpl
    movx    a, @dptr
    inc     a
    movx    @dptr, a
    jnz     tlp_step_done
    djnz    r0, tlp_step_low
    mov     dptr, #0xB220
    mov     r0, #4
tlp_step_high:
    dec     dpl
    movx    a, @dptr
    inc     a
    movx    @dptr, a
    jnz     tlp_step_done
    djnz    r0, tlp_step_high
tlp_step_done:
    ret

; the dword that ends before r0 on the external stack is the data, and the request goes
tlp_put:
    mov     dptr, #0xB220
    mov     r1, #4
tlp_put_byte:
    dec     r0
    movx    a, @r0
    movx    @dptr, a
    inc     dptr
    djnz    r1, tlp_put_byte
tlp_go:
    mov     dptr, #0xB296
    mov     a, #7
    movx    @dptr, a
    mov     dptr, #0xB254
    mov     a, #0x0F
    movx    @dptr, a
    ret

; the request goes and its completion comes back: its dword in dpl dph b a, all ones if it failed
tlp_get:
    lcall   tlp_go
    mov     dptr, #0xB296
    mov     r0, #0
    mov     r1, #0
tlp_get_poll:
    movx    a, @dptr
    anl     a, #3
    jnz     tlp_get_done
    djnz    r0, tlp_get_poll
    djnz    r1, tlp_get_poll
tlp_get_done:
    cjne    a, #2, tlp_get_failed
    mov     dptr, #0xB220
    movx    a, @dptr
    mov     r0, a
    inc     dptr
    movx    a, @dptr
    mov     b, a
    inc     dptr
    movx    a, @dptr
    mov     r1, a
    inc     dptr
    movx    a, @dptr
    mov     dpl, a
    mov     dph, r1
    mov     a, r0
    ret
tlp_get_failed:
    mov     a, #0xFF
    mov     b, a
    mov     dph, a
    mov     dpl, a
    ret

; void tlp_w4(uint64_t addr, uint32_t val)
_tlp_w4:
    mov     r3, #0x60
    lcall   tlp_addr
    mov     r0, _spx
    ljmp    tlp_put

; void tlp_w8(uint64_t addr, uint64_t val)
_tlp_w8:
    mov     r3, #0x60
    lcall   tlp_addr
    mov     a, _spx
    add     a, #0xFC
    mov     r0, a
    lcall   tlp_put
    lcall   tlp_step
    mov     r0, _spx
    ljmp    tlp_put

; uint32_t tlp_r4(uint64_t addr)
_tlp_r4:
    mov     r3, #0x20
    lcall   tlp_addr
    ljmp    tlp_get

; uint64_t tlp_r8(uint64_t addr)
_tlp_r8:
    mov     r3, #0x20
    lcall   tlp_addr
    lcall   tlp_get
    push    acc
    push    b
    push    dph
    push    dpl
    lcall   tlp_step
    lcall   tlp_get
    mov     r4, dpl
    mov     r5, dph
    mov     r6, b
    mov     r7, a
    pop     dpl
    pop     dph
    pop     b
    pop     acc
    ret

; the arguments of tlp_copy and tlp_fetch: n bytes in whole dwords, r3 r2 count them, r5 r4 is the pointer
tlp_args:
    lcall   tlp_addr
    mov     a, _spx
    add     a, #0xF6
    mov     r0, a
    movx    a, @r0
    add     a, #3
    mov     r2, a
    inc     r0
    movx    a, @r0
    addc    a, #0
    clr     c
    rrc     a
    xch     a, r2
    rrc     a
    xch     a, r2
    clr     c
    rrc     a
    xch     a, r2
    rrc     a
    xch     a, r2
    mov     r3, a
    mov     a, _spx
    add     a, #0xFE
    mov     r0, a
    movx    a, @r0
    mov     r4, a
    inc     r0
    movx    a, @r0
    mov     r5, a
    ret

; void tlp_fetch(uint64_t addr, __xdata uint32_t *dst, uint64_t n)
_tlp_fetch:
    mov     r3, #0x20
    lcall   tlp_args
tlp_fetch_dword:
    mov     a, r2
    orl     a, r3
    jz      tlp_copy_done
    lcall   tlp_get
    mov     r1, a
    mov     r6, dpl
    mov     r7, dph
    mov     dpl, r4
    mov     dph, r5
    mov     a, r6
    movx    @dptr, a
    inc     dptr
    mov     a, r7
    movx    @dptr, a
    inc     dptr
    mov     a, b
    movx    @dptr, a
    inc     dptr
    mov     a, r1
    movx    @dptr, a
    inc     dptr
    mov     r4, dpl
    mov     r5, dph
    lcall   tlp_step
    mov     a, r2
    jnz     tlp_fetch_count
    dec     r3
tlp_fetch_count:
    dec     r2
    sjmp    tlp_fetch_dword

; void tlp_copy(uint64_t addr, __xdata uint32_t *src, uint64_t n)
_tlp_copy:
    mov     r3, #0x60
    lcall   tlp_args
tlp_copy_dword:
    mov     a, r2
    orl     a, r3
    jz      tlp_copy_done
    mov     dpl, r4
    mov     dph, r5
    movx    a, @dptr
    mov     r6, a
    inc     dptr
    movx    a, @dptr
    mov     r7, a
    inc     dptr
    movx    a, @dptr
    mov     b, a
    inc     dptr
    movx    a, @dptr
    inc     dptr
    mov     r4, dpl
    mov     r5, dph
    mov     dptr, #0xB220
    movx    @dptr, a
    inc     dptr
    mov     a, b
    movx    @dptr, a
    inc     dptr
    mov     a, r7
    movx    @dptr, a
    inc     dptr
    mov     a, r6
    movx    @dptr, a
    lcall   tlp_go
    lcall   tlp_step
    mov     a, r2
    jnz     tlp_copy_count
    dec     r3
tlp_copy_count:
    dec     r2
    sjmp    tlp_copy_dword
tlp_copy_done:
    ret
