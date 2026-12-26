; The memory behind the PCIe for programs of the host, a dword per request.
;
; Called as C built with --stack-auto --xstack: the first argument is in dpl dph b a r4-r7, a result too, the others are on the
; external stack below _spx, the second one on top.  No register is kept.

    .module tlp
    .globl  _spx, _tlp_r4, _tlp_w4, _tlp_copy, _tlp_fetch

    .area   CSEG    (CODE)

; the format in r3 and the address of a call go to the engine, which keeps them
tlp_addr:
    mov     r0, dpl
    mov     r1, dph
    mov     r2, a
    mov     dptr, #0xB210
    mov     a, r3
    movx    @dptr, a
    mov     dptr, #0xB217           ; byte enables, then the address
    mov     a, #0x0F
    movx    @dptr, a
    inc     dptr
    mov     a, r2
    lcall   tlp_put
    inc     dptr
    mov     a, r7
    mov     b, r6
    mov     r1, 0x05                ; r5
    mov     r0, 0x04                ; r4

; a b r1 r0 to dptr
tlp_put:
    movx    @dptr, a
    inc     dptr
    mov     a, b
    movx    @dptr, a
    inc     dptr
    mov     a, r1
    movx    @dptr, a
    inc     dptr
    mov     a, r0
    movx    @dptr, a
    ret

; uint32_t tlp_r4(uint64_t addr)
_tlp_r4:
    mov     r3, #0x20
    lcall   tlp_addr
    lcall   tlp_get
    mov     dpl, a
    mov     dph, b
    mov     b, r1
    mov     a, r0
    ret

; a request and its completion, all ones if it failed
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
    mov     dptr, #0xB220
    cjne    a, #2, tlp_get_failed

; dptr to r0 r1 b a, tlp_put swaps the bytes
tlp_load:
    movx    a, @dptr
    mov     r0, a
    inc     dptr
    movx    a, @dptr
    mov     r1, a
    inc     dptr
    movx    a, @dptr
    mov     b, a
    inc     dptr
    movx    a, @dptr
    ret

tlp_get_failed:
    mov     a, #0xFF
    mov     b, a
    mov     r1, a
    mov     r0, a
    ret

; void tlp_w4(uint64_t addr, uint32_t val)
_tlp_w4:
    mov     r3, #0x60
    lcall   tlp_addr
    mov     a, _spx
    add     a, #-4
    mov     dpl, a
    mov     dph, 0xA0               ; P2, the page of the stack

; a request that writes the dword at dptr
tlp_send:
    lcall   tlp_load
    mov     dptr, #0xB220
    lcall   tlp_put
tlp_go:
    mov     dptr, #0xB296
    mov     a, #7
    movx    @dptr, a
    mov     dptr, #0xB254
    mov     a, #0x0F
    movx    @dptr, a
    ret

; void tlp_fetch(uint64_t addr, __xdata uint32_t *dst, uint64_t n)
_tlp_fetch:
    mov     r3, #0x20
    sjmp    tlp_move

; void tlp_copy(uint64_t addr, __xdata uint32_t *src, uint64_t n)
_tlp_copy:
    mov     r3, #0x60

; n goes up to whole dwords, r5 r4 is the pointer and r7 r6 its end
tlp_move:
    lcall   tlp_addr
    mov     a, _spx
    add     a, #-10
    mov     r0, a
    movx    a, @r0
    add     a, #3
    anl     a, #0xFC
    mov     r6, a
    inc     r0
    movx    a, @r0
    addc    a, #0
    mov     r7, a
    mov     a, _spx
    add     a, #-2
    mov     r0, a
    movx    a, @r0
    mov     r4, a
    add     a, r6
    mov     r6, a
    inc     r0
    movx    a, @r0
    mov     r5, a
    addc    a, r7
    mov     r7, a
    sjmp    tlp_check

tlp_next:
    cjne    r3, #0x20, tlp_next_copy
    lcall   tlp_get
    mov     dpl, r4
    mov     dph, r5
    lcall   tlp_put
    sjmp    tlp_step
tlp_next_copy:
    mov     dpl, r4
    mov     dph, r5
    lcall   tlp_send
tlp_step:
    mov     a, r4
    add     a, #4
    mov     r4, a
    jnc     tlp_step_addr
    inc     r5
tlp_step_addr:
    mov     dptr, #0xB21B
    movx    a, @dptr
    add     a, #4
    movx    @dptr, a
    jnc     tlp_check
tlp_carry:                          ; from 0xB21A down to 0xB218, then from 0xB21F
    dec     dpl
    movx    a, @dptr
    inc     a
    movx    @dptr, a
    jnz     tlp_check
    mov     a, dpl
    cjne    a, #0x18, tlp_carry
    mov     dpl, #0x20
    sjmp    tlp_carry
tlp_check:
    mov     a, r4
    cjne    a, 0x06, tlp_next
    mov     a, r5
    cjne    a, 0x07, tlp_next
    ret
