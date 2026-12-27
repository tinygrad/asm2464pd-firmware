; The memory behind the PCIe for programs of the host, a dword per request.
;
; Called as C built with --stack-auto --xstack: the first argument is in dpl dph b a r4-r7, a result too, the others are on the
; external stack below _spx, the second one on top.  No register is kept.  The registers of the engine are movx @r0 with
; 0xB2 in p2, which is 0x5C, the page of the external stack, outside of here.

; the format in r3 and the address of a call go to the engine, which keeps them
tlp_addr:
    mov     p2, #0xB2
    mov     r0, #0x18
    lcall   tlp_put
    mov     r0, #0x10
    mov     a, r3
    movx    @r0, a
    mov     r0, #0x17               ; byte enables
    mov     a, #0x0F
    movx    @r0, a
    mov     r0, #0x1C
    mov     a, r7
    mov     b, r6
    mov     dph, r5
    mov     dpl, r4
tlp_put:
    movx    @r0, a
    inc     r0
    mov     a, b
    movx    @r0, a
    inc     r0
    mov     a, dph
    movx    @r0, a
    inc     r0
    mov     a, dpl
    movx    @r0, a
    ret

; uint32_t tlp_r4(uint64_t addr)
_tlp_r4:
    mov     r3, #0x20
    lcall   tlp_addr
    lcall   tlp_get
    movx    a, @r0
    orl     a, r2
    mov     dpl, a
    dec     r0
    movx    a, @r0
    orl     a, r2
    mov     dph, a
    dec     r0
    movx    a, @r0
    orl     a, r2
    mov     b, a
    dec     r0
    movx    a, @r0
    orl     a, r2
    mov     p2, #0x5C
    ret

; a request and its completion: r0 is at its lowest byte, r2 is all ones if it failed
tlp_get:
    lcall   tlp_go
    mov     r0, #0x96
    mov     r1, #0
    mov     r2, #0
tlp_get_poll:
    movx    a, @r0
    anl     a, #3
    jnz     tlp_get_done
    djnz    r1, tlp_get_poll
    djnz    r2, tlp_get_poll
tlp_get_done:
    xrl     a, #2
    mov     r2, a
    mov     r0, #0x2A               ; the status of the completion
    movx    a, @r0
    anl     a, #0xE0
    orl     a, r2
    jz      tlp_get_ok
    mov     a, #0xFF
tlp_get_ok:
    mov     r2, a
    mov     r0, #0x23
    ret

; void tlp_w4(uint64_t addr, uint32_t val)
_tlp_w4:
    mov     r3, #0x60
    lcall   tlp_addr
    mov     a, _spx
    add     a, #-4
    mov     dpl, a
    mov     dph, #0x5C
    lcall   tlp_send
    mov     p2, #0x5C
    ret

; a request that writes the dword at dptr
tlp_send:
    mov     r0, #0x23
tlp_send_byte:
    movx    a, @dptr
    movx    @r0, a
    inc     dptr
    dec     r0
    cjne    r0, #0x1F, tlp_send_byte
tlp_go:
    mov     r0, #0x96
    mov     a, #7
    movx    @r0, a
    mov     r0, #0x54
    mov     a, #0x0F
    movx    @r0, a
    ret

; void tlp_read(uint64_t addr, __xdata uint32_t *dst, uint16_t n)
_tlp_read:
    mov     r3, #0x20
    sjmp    tlp_move

; void tlp_write(uint64_t addr, __xdata uint32_t *src, uint16_t n)
_tlp_write:
    mov     r3, #0x60

; n is in bytes: r7 r6 is n + 3, with one more in r7 for the djnz, and loses 4 per dword
tlp_move:
    lcall   tlp_addr
    mov     a, _spx
    add     a, #-4
    mov     dpl, a
    mov     dph, #0x5C
    movx    a, @dptr
    add     a, #3
    mov     r6, a
    inc     dptr
    movx    a, @dptr
    addc    a, #1
    mov     r7, a
    inc     dptr
    movx    a, @dptr
    mov     r4, a
    inc     dptr
    movx    a, @dptr
    mov     dph, a
    mov     dpl, r4
tlp_check:
    mov     a, r6
    add     a, #-4
    mov     r6, a
    jc      tlp_next
    djnz    r7, tlp_next
    mov     p2, #0x5C
    ret

tlp_next:
    cjne    r3, #0x20, tlp_next_copy
    lcall   tlp_get
tlp_next_byte:
    movx    a, @r0
    orl     a, r2
    movx    @dptr, a
    inc     dptr
    dec     r0
    cjne    r0, #0x1F, tlp_next_byte
    sjmp    tlp_step
tlp_next_copy:
    lcall   tlp_send
tlp_step:
    mov     r0, #0x1B
    movx    a, @r0
    add     a, #4
    movx    @r0, a
    jnc     tlp_check
tlp_carry:                          ; from 0xB21A down to 0xB218, then from 0xB21F
    dec     r0
    movx    a, @r0
    inc     a
    movx    @r0, a
    jnz     tlp_check
    cjne    r0, #0x18, tlp_carry
    mov     r0, #0x20
    sjmp    tlp_carry
