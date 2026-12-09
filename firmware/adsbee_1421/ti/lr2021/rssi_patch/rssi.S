; LR2021 patch RAM: per-packet OOK signal strength without an extra SPI transaction.
;
; Each received OOK packet's "RSSI of the high bits" (what GetOokPacketStatus returns for
; the last packet only) is recorded in a 32-entry ring, and GetRxFifoLevel (0x011C) answers
; with 21 bytes instead of 2:
;   [0:1]  FIFO level, as before
;   [2]    packets received since the patch was loaded, modulo 256
;   [3:20] the level byte of the last 18 packets, newest first (dBm = -value)
; GetAndClearFifoIrqFlags (0x012E) is answered by the ROM as before, and its 2-byte answer is
; extended the same way:
;   [0:1]  RX and TX FIFO flags, as before (the ROM's answer)
;   [2:20] as GetRxFifoLevel's [2:20], sampled after the ROM cleared the flags
; The host's IRQ-paced FIFO drain reads this frame after each FIFO read, so its packets get
; their levels without another command.
; A host that reads only two bytes sees no difference, and a host may clock fewer than 21 bytes: it then
; gets the levels of the newest packets only.
;
; Written by a customer of Pants for Birds; reply order changed to newest first and the
; GetAndClearFifoIrqFlags answer added for the ADSBee m1421.
; Built for LR2021 ROM 1.24 (GetVersion 0x0118) only: the ROM addresses are in rssi.ld.
;
; Hooks (entries of the ROM's jump table, copied to RAM by the ROM's own helper, as
; Semtech's patch does): 0x19F, the per-packet-type RX statistics counter, called with 0
; once for every packet received; 0x3F, the 0x01xx command dispatcher.

        .cpu    em
        .equ    JLI_NEW, 0x1018CC       ; RAM copy of the 460-entry jump table (to 0x101FFC)
        .equ    STATE,   0x807F00       ; +0 packet count, +4 ring[32]
        .equ    OOK_STATUS, 0x800534    ; +0 level byte latched at sync detect
        .equ    FIFO_LEVEL, 0xF2A0AC
        .equ    RING_LAST, 18

        .section .text,"ax"
        .align  4
header: .long   0x600DB002              ; magic the ROM checks
        .long   0x00570101              ; type 0x57, version 0x01, one entry
        .long   install

        .align  4
install:
        push_s  blink
        mov     r0, 460
        mov     r1, JLI_NEW
        bl      rom_build_jli           ; copy the table, point jli_base at the copy
        mov     r0, 0x3F
        mov     r1, @sys_hook
        mov     r2, JLI_NEW
        bl      rom_set_jli
        mov     r0, 0x19F
        mov     r1, @stat_hook
        mov     r2, JLI_NEW
        bl      rom_set_jli
        mov     r1, STATE
        mov     r0, 0
        mov     r2, 9
1:      st.ab   r0, [r1, 4]
        sub.f   r2, r2, 1
        bne     1b
        mov     r1, 0x800FF8            ; what a host reads back to see the patch is in
        mov     r0, 0x600DB002
        st      r0, [r1]
        mov     r0, 0x00570101
        st      r0, [r1, 4]
        mov     r0, 2
        pop_s   blink
        j_s     [blink]

        .align  4
stat_hook:                              ; r0 = which counter; 0 = packet received
        brne    r0, 0, 2f
        mov     r2, STATE
        ldb     r1, [r2]
        mov     r3, OOK_STATUS
        ldb     r3, [r3]
        and     r12, r1, 31
        add     r12, r12, r2
        stb     r3, [r12, 4]
        add     r1, r1, 1
        stb     r1, [r2]
2:      j       @rom_stat

        .align  4
sys_hook:                               ; r0 = opcode low byte, r1 = length, r2 = params, r3 = response
        cmp     r0, 0x1C
        bne     9f
        mov     r12, FIFO_LEVEL
        ld      r12, [r12]
        ld      r1, [r3, 4]
        mov     r0, 3 + RING_LAST
        st      r0, [r3]
        lsr     r0, r12, 8
        and     r0, r0, 7
        stb     r0, [r1]
        stb     r12, [r1, 1]
        mov     r2, STATE
        ldb     r0, [r2]
        stb     r0, [r1, 2]
        sub     r0, r0, 1               ; newest packet first
        mov     r3, RING_LAST
1:      and     r12, r0, 31
        add     r12, r12, r2
        ldb     r12, [r12, 4]
        stb     r12, [r1, 3]
        add     r1, r1, 1
        sub     r0, r0, 1
        sub.f   r3, r3, 1
        bne     1b
        mov     r0, 3
        j_s     [blink]
9:      cmp     r0, 0x2E
        bne     8f
        push_s  blink                   ; GetAndClearFifoIrqFlags: the ROM answers first
        push_s  r3
        bl      rom_sysdisp
        pop_s   r3
        pop_s   blink
        ld      r1, [r3]
        cmp     r1, 2                   ; extend only the ROM's 2-byte answer
        bne     7f
        push_s  r0                      ; the ROM's return code
        mov     r1, 3 + RING_LAST
        st      r1, [r3]
        ld      r1, [r3, 4]
        mov     r2, STATE
        ldb     r0, [r2]
        stb     r0, [r1, 2]
        sub     r0, r0, 1               ; newest packet first
        mov     r3, RING_LAST
1:      and     r12, r0, 31
        add     r12, r12, r2
        ldb     r12, [r12, 4]
        stb     r12, [r1, 3]
        add     r1, r1, 1
        sub     r0, r0, 1
        sub.f   r3, r3, 1
        bne     1b
        pop_s   r0
7:      j_s     [blink]
8:      j       @rom_sysdisp
