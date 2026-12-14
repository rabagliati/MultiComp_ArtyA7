    .ORG     1F00H

; --- Verify these port addresses & values in your top-level HDL ---
SDDATA      EQU 88H             ; Read/write data byte
SDSTATUS    EQU 89H             ; Status register (read)
SDCONTROL   EQU 89H             ; Control register (write 0 = read block)
SDLBA0      EQU 8AH             ; LBA bits 7:0   (write-only)
SDLBA1      EQU 8BH             ; LBA bits 15:8  (write-only)
SDLBA2      EQU 8CH             ; LBA bits 23:16 (write-only)

ROM_CTL     EQU 38H             ; ROM control port
ROM_OFF     EQU 01H             ; Value written to disable ROM (verify active state)

CBIOS_BOOT  EQU 0E600H          ; Cold-boot entry point in your CBIOS jump table
RAM_DEST    EQU 0D000H          ; Destination start address in high RAM
START_LBA0  EQU 00H             ; First 512B block of CP/M system track on slice A:
START_LBA1  EQU 00H
START_LBA2  EQU 00H
NUM_BLOCKS  EQU 24d             ; Number of 512-byte blocks to load

START:
        DI
        LD      SP, 87FFH         ; Temporary stack safely below 8000H-87FFH

        LD      HL, RAM_DEST
        LD      E, START_LBA0
        LD      D, START_LBA1
        LD      C, START_LBA2
        LD      B, NUM_BLOCKS

BLK_LOOP:
        PUSH    BC              ; Save remaining block count (B) and LBA2 (C)
        PUSH    DE              ; Save LBA1 (D) and LBA0 (E)
        CALL    READ_512_BLOCK  ; Reads 512 bytes to (HL), advances HL by 512
        POP     DE
        POP     BC

        ; Advance 24-bit LBA by 1 for next 512-byte block
        INC     E
        JR      NZ, NEXT_BLK
        INC     D
        JR      NZ, NEXT_BLK
        INC     C

NEXT_BLK:
        DJNZ    BLK_LOOP

; 50    8021 D3 38                OUT     (ROM_CTL), A
; 51    8023
; 52    8023 C3 00 E6             JP      CBIOS_BOOT
        LD      SP, RAM_DEST
        LD      DE, 0E9EBH       ; EX DE,HL[EB]  JP (HL)[E9]
        PUSH    DE
        LD      DE, 38D3H       ; OUT     (ROM_CTL), A
        PUSH    DE
        LD      DE, CBIOS_BOOT  ; for last jump
        LD      HL, 0
        ADD     HL, SP
        JP      (HL)

; ---------------------------------------------------------------------------
; Reads one 512-byte block from LBA (C:D:E) into memory starting at HL.
; Clobbers: A, BC, HL
; ---------------------------------------------------------------------------
READ_512_BLOCK:
        ; 1. Wait until previous command completes (SDSTATUS = 80H)
WAIT_IDLE:
        IN      A, (SDSTATUS)
        CP      80H
        JR      NZ, WAIT_IDLE

        ; 2. Write SDLBA0, SDLBA1, SDLBA2
        LD      A, E
        OUT     (SDLBA0), A
        LD      A, D
        OUT     (SDLBA1), A
        LD      A, C
        OUT     (SDLBA2), A

        ; 3. Write 0 to SDCONTROL to issue read command
        XOR     A
        OUT     (SDCONTROL), A

        ; 4. Loop 512 times (2 x 256 bytes): wait for SDSTATUS = E0H, read SDDATA
        LD      C, 2            ; Two 256-byte pages = 512 bytes
PAGE_LOOP:
        LD      B, 0            ; 256 bytes per inner loop
BYTE_LOOP:
WAIT_BYTE:
        IN      A, (SDSTATUS)
        CP      0E0H
        JR      NZ, WAIT_BYTE
        IN      A, (SDDATA)
        LD      (HL), A
        INC     HL
        DJNZ    BYTE_LOOP

        DEC     C
        JR      NZ, PAGE_LOOP
        RET
