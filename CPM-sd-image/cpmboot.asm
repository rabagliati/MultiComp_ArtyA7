    .ORG     1F00H

; --- Verify these port addresses & values in your top-level HDL ---
SDDATA      EQU 88H             ; Read/write data byte
SDSTATUS    EQU 89H             ; Status register (read)
                                ;   b6 read byte ready, b5 block busy, b4 init busy
                                ;   b3 command failed, b2 card did not initialise
SDCONTROL   EQU 89H             ; Control register (write 0 = read block)
SDLBA0      EQU 8AH             ; LBA bits 7:0   (write-only)
SDLBA1      EQU 8BH             ; LBA bits 15:8  (write-only)
SDLBA2      EQU 8CH             ; LBA bits 23:16 (write-only)

ROM_CTL     EQU 38H             ; ROM control port
ROM_OFF     EQU 01H             ; Value written to disable ROM (verify active state)

KACONDEV    EQU 0040H           ; SCMonitor console device
SCM_WARM    EQU 0014H           ; SCMonitor warm start: sets its own stack, then prompts
SCM_PRINT   EQU 06H             ; SCMonitor API: print string at DE. 5 = new line, 0 = end
;CBIOS_BOOT  EQU 0E600H          ; Cold-boot entry point in your CBIOS jump table
RAM_DEST    EQU 0C000H          ; Destination start address in high RAM
POPANDRUN   EQU 0FFFEH          ; boot vector at top of memory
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
        LD      C, 27H          ; console devices
        RST     0x30            ; SCMonitor API entry
        LD      A, E            ; results in D,E
        PUSH    AF
        LD      DE,0FFFFH
        LD      HL,0EFFFH
        LD      BC,03000H
        LDDR

        LD      HL,(POPANDRUN)  ; dw     popAndRun
        JP      (HL)

; ---------------------------------------------------------------------------
; Reads one 512-byte block from LBA (C:D:E) into memory starting at HL.
; Clobbers: A, BC, HL
; If the card fails, prints a message and goes back to SCMonitor, whose workspace
; is above the blocks being loaded. No timeouts needed here: the SD controller has
; its own, and always ends by setting b3 or b2.
; ---------------------------------------------------------------------------
READ_512_BLOCK:
        ; 1. Wait until the card has initialised and the previous command completes
WAIT_IDLE:
        IN      A, (SDSTATUS)
        BIT     2,A             ; No usable card
        JR      NZ, SD_ERROR
        AND     30H             ; Block busy or init busy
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

        ; 4. Loop 512 times (2 x 256 bytes): wait for SDSTATUS b6, read SDDATA
        LD      C, 2            ; Two 256-byte pages = 512 bytes
PAGE_LOOP:
        LD      B, 0            ; 256 bytes per inner loop
BYTE_LOOP:
WAIT_BYTE:
        IN      A, (SDSTATUS)
        BIT     6,A
        JR      NZ, READ_BYTE
        BIT     3,A             ; Read failed, no data will come
        JR      Z, WAIT_BYTE
        JR      SD_ERROR
READ_BYTE:
        IN      A, (SDDATA)
        LD      (HL), A
        INC     HL
        DJNZ    BYTE_LOOP

        DEC     C
        JR      NZ, PAGE_LOOP

        ; 5. The CRC follows the data, so check for an error again
WAIT_CRC:
        IN      A, (SDSTATUS)
        BIT     5,A             ; Block busy
        JR      NZ, WAIT_CRC
        BIT     3,A
        RET     Z

SD_ERROR:
        LD      DE, ERR_MSG
        LD      C, SCM_PRINT
        RST     0x30            ; SCMonitor API entry
        JP      SCM_WARM

ERR_MSG:
        DB      5, "SD card error. Check the card, then try again", 5, 0

        ASSERT  $ <= 1FE0H      ; end of the free space in the SCMonitor ROM
