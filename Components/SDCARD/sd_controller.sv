// SD card interface, converted to SystemVerilog from sd_controller.vhd
// Reads and writes a single block of data as a data stream

// Adapted from design by Steven J. Merrifield, June 2008
// Read states are derived from the Apple II emulator by Stephen Edwards

// This version of the code contains modifications copyright by Grant Searle 2013
// You are free to use this file in your own projects but must never charge for it nor use it without
// acknowledgement.
// Please ask permission from Grant Searle before republishing elsewhere.
// If you use this file or any part of it, please add an acknowledgement to myself and
// a link back to my main web site http://searle.hostei.com/grant/
// and to the "multicomp" page at http://searle.hostei.com/grant/Multicomp/index.html
//
// Please check on the above web pages to see if there are any updates before using this file.
// If for some reason the page is no longer available, please search for "Grant Searle"
// on the internet to see if I have moved to another web hosting service.
//
// Grant Searle
// eMail address available on my main web page link above.
// Minor changes by foofoobedoo@gmail.com
// Additional functionality to provide SDHC support and 25 MHz SPI-clock by Rienk Koolstra.
//
// This design uses the SPI interface and supports "standard capacity" (SDSC) and
// "high capacity" (SDHC) cards.

// Address Register
//    0    SDDATA        read/write data
//    1    SDSTATUS      read
//    1    SDCONTROL     write
//    2    SDLBA0        write
//    2    SDINFO        read. b0 = 1 if CRC checking is on. b7:1 read 0
//    3    SDLBA1        write-only
//    4    SDLBA2        write-only (only bits 6:0 are valid)
//
// For both SDSC and SDHC (high capacity) cards, the block size is 512bytes (9-bit value) and the
// SDLBA registers select the block number. SDLBA2 is most significant, SDLBA0 is least significant.
//
// For SDSC, the read/write address parameter is a 512-byte aligned byte address. ie, it has 9 low
// address bits explicitly set to 0. 23 of the 24 programmable address bits select the 512-byte block.
// This gives an address capacity of 2^23 * 512 = 4GB .. BUT maximum SDSC capacity is 2GByte.
//
// The SDLBA registers are used like this:
//
// 31 30 29 28.27 26 25 24.23 22 21 20.19 18 17 16.15 14 13 12.11 10 09 08.07 06 05 04.03 02 01 00
//+------- SDLBA2 -----+------- SDLBA1 --------+------- SDLBA0 --------+ 0  0  0  0  0  0  0  0  0
//
// For SDHC cards, the read/write address parameter is the ordinal number of 512-byte block ie, the
// 9 low address bits are implicity 0. The 24 programmable address bits select the 512-byte block.
// This gives an address capacity of 2^24 * 512 = 8GByte. SDHC can be upto 32GByte but this design
// can only access the low 8GByte (could add SDLBA3 to get the extra address lines if required).
//
// The SDLBA registers are used like this:
//
// 31 30 29 28.27 26 25 24.23 22 21 20.19 18 17 16.15 14 13 12.11 10 09 08.07 06 05 04.03 02 01 00
//  0  0  0  0  0  0  0  0+---------- SDLBA2 -----+------- SDLBA1 --------+------- SDLBA0 --------+
//
// The end result of all this is that the addressing looks the same for SDSC and SDHC cards.
//
// SDSTATUS (RO)
//    b7     Write FIFO not full: a write data byte can be accepted
//           (does NOT mean the previous command has completed - use b5 and b4)
//    b6     Read FIFO not empty: a read data byte is available
//    b5     Block Busy
//    b4     Init Busy
//    b3     Command Error: the last read or write failed. Cleared when the next command starts
//    b2     Init Error: the card did not initialise (no card?). The controller keeps retrying, with
//           b4 set, and clears this when a card initialises
//    b1     Unused. Read 0
//    b0     Unused. Read 0
//
// SDCONTROL (WO)
//    b7:0   0x00 Read block
//           0x01 Write block
//
//
// SDDATA and SDSTATUS are decoded outside this module. Data passes through a read FIFO and a
// write FIFO, also outside, connected to readData/readPush and writeData/writePop.
//
// To read a 512-byte block from the SDCARD:
// Wait until SDSTATUS b5 and b4 are both 0 (ensures previous cmd has completed)
// Write SDLBA0, SDLBA1 SDLBA2 to select block index to read from
// Write 0 to SDCONTROL to issue read command
// Loop 512 times:
//     Wait until SDSTATUS b6 is 1 (read byte ready), or b3 is 1 (read failed, no data will come)
//     Read byte from SDDATA
// Wait until SDSTATUS b5 is 0, then b3 is 1 if the CRC was wrong: discard the data
// The card is not paused if the read FIFO fills, so start reading promptly.
//
// To write a 512-byte block to the SDCARD:
// Wait until SDSTATUS b5 and b4 are both 0 (ensures previous cmd has completed)
// Write SDLBA0, SDLBA1 SDLBA2 to select block index to write to
// Loop 512 times:
//     Wait until SDSTATUS b7 is 1 (room in write FIFO)
//     Write byte to SDDATA
// Write 1 to SDCONTROL to issue write command
// All 512 bytes must be in the FIFO first: the controller does not wait for data.
// Wait until SDSTATUS b5 is 0, then b3 is 1 if the write failed
//
// Never change SDLBA or write SDCONTROL while b5 or b4 is 1. The command would be queued, and
// could then use the wrong block address, or be lost.
//
// While waiting for b5 and b4 to clear, give up if b2 is 1: there is no usable card, and commands
// are ignored.
//
// Errors detected: command rejected (R1), read error token, data response other than "accepted",
// write errors reported by SEND_STATUS (CMD13) after programming, and timeouts. After a timeout, or
// if the card says it is in the idle state, the card is initialised again. Unsent data from a
// failed write is discarded from the write FIFO.
//
// CRC: cards ignore CRCs in SPI mode until told to check them with CMD59 (CRC_ON_OFF), which is
// sent during initialisation. The card then checks our commands (error in R1) and write data
// (error in data response), and the CRC of read data is checked here. If a card does not accept
// CMD59 it is used without checking, and SDINFO b0 is 0.
//
// At HW level each data transfer is 515 bytes: a start byte, 512 data bytes,
// 2 CRC bytes.
//
// SDCARD specification can be downloaded from
// https://www.sdcard.org/downloads/pls/
// All you need is the "Part 1 Physical Layer Simplified Specification"

module sd_controller #(
    parameter int CLKS_PER_MS     = 50_000, // 50MHz clk
    // Physical Layer spec 4.6.2: read at least 100ms, write more than 500ms
    parameter int READ_TIMEOUT_MS  = 200,
    parameter int WRITE_TIMEOUT_MS = 1000,
    parameter int INIT_TIMEOUT_MS  = 1500   // card may take 1s to complete ACMD41
) (
    output logic       sdCS,
    output logic       sdMOSI,
    input  logic       sdMISO,
    output logic       sdSCLK,
    input  logic [7:0] controlData,
    input  logic [2:0] controlAddr,
    input  logic       controlWr,
    output logic [7:0] readData,
    output logic       readPush,
    input  logic [7:0] writeData,
    output logic       writePop,
    output logic       init_busy,
    output logic       block_busy,
    output logic       cmd_error,       // last read or write failed
    output logic       init_error,      // card did not initialise, still retrying
    output logic       crc_on,          // card accepted CMD59, CRCs are being checked
    input  logic       n_reset,
    input  logic       clk,

    output logic [4:0]   ad_state,
    output logic [5:0]  ad_bit_count,
    output logic [7:0]  ad_data_sig,
    output logic       ad_byte_count_zero,
    output logic       driveLED
);

    typedef enum logic [4:0] {
        ST_RST,                         // 0
        ST_INIT,                        // 1
        ST_CMD0,                        // 2
        ST_CMD8,                        // 3
        ST_CMD55,                       // 4
        ST_ACMD41,                      // 5
        ST_POLL_CMD,                    // 6
        ST_CMD58,                       // 7
        ST_CARDSEL,                     // 8
        ST_IDLE,                        // 9 - wait for read or write pulse
        ST_READ_BLOCK_CMD,              // 10
        ST_READ_BLOCK_WAIT,             // 11
        ST_READ_BLOCK_DATA,             // 12
        ST_SEND_CMD,                    // 13
        ST_RECEIVE_WAIT,                // 14 - wait for start of response
        ST_RECEIVE_BYTE,                // 15
        ST_WRITE_BLOCK_CMD,             // 16
        ST_WRITE_BLOCK_INIT,            // 17 - initialise write command
        ST_WRITE_BLOCK_DATA,            // 18 - loop through all data bytes
        ST_WRITE_BLOCK_BYTE,            // 19 - send one byte
        ST_WRITE_BLOCK_WAIT,            // 20 - wait until not busy
        ST_WRITE_STATUS_CMD,            // 21 - ask card if programming succeeded
        ST_WRITE_STATUS_R2,             // 22 - get second byte of R2 response
        ST_WRITE_STATUS_CHECK,          // 23
        ST_ERROR,                       // 24 - discard unsent write data
        ST_CMD59,                       // 25
        ST_CMD59_CHECK                  // 26
    } state_t;

    localparam int WRITE_DATA_SIZE = 515;  // 1 start + 512 data + 2 CRC

    // Response lengths in bits, including the 0 start bit
    localparam logic [5:0] R1_BITS        = 8;
    localparam logic [5:0] R3_R7_BITS     = 40;     // R1, then 32 bits (OCR for CMD58)
    localparam logic [5:0] DATA_RESP_BITS = 5;      // 0sss1

    state_t state, return_state;
    assign  ad_state = state;

    logic        sclk_sig, sclk_prev;   // to check for edges
    wire         sclk_posedge = sclk_sig & ~sclk_prev;
    wire         sclk_negedge = ~sclk_sig & sclk_prev;

    logic [55:0] cmd_out = '1;
    // at different times holds 8-bit data, 8-bit R1 response or 40-bit R7 response
    logic [39:0] recv_data = '0;
    assign readData = recv_data[7:0];    // one tick after MISO shifted in


    logic [7:0]  clkCount = '0;

    logic        block_read = 1'b0;
    logic        block_write = 1'b0;
    logic        block_start_ack = 1'b0;

    int unsigned byte_counter = 0;
    assign      ad_byte_count_zero = (byte_counter == 0);
    int unsigned bit_counter  = 0;
    assign      ad_bit_count = bit_counter[5:0];

    logic        cmd_mode = 1'b1;
    logic [5:0]  resp_bits = R1_BITS;   // length of the response to wait for
    logic [7:0]  data_sig = 8'h00;
    assign       ad_data_sig = data_sig;
    logic [7:0]  din_latched = 8'h00;

    logic        sdhc = 1'b0;

    logic [23:0] lba = '0;              // block number
    // SDHC cards are addressed by block, SDSC cards by byte (512 bytes per block).
    // Formed when used, so nothing is left over if the type of card changes
    wire [31:0]  address = sdhc ? {8'h00, lba} : {lba[22:0], 9'h000};
    int unsigned led_on_count = 0;

    logic [9:0]  write_remaining = '0;  // bytes of this block still in the write FIFO
    logic        writing = 1'b0;        // current command is a write
    logic [15:0] crc16 = '0;            // of the data block being sent or received

    // Watchdog: time spent on the current command, or on this attempt to initialise.
    // Restarted by each data byte, as only waiting for the card can stall.
    int unsigned timer = 0;
    wire         timer_run = !(state inside {ST_RST, ST_IDLE, ST_ERROR,
                                             ST_READ_BLOCK_DATA, ST_WRITE_BLOCK_DATA});
    wire [31:0]  time_limit = init_busy ? INIT_TIMEOUT_MS  * CLKS_PER_MS :
                              writing   ? WRITE_TIMEOUT_MS * CLKS_PER_MS :
                                          READ_TIMEOUT_MS  * CLKS_PER_MS;
    wire         timed_out = timer_run && (timer >= time_limit);

    always_ff @(posedge clk) begin
        if (!n_reset || !timer_run) timer <= 0;
        else                        timer <= timer + 1;
    end

    // sdSCLK divider, from 50MHz clk: /256 = ~195kHz during init, /8 = 6.25MHz afterwards
    always_ff @(posedge clk) begin
        clkCount <= clkCount + 8'd1;
        case (state)
            ST_RST, ST_IDLE: sclk_sig <= 1'b0;
            default:         sclk_sig <= init_busy ? clkCount[7] : clkCount[2];
        endcase
        sclk_prev <= sclk_sig;  // edge detect
    end



    // Address registers (SDLBA0..SDLBA2)
    always_ff @(posedge clk) begin
        if (controlWr) begin
            case (controlAddr)
                3'b010: lba[7:0]   <= controlData;      // 128 k
                3'b011: lba[15:8]  <= controlData;      // 32 M
                3'b100: lba[23:16] <= controlData;      // addresses up to 8 G
                default: ;
            endcase
        end
    end

    // Command register (SDCONTROL)
    always_ff @(posedge clk) begin
        if (init_busy || block_start_ack) begin
            block_read  <= 1'b0;
            block_write <= 1'b0;
        end else if (controlWr && (controlAddr == 3'b001)) begin
            if (controlData == 8'h00) block_read  <= 1'b1;
            if (controlData == 8'h01) block_write <= 1'b1;
        end
    end

    // Command CRC: x^7 + x^3 + 1
    function automatic logic [6:0] crc7(input logic [39:0] d);
        crc7 = '0;
        for (int i = 39; i >= 0; i--)
            crc7 = {crc7[5:0], 1'b0} ^ ((crc7[6] ^ d[i]) ? 7'h09 : 7'h00);
    endfunction

    // Data CRC (CCITT): x^16 + x^12 + x^5 + 1, one bit at a time.
    // Including the CRC itself in the calculation gives 0 if there are no errors
    function automatic logic [15:0] crc16_bit(input logic [15:0] crc, input logic d);
        return {crc[14:0], 1'b0} ^ ((crc[15] ^ d) ? 16'h1021 : 16'h0000);
    endfunction

    function automatic logic [15:0] crc16_byte(input logic [15:0] crc, input logic [7:0] d);
        crc16_byte = crc;
        for (int i = 7; i >= 0; i--)
            crc16_byte = crc16_bit(crc16_byte, d[i]);
    endfunction

    // Send a 6-byte command (the CRC is added here), preceded by an ff byte (8 idle clocks, cs=0). Call on sclk_negedge.
    // Goes to next_state when the response has been received into recv_data
    task automatic send_cmd(input logic [39:0] command, input state_t next_state,
                            input logic [5:0] response_bits = R1_BITS);
        sdCS         <= 1'b1;
        bit_counter  <= 55;
        cmd_out      <= {8'hff, command, crc7(command), 1'b1};
        resp_bits    <= response_bits;
        return_state <= next_state;
        state        <= ST_SEND_CMD;
    endtask

    // 1. State, return_state, counters, recv_data control sdCS, cmd_out
    // if we are setting cmd_out, use sclk_negedge
    // if we are sampling recv_data, use sclk_posedge
    // if neither, probably doesnt need qualification
    always_ff @(posedge clk) begin
        if (!n_reset) begin
            state        <= ST_RST;
            return_state <= ST_IDLE;
            byte_counter <= 0;
            bit_counter  <= 0;
            recv_data    <= '0;
            readPush     <= 1'b0;
            cmd_error    <= 1'b0;
            init_error   <= 1'b0;
            crc_on       <= 1'b0;
            write_remaining <= '0;
        end else if (timed_out) begin
            if (init_busy) init_error <= 1'b1;
            else           cmd_error  <= 1'b1;
            readPush     <= 1'b0;
            return_state <= ST_RST;     // initialise the card again
            state        <= ST_ERROR;
        end else begin
            readPush <= 1'b0;           // single-cycle pulse
            case (state)
                // 0
                ST_RST: begin
                    byte_counter <= 0;
                    bit_counter  <= 80;
                    state        <= ST_INIT;
                    sdCS         <= 1'b1;
                    cmd_out      <= '1;
                    crc_on       <= 1'b0;       // off until CMD59
                end
                ST_INIT: begin          // 1 - cs=1, send 80 clocks
                    if (sclk_negedge) begin
                        if (bit_counter == 0) state <= ST_CMD0;
                        else                  bit_counter <= bit_counter - 1;
                    end
                end
                ST_CMD0:                // 2 - GO_IDLE_STATE, select SPI
                    if (sclk_negedge) send_cmd(40'h40_00_00_00_00, ST_CMD8);
                ST_CMD8:                // 3 - SEND_IF_COND
                    if (sclk_negedge) send_cmd(40'h48_00_00_01_aa, ST_CMD59, R3_R7_BITS);
                ST_CMD59:               // 25 - CRC_ON_OFF. Must be before ACMD41
                    if (sclk_negedge) send_cmd(40'h7b_00_00_00_01, ST_CMD59_CHECK);
                ST_CMD59_CHECK: begin   // 26 - ignore b0, still in idle state
                    crc_on <= (recv_data[6:1] == 0);
                    state  <= recv_data[3] ? ST_CMD59 : ST_CMD55;   // b3: CRC error, send again
                end
                ST_CMD55:               // 4 - APP_CMD, the "prefix" command for ACMDs
                    if (sclk_negedge) send_cmd(40'h77_00_00_00_00, ST_ACMD41);
                ST_ACMD41:              // 5 - SD_SEND_OP_COND
                    if (sclk_negedge) send_cmd(40'h69_40_00_00_00, ST_POLL_CMD);
                ST_POLL_CMD: begin      // 6
                    if (sclk_negedge) begin
                        sdCS        <= 1'b1;
                        if (recv_data[0] == 1'b0) state <= ST_CMD58;
			// still busy; go round and do it again
                        else                      state <= ST_CMD55;
                    end
                end
                ST_CMD58:               // 7 - READ_OCR
                    if (sclk_negedge) send_cmd(40'h7a_00_00_00_00, ST_CARDSEL, R3_R7_BITS);
                ST_CARDSEL: begin       // 8
                    if (sclk_negedge) begin
                        // try again if R1 has an error, or power up not completed
                        if (recv_data[38:33] != 0 || !recv_data[31]) state <= ST_CMD58;
                        else                                         state <= ST_IDLE;
                    end
                end
                ST_IDLE: begin          // 9
                    sdCS <= 1'b1;
                    init_error <= 1'b0;
                    if (block_read || block_write) cmd_error <= 1'b0;
                    if (block_read)       state <= ST_READ_BLOCK_CMD;
                    else if (block_write) state <= ST_WRITE_BLOCK_CMD;   // fifo signal
                end
                ST_READ_BLOCK_CMD: begin    // 10 - CMD17 read single block
                    writing <= 1'b0;
                    if (sclk_negedge) send_cmd({8'h51, address}, ST_READ_BLOCK_WAIT);
                end
                // 11 -- wait until data token read (= 11111110)
                // Tokens are byte aligned with R1. This matters: an error token (0000xxxx)
                // following ff would look like a data token if alignment was ignored
                ST_READ_BLOCK_WAIT: begin
                    if (sclk_posedge) begin
                        recv_data <= {recv_data[38:0], sdMISO};
                        if (bit_counter != 0)
                            bit_counter <= bit_counter - 1;
                        else begin
                            bit_counter <= 7;
                            if ({recv_data[6:0], sdMISO} == 8'hfe) begin
                                byte_counter <= 512;
                                crc16        <= '0;
                                return_state <= ST_READ_BLOCK_DATA;
                                state        <= ST_RECEIVE_BYTE;
                            end else if ({recv_data[6:0], sdMISO} != 8'hff) begin
                                cmd_error    <= 1'b1;       // data error token
                                return_state <= ST_IDLE;
                                state        <= ST_ERROR;
                            end
                        end
                    end
                end
                // 12 - 512 data bytes, then two crc bytes
                ST_READ_BLOCK_DATA: begin
                    bit_counter <= 7;
                    state       <= ST_RECEIVE_BYTE;
                    if (byte_counter == 0) return_state <= ST_IDLE;     // crc byte 2 is the last
                    else                   byte_counter <= byte_counter - 1;
                end
                ST_SEND_CMD: begin      // 13
                    sdCS <= 1'b0;       // assert
                    if (sclk_negedge) begin
                        if (bit_counter == 0) state <= ST_RECEIVE_WAIT;     // command sent
                        else begin
                            bit_counter <= bit_counter - 1;
                            cmd_out <= {cmd_out[54:0], 1'b1};       // shift
                        end
                    end
                end
                // 14
                ST_RECEIVE_WAIT: begin
                    if (sclk_posedge) begin
                        // the first 3 bits of a data response are undefined, skip them
                        if (bit_counter != 0)
                            bit_counter <= bit_counter - 1;
                        else if (!sdMISO) begin     // wait for start bit
                            recv_data   <= '0;
                            bit_counter <= resp_bits - 2;   // start bit already read
                            state       <= ST_RECEIVE_BYTE;
                        end
                    end
                end
                // 15 - read 8-bit data, or the rest of a response
                ST_RECEIVE_BYTE: begin
                    if (sclk_posedge) begin
                        recv_data <= {recv_data[38:0], sdMISO};
                        crc16     <= crc16_bit(crc16, sdMISO);
                        if (bit_counter == 0) begin
                            bit_counter <= 7;       // ready for another byte
                            state <= return_state;
                            // R1 to a read, write or status command: any bit set is an error.
                            // b0 means the card has been reset, so must be initialised again
                            if ((return_state inside {ST_READ_BLOCK_WAIT, ST_WRITE_BLOCK_INIT,
                                                      ST_WRITE_STATUS_R2}) &&
                                ({recv_data[5:0], sdMISO} != 7'h00)) begin
                                cmd_error    <= 1'b1;
                                return_state <= sdMISO ? ST_RST : ST_IDLE;
                                state        <= ST_ERROR;
                            end
                            // data response 0sss1: 010 is accepted. If not, the card may still
                            // be busy, so carry on and wait for it
                            if ((return_state == ST_WRITE_BLOCK_WAIT) &&
                                ({recv_data[2:0], sdMISO} != 4'b0101))
                                cmd_error <= 1'b1;
                            // last crc byte of a read. The host already has the data, so must
                            // look at cmd_error once block_busy clears
                            if ((return_state == ST_IDLE) && crc_on &&
                                (crc16_bit(crc16, sdMISO) != 0))
                                cmd_error <= 1'b1;
                            // if real data received then flag it
                            // (byte counter = 0 for both crc bytes)
                            if ((return_state == ST_READ_BLOCK_DATA) &&
                                (byte_counter > 0))
                                readPush <= 1'b1;
                        end else
                            bit_counter <= bit_counter - 1;
                    end
                end
                // 16 - CMD24 write single block
                ST_WRITE_BLOCK_CMD: begin
                    writing         <= 1'b1;
                    write_remaining <= 10'd512;
                    if (sclk_negedge) send_cmd({8'h58, address}, ST_WRITE_BLOCK_INIT);
                end
                // 17
                ST_WRITE_BLOCK_INIT: begin
                    if (sclk_negedge) begin
                        byte_counter <= WRITE_DATA_SIZE;
                        state        <= ST_WRITE_BLOCK_DATA;
                    end
                end
                // 18
                ST_WRITE_BLOCK_DATA: begin
                    if (byte_counter == WRITE_DATA_SIZE)
                        crc16 <= '0;
                    else if (byte_counter > 2) begin
                        write_remaining <= write_remaining - 1;     // with writePop
                        crc16           <= crc16_byte(crc16, writeData);
                    end
                    if (byte_counter == 0) begin
                        bit_counter  <= 3;      // undefined bits in data response
                        resp_bits    <= DATA_RESP_BITS;
                        return_state <= ST_WRITE_BLOCK_WAIT;
                        state        <= ST_RECEIVE_WAIT;
                    end else begin
                        bit_counter  <= 7;
                        byte_counter <= byte_counter - 1;
                        state        <= ST_WRITE_BLOCK_BYTE;
                    end
                end
                // 19
                ST_WRITE_BLOCK_BYTE: begin
                    if (sclk_negedge) begin     // card has sampled the last bit
                        if (bit_counter == 0)
                            state <= ST_WRITE_BLOCK_DATA;
                        else
                            bit_counter <= bit_counter - 1;
                    end
                end
                // 20
                ST_WRITE_BLOCK_WAIT: begin
                    if (sclk_posedge) begin
                        if (sdMISO) begin
                            sdCS        <= 1'b1;
                            bit_counter <= 8;
                            state       <= ST_WRITE_STATUS_CMD;
                        end
                    end
                end
                // 21 - CMD13 SEND_STATUS, after 8 clocks with cs=1 so the card is byte aligned again
                ST_WRITE_STATUS_CMD: begin
                    if (sclk_negedge) begin
                        if (bit_counter != 0)
                            bit_counter <= bit_counter - 1;
                        else
                            send_cmd(40'h4d_00_00_00_00, ST_WRITE_STATUS_R2);
                    end
                end
                // 22 - R1 was good
                ST_WRITE_STATUS_R2: begin
                    bit_counter  <= 7;
                    return_state <= ST_WRITE_STATUS_CHECK;
                    state        <= ST_RECEIVE_BYTE;
                end
                // 23
                ST_WRITE_STATUS_CHECK: begin
                    if (recv_data[7:0] != 8'h00) cmd_error <= 1'b1;
                    state <= ST_IDLE;
                end
                // 24 - then go to return_state
                ST_ERROR: begin
                    sdCS <= 1'b1;
                    if (write_remaining == 0) state <= return_state;
                    else                      write_remaining <= write_remaining - 1;
                end
                default: state <= ST_IDLE;
            endcase
        end
    end

    // 8. cmd_mode: 0=data, 1=command
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) cmd_mode <= 1'b1;
        else begin
            case (state)
                ST_RST, ST_IDLE, ST_WRITE_BLOCK_WAIT: cmd_mode <= 1'b1;
                ST_WRITE_BLOCK_INIT:                  cmd_mode <= 1'b0;
                default: ;
            endcase
        end
    end

    // 10. init_busy
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) init_busy <= 1'b1;
        else begin
            if (state == ST_RST)       init_busy <= 1'b1;
            else if (state == ST_IDLE) init_busy <= 1'b0;
        end
    end

    // 11. block_busy
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) block_busy <= 1'b0;
        else begin
            case (state)
                ST_IDLE, ST_RST:                           block_busy <= 1'b0;
                ST_READ_BLOCK_CMD, ST_WRITE_BLOCK_CMD:     block_busy <= 1'b1;
                default: ;
            endcase
        end
    end

    // 12. block_start_ack
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) block_start_ack <= 1'b0;
        else begin
            case (state)
                ST_RST, ST_READ_BLOCK_CMD, ST_WRITE_BLOCK_CMD: block_start_ack <= 1'b0;
                ST_IDLE: block_start_ack <= (block_read || block_write);
                default: ;
            endcase
        end
    end

    // 13. sdhc
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) sdhc <= 1'b0;
        else begin
            if ((state == ST_CARDSEL) && (recv_data[31] == 1'b1))
                sdhc <= recv_data[30];      // CCS bit
        end
    end

    // 15. data_sig
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) begin
            data_sig <= '1;
            writePop <= 1'b0;
        end else begin
            writePop <= 1'b0;       // single-cycle pulse
            case (state)
                ST_IDLE: data_sig <= '1;
                ST_WRITE_BLOCK_DATA: begin
                    if (byte_counter == 0)
                        data_sig <= 8'hff;      // idle high
                    else if (byte_counter == 1)
                        data_sig <= crc16[7:0];
                    else if (byte_counter == 2)
                        data_sig <= crc16[15:8];
                    else if (byte_counter == WRITE_DATA_SIZE)
                        data_sig <= 8'hfe;      // start byte, single block
                    else begin
                        data_sig <= writeData;
                        writePop <= 1; // going to ST_WRITE_BLOCK_BYTE
                    end
                end
                ST_WRITE_BLOCK_BYTE: begin
                    if (sclk_negedge) data_sig <= {data_sig[6:0], 1'b1};
                end
                ST_ERROR: if (write_remaining != 0) writePop <= 1;  // discard
                default: ;
            endcase
        end
    end

    assign sdSCLK = sclk_sig;
    assign sdMOSI = cmd_mode ? cmd_out[55] : data_sig[7];

    // Synchronous drive LED stretcher
    always_ff @(posedge clk) begin
        if (block_busy || init_busy) begin
            led_on_count <= 200_000;
            driveLED     <= 1'b1;
        end else if (led_on_count > 0) begin
            led_on_count <= led_on_count - 1;
            driveLED     <= 1'b1;
        end else begin
            driveLED     <= 1'b0;
        end
    end

endmodule
