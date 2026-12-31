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
//    2    SDLBA0        write-only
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
// failed write is discarded from the write FIFO. The CRC of read data is not checked.
//
// At HW level each data transfer is 515 bytes: a start byte, 512 data bytes,
// 2 CRC bytes. CRC need not be valid in SPI mode, *except* for CMD0.
//
// SDCARD specification can be downloaded from
// https://www.sdcard.org/downloads/pls/
// All you need is the "Part 1 Physical Layer Simplified Specification"

module sd_controller #(
    parameter int CLKEDGE_DIVIDER = 100, // not used: see clock divider below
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
        ST_SEND_REGREQ,                 // 14
        ST_RECEIVE_OCR_WAIT,            // 15
        ST_RECEIVE_BYTE_WAIT,           // 16
        ST_RECEIVE_BYTE,                // 17
        ST_WRITE_BLOCK_CMD,             // 18
        ST_WRITE_BLOCK_INIT,            // 19 - initialise write command
        ST_WRITE_BLOCK_DATA,            // 20 - loop through all data bytes
        ST_WRITE_BLOCK_BYTE,            // 21 - send one byte
        ST_WRITE_BLOCK_WAIT,            // 22 - wait until not busy
        ST_WRITE_STATUS_CMD,            // 23 - ask card if programming succeeded
        ST_WRITE_STATUS_R2,             // 24 - get second byte of R2 response
        ST_WRITE_STATUS_CHECK,          // 25
        ST_ERROR                        // 26 - discard unsent write data
    } state_t;

    localparam int WRITE_DATA_SIZE = 515;  // 1 start + 512 data + 2 CRC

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
    logic        HighSpeed = 1'b0;      // flag to switch to 6.25 MHz operation and back

    logic        block_read = 1'b0;
    logic        block_write = 1'b0;
    logic        block_start_ack = 1'b0;

    int unsigned byte_counter = 0;
    assign      ad_byte_count_zero = (byte_counter == 0);
    int unsigned bit_counter  = 0;
    assign      ad_bit_count = bit_counter[5:0];

    logic        cmd_mode = 1'b1;
    logic        response_mode = 1'b1;
    logic [7:0]  data_sig = 8'h00;
    assign       ad_data_sig = data_sig;
    logic [7:0]  din_latched = 8'h00;

    logic        sdhc = 1'b0;

    logic [31:0] address = 32'h0000_0000;
    int unsigned led_on_count = 0;

    logic [9:0]  write_remaining = '0;  // bytes of this block still in the write FIFO
    logic        writing = 1'b0;        // current command is a write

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

    // sdSCLK divider, from 50MHz clk: /256 = ~195kHz during init, /8 = 6.25MHz when HighSpeed=1
    always_ff @(posedge clk) begin
        clkCount <= clkCount + 8'd1;
        case (state)
            ST_RST, ST_IDLE: sclk_sig <= 1'b0;
            default: begin
                if (HighSpeed == 1) sclk_sig <= clkCount[2];
                else                sclk_sig <= clkCount[7];
            end
        endcase
        sclk_prev <= sclk_sig;  // edge detect
    end



    // Address registers (SDLBA0..SDLBA2)
    // sdsc address 0..8 (first 9 bits) always zero because each sector is 512 bytes
    always_ff @(posedge clk) begin
        if (controlWr) begin
            if (!sdhc) begin        // SDSC card
                case (controlAddr)
                    3'b010: address[16:9]  <= controlData;
                    3'b011: address[24:17] <= controlData;
                    3'b100: address[31:25] <= controlData[6:0];
                    default: ;
                endcase
            end else begin          // -- SDHC card
                // SDHC address is the 512 bytes block address. starts at bit 0
                case (controlAddr)
                    3'b010: address[7:0]   <= controlData;    // 128 k
                    3'b011: address[15:8]  <= controlData;    // 32 M
                    3'b100: address[23:16] <= controlData;    // addresses up to 8 G
                    default: ;
                endcase
            end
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
                end
                ST_INIT: begin          // 1 - cs=1, send 80 clocks
                    if (sclk_negedge) begin
                        if (bit_counter == 0) state <= ST_CMD0;
                        else                  bit_counter <= bit_counter - 1;
                    end
                end
                ST_CMD0: begin          // 2
                    if (sclk_negedge) begin
                        sdCS        <= 1'b1;
                        bit_counter  <= 55;
                        cmd_out <= 56'hff_40_00_00_00_00_95;   // GO_IDLE_STATE here, Select SPI
                        return_state <= ST_CMD8;
                        state        <= ST_SEND_CMD;
                    end
                end
                ST_CMD8: begin          // 3
                    if (sclk_negedge) begin
                        sdCS        <= 1'b1;
                        bit_counter  <= 55;
                        cmd_out <= 56'hff_48_00_00_01_aa_87;   // SEND_IF_COND
                        return_state <= ST_CMD55;
                        state        <= ST_SEND_REGREQ;
                    end
                end
		// cmd55 is the "prefix" command for ACMDs
                ST_CMD55: begin         // 4
                    if (sclk_negedge) begin
                        sdCS        <= 1'b1;
                        bit_counter  <= 55;
                        cmd_out <= 56'hff_77_00_00_00_00_01;   // APP_CMD
                        return_state <= ST_ACMD41;
                        state        <= ST_SEND_CMD;
                    end
                end
                ST_ACMD41: begin        // 5
                    if (sclk_negedge) begin
                        sdCS        <= 1'b1;
                        bit_counter  <= 55;
                        cmd_out <= 56'hff_69_40_00_00_00_77;   // SD_SEND_OP_COND
                        return_state <= ST_POLL_CMD;
                        state        <= ST_SEND_CMD;
                    end
                end
                ST_POLL_CMD: begin      // 6
                    if (sclk_negedge) begin
                        sdCS        <= 1'b1;
                        if (recv_data[0] == 1'b0) state <= ST_CMD58;
			// still busy; go round and do it again
                        else                      state <= ST_CMD55;
                    end
                end
                ST_CMD58: begin         // 7
                    if (sclk_negedge) begin
                        sdCS        <= 1'b1;
                        bit_counter  <= 55;
                        cmd_out <= 56'hff_7a_00_00_00_00_fd;   // READ_OCR
                        return_state <= ST_CARDSEL;
                        state        <= ST_SEND_REGREQ;
                    end
                end
                ST_CARDSEL: begin       // 8
                    if (sclk_negedge) begin
                        if (recv_data[31] == 1'b0) state <= ST_CMD58;   // power up not completed
                        else                       state <= ST_IDLE;
                    end
                end
                ST_IDLE: begin          // 9
                    sdCS <= 1'b1;
                    init_error <= 1'b0;
                    if (block_read || block_write) cmd_error <= 1'b0;
                    if (block_read)       state <= ST_READ_BLOCK_CMD;
                    else if (block_write) state <= ST_WRITE_BLOCK_CMD;   // fifo signal
                end
                ST_READ_BLOCK_CMD: begin    // 10 - CMD17
                    writing <= 1'b0;
                    if (sclk_negedge) begin
                        sdCS        <= 1'b1;
                        bit_counter  <= 55;
                        cmd_out <= {8'hff, 8'h51, address, 8'hff};  // CMD17 read single block
                        return_state <= ST_READ_BLOCK_WAIT;
                        state        <= ST_SEND_CMD;
                    end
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
                ST_READ_BLOCK_DATA: begin       // 12
                    if (byte_counter == 0) begin    // crc byte 2
                        bit_counter  <= 7;
                        return_state <= ST_IDLE;
                        state        <= ST_RECEIVE_BYTE;
                    end else begin      // next data byte, then crc byte 1 (both crc bytes ignored)
                        byte_counter <= byte_counter - 1;
                        bit_counter  <= 7;
                        return_state <= ST_READ_BLOCK_DATA;
                        state        <= ST_RECEIVE_BYTE;
                    end
                end
                ST_SEND_CMD: begin      // 13
                    sdCS <= 1'b0;       // assert
                    if (sclk_negedge) begin
                        if (bit_counter == 0) state <= ST_RECEIVE_BYTE_WAIT;    // command sent
                        else begin
                            bit_counter <= bit_counter - 1;
                            cmd_out <= {cmd_out[54:0], 1'b1};       // shift
                        end
                    end
                end
                // 14
                ST_SEND_REGREQ: begin
                    sdCS <= 1'b0;       // assert
                    if (sclk_negedge) begin
                        if (bit_counter == 0) state <= ST_RECEIVE_OCR_WAIT;     // command sent
                        else begin
                            bit_counter <= bit_counter - 1;
                            cmd_out <= {cmd_out[54:0], 1'b1};
                        end
                    end
                end
                // 15
                ST_RECEIVE_OCR_WAIT: begin
                    if (sclk_posedge) begin
                        if (!sdMISO) begin      // wait for zero bit
                            recv_data   <= '0;
                            bit_counter <= 38;      // already read bit 39
                            state       <= ST_RECEIVE_BYTE;
                        end
                    end
                end
                // 16
                ST_RECEIVE_BYTE_WAIT: begin
                    if (sclk_posedge) begin     // was negedge sclk_sig
                        // the first 3 bits of a data response are undefined, skip them
                        if (bit_counter != 0)
                            bit_counter <= bit_counter - 1;
                        else if (!sdMISO) begin     // wait for start bit
                            recv_data   <= '0;
			        // data mode    - already read bits 7..4
		                // command mode - already read bit 7 (start bit)
                            bit_counter <= (response_mode == 1'b0) ? 3 : 6;
                            state       <= ST_RECEIVE_BYTE;
                        end
                    end
                end
                // 17 - read 8-bit data or 8-bit R1 response or 40-bit R7 response
                ST_RECEIVE_BYTE: begin
                    if (sclk_posedge) begin
                        recv_data <= {recv_data[38:0], sdMISO};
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
                            // if real data received then flag it
                            // (byte counter = 0 for both crc bytes)
                            if ((return_state == ST_READ_BLOCK_DATA) &&
                                (byte_counter > 0))
                                readPush <= 1'b1;
                        end else
                            bit_counter <= bit_counter - 1;
                    end
                end
                // 18
                ST_WRITE_BLOCK_CMD: begin
                    writing         <= 1'b1;
                    write_remaining <= 10'd512;
                    if (sclk_negedge) begin
                        sdCS        <= 1'b1;
                        bit_counter  <= 55;
                        cmd_out <= {8'hff, 8'h58, address, 8'hff};  // CMD24 write single block
                        return_state <= ST_WRITE_BLOCK_INIT;
                        state        <= ST_SEND_CMD;
                    end
                end
                // 19
                ST_WRITE_BLOCK_INIT: begin
                    if (sclk_negedge) begin
                        byte_counter <= WRITE_DATA_SIZE;
                        state        <= ST_WRITE_BLOCK_DATA;
                    end
                end
                // 20
                ST_WRITE_BLOCK_DATA: begin
                    if ((byte_counter > 2) && (byte_counter != WRITE_DATA_SIZE))
                        write_remaining <= write_remaining - 1;     // with writePop
                    if (byte_counter == 0) begin
                        bit_counter  <= 3;      // undefined bits in data response
                        return_state <= ST_WRITE_BLOCK_WAIT;
                        state        <= ST_RECEIVE_BYTE_WAIT;
                    end else begin
                        bit_counter  <= 7;
                        byte_counter <= byte_counter - 1;
                        state        <= ST_WRITE_BLOCK_BYTE;
                    end
                end
                // 21
                ST_WRITE_BLOCK_BYTE: begin
                    if (sclk_negedge) begin     // card has sampled the last bit
                        if (bit_counter == 0)
                            state <= ST_WRITE_BLOCK_DATA;
                        else
                            bit_counter <= bit_counter - 1;
                    end
                end
                // 22
                ST_WRITE_BLOCK_WAIT: begin
                    if (sclk_posedge) begin
                        if (sdMISO) begin
                            sdCS        <= 1'b1;
                            bit_counter <= 8;
                            state       <= ST_WRITE_STATUS_CMD;
                        end
                    end
                end
                // 23 - CMD13, after 8 clocks with cs=1 so the card is byte aligned again
                ST_WRITE_STATUS_CMD: begin
                    if (sclk_negedge) begin
                        if (bit_counter != 0)
                            bit_counter <= bit_counter - 1;
                        else begin
                            bit_counter  <= 55;
                            cmd_out <= 56'hff_4d_00_00_00_00_0d;   // SEND_STATUS
                            return_state <= ST_WRITE_STATUS_R2;
                            state        <= ST_SEND_CMD;
                        end
                    end
                end
                // 24 - R1 was good
                ST_WRITE_STATUS_R2: begin
                    bit_counter  <= 7;
                    return_state <= ST_WRITE_STATUS_CHECK;
                    state        <= ST_RECEIVE_BYTE;
                end
                // 25
                ST_WRITE_STATUS_CHECK: begin
                    if (recv_data[7:0] != 8'h00) cmd_error <= 1'b1;
                    state <= ST_IDLE;
                end
                // 26 - then go to return_state
                ST_ERROR: begin
                    sdCS <= 1'b1;
                    if (write_remaining == 0) state <= return_state;
                    else                      write_remaining <= write_remaining - 1;
                end
                default: state <= ST_IDLE;
            endcase
        end
    end

    // 4. HighSpeed
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset)         HighSpeed <= 1'b0;
        else if (state == ST_RST)  HighSpeed <= 1'b0;
        else if (state == ST_IDLE) HighSpeed <= 1'b1;
    end

    // 8. cmd_mode, response_mode
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) begin
            cmd_mode <= 1'b1;
            response_mode <= 1'b1;
        end else begin
            case (state)
                ST_RST, ST_IDLE, ST_WRITE_BLOCK_WAIT: begin
                    cmd_mode <= 1'b1;       // 0=data, 1=command
                    response_mode <= 1'b1;  // 0=data, 1=command
                end
                ST_WRITE_BLOCK_CMD:     cmd_mode <= 1'b1;
                ST_WRITE_BLOCK_INIT:    cmd_mode <= 1'b0;
                ST_WRITE_BLOCK_DATA:    response_mode <= 1'b0;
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
                    if (byte_counter <= 2)
                        data_sig <= 8'hff;      // two bogus CRC, then idle high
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
