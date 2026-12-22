// VHDL SD card interface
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
//    b7     Write Data Byte can be accepted
//    b6     Read Data Byte available
//    b5     Block Busy
//    b4     Init Busy
//    b3     Unused. Read 0
//    b2     Unused. Read 0
//    b1     Unused. Read 0
//    b0     Unused. Read 0
//
// SDCONTROL (WO)
//    b7:0   0x00 Read block
//           0x01 Write block
//
//
// To read a 512-byte block from the SDCARD:
// Wait until SDSTATUS=0x80 (ensures previous cmd has completed)
// Write SDLBA0, SDLBA1 SDLBA2 to select block index to read from
// Write 0 to SDCONTROL to issue read command
// Loop 512 times:
//     Wait until SDSTATUS=0xE0 (read byte ready, block busy)
//     Read byte from SDDATA
//
// To write a 512-byte block to the SDCARD:
// Wait until SDSTATUS=0x80 (ensures previous cmd has completed)
// Write SDLBA0, SDLBA1 SDLBA2 to select block index to write to
// Write 1 to SDCONTROL to issue write command
// Loop 512 times:
//     Wait until SDSTATUS=0xA0 (block busy)
//     Write byte to SDDATA
//
// At HW level each data transfer is 515 bytes: a start byte, 512 data bytes,
// 2 CRC bytes. CRC need not be valid in SPI mode, *except* for CMD0.
//
// SDCARD specification can be downloaded from
// https://www.sdcard.org/downloads/pls/
// All you need is the "Part 1 Physical Layer Simplified Specification"

// 0	sdSCLK (pin)	Actual clock reaching the Pmod
// 1	sdMOSI (pin)	Outgoing commands/tokens
// 2	sdMISO (pin)	Actual data coming back from the card
// 3	sdCS (pin)	Chip-select framing / accidental deasserts
// 4	clkEn (debug Pmod)	Exact clock-enable ticks gating the RX block
// 5	rx_state_active	Confirms ST_RECEIVE_BYTE window
// 6	rx_sample_tick (or bit_cnt==0)	Where sdMISO is sampled vs. sdSCLK edges
// 7	sd_read_flag	Controller's byte-ready toggle
// 8	host_read_sync2	Synchronized host-ack side of the handshake
// 9	rx_ready (status[6])	Whether the Z80 can actually see each byte
// 10	block_busy (status[5])	Shows if/when the sector aborts early
// 11	n_IORQ	Bus I/O qualifiers
// 12	n_RD	Z80 IN strobe
// 13	sd_cs_port (88h–8Fh decode)	Distinguishes SDSTATUS vs SDDATA cycles
// 14–15	state[1:0] or byte_cnt_lsb	Coarse FSM/sector-progress marker

module sd_controller #(
    parameter int CLKEDGE_DIVIDER = 100  // 50MHz / 100 -> ~250kHz sdSCLK during init
) (
    output logic       sdCS,
    output logic       sdMOSI,
    input  logic       sdMISO,
    output logic       sdSCLK,
    input  logic       n_reset,
    input  logic       n_rd,
    input  logic       n_wr,
    input  logic [7:0] dataIn,
    output logic [7:0] dataOut,
    input  logic [2:0] regAddr,
    input  logic       clk,

    output logic       ad_clkEn,
    output logic [4:0]   ad_state,
    output logic [5:0]  ad_bit_count,
    output logic [3:0]  ad_byte_count,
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
        ST_IDLE,                        // 9
        ST_READ_BLOCK_CMD,              // 10
        ST_READ_BLOCK_WAIT,             // 11
        ST_READ_BLOCK_DATA,             // 12
        ST_SEND_CMD,                    // 13
        ST_SEND_REGREQ,                 // 14
        ST_RECEIVE_OCR_WAIT,            // 15
        ST_RECEIVE_BYTE_WAIT,           // 16
        ST_RECEIVE_BYTE,                // 17
        ST_WRITE_BLOCK_CMD,             // 18
        ST_WRITE_BLOCK_INIT,            // 19
        ST_WRITE_BLOCK_DATA,            // 20
        ST_WRITE_BLOCK_BYTE,            // 21
        ST_WRITE_BLOCK_WAIT             // 22
    } state_t;

    localparam int WRITE_DATA_SIZE = 515;  // 1 start + 512 data + 2 CRC

    state_t state, return_state;
    assign  ad_state = state;

    logic        sclk_sig = 1'b0;
    logic [55:0] cmd_out = '1;
    logic [39:0] recv_data = '0;

    logic [7:0]  clkCount = '0;
    logic        clkEn;
    assign      ad_clkEn = clkEn;
    logic        HighSpeed = 1'b0;      // flag to switch to 25 MHz operation and back
    logic [7:0]  status;

    logic        block_read = 1'b0;
    logic        block_write = 1'b0;
    logic        block_start_ack = 1'b0;

    int unsigned byte_counter = 0;
    assign      ad_byte_count = byte_counter[3:0];
    assign      ad_byte_count_zero = (byte_counter == 0);
    int unsigned bit_counter  = 0;
    assign      ad_bit_count = bit_counter[3:0];

    logic        cmd_mode = 1'b1;
    logic        response_mode = 1'b1;
    logic [7:0]  data_sig = 8'h00;
    logic [7:0]  din_latched = 8'h00;
    logic [7:0]  dout = 8'h00;

    logic        sdhc = 1'b0;

    logic        sd_read_flag = 1'b0;
    logic        host_read_flag = 1'b0;

    logic        sd_write_flag = 1'b0;
    logic        host_write_flag = 1'b0;

    logic        init_busy = 1'b1;
    logic        block_busy = 1'b0;

    logic [31:0] address = 32'h0000_0000;
    int unsigned led_on_count = 0;

    // Clock enable divider (slow during init, full rate when HighSpeed=1)
     always_ff @(posedge clk) begin
       if (clkCount < (CLKEDGE_DIVIDER - 1))
           clkCount <= clkCount + 8'd1;
       else
           clkCount <= 8'h00;
    end


    // In clock_enable / clkEn logic (50 MHz clk):
    // Init (HighSpeed=0): tick every CLKEDGE_DIVIDER cycles
    // HighSpeed=1: tick every 8 cycles -> 6.25 MHz toggles -> ~3.125 MHz sdSCLK
    assign clkEn = HighSpeed ? (clkCount[2:0] == 3'b000) : (clkCount == 8'h00);

    // Address registers (SDLBA0..SDLBA2)
	// sdsc address 0..8 (first 9 bits) always zero because each sector is 512 bytes
    always_ff @(posedge n_wr) begin
        if (!sdhc) begin        // SDSC card
            case (regAddr)
                3'b010: address[16:9]  <= dataIn;
                3'b011: address[24:17] <= dataIn;
                3'b100: address[31:25] <= dataIn[6:0];
                default: ;
            endcase
        end else begin          // -- SDHC card
	    // SDHC address is the 512 bytes block address. starts at bit 0
            case (regAddr)
                3'b010: address[7:0]   <= dataIn;
                3'b011: address[15:8]  <= dataIn;
                3'b100: address[23:16] <= dataIn;
                default: ;
            endcase
        end
    end

    // Register read mux
    always_comb begin
        case (regAddr)
            3'b000:  dataOut = dout;
            3'b001:  dataOut = status;
            default: dataOut = 8'h00;
        endcase
    end

    // Host write data handshake
    always_ff @(posedge n_wr) begin
        if ((regAddr == 3'b000) && (sd_write_flag == host_write_flag)) begin
            din_latched    <= dataIn;
            host_write_flag <= ~host_write_flag;
        end
    end

    // Host read data handshake
    always_ff @(posedge n_rd) begin
        if ((regAddr == 3'b000) && (sd_read_flag != host_read_flag)) begin
            host_read_flag <= ~host_read_flag;
        end
    end

    // Command register (SDCONTROL)
    always_ff @(posedge n_wr or posedge init_busy or posedge block_start_ack) begin
        if (init_busy || block_start_ack) begin
            block_read  <= 1'b0;
            block_write <= 1'b0;
        end else if (regAddr == 3'b001) begin
            if (dataIn == 8'h00) block_read  <= 1'b1;
            if (dataIn == 8'h01) block_write <= 1'b1;
        end
    end

    // 1. State, return_state, counters, and recv_data control
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) begin
            state        <= ST_RST;
            return_state <= ST_IDLE;
            byte_counter <= 0;
            bit_counter  <= 0;
            recv_data    <= '0;
        end else if (clkEn) begin
            case (state)
                ST_RST: begin
                    byte_counter <= 0;
                    bit_counter  <= 160;
                    state        <= ST_INIT;
                end
                ST_INIT: begin
                    if (bit_counter == 0) state <= ST_CMD0;
                    else                  bit_counter <= bit_counter - 1;
                end
                ST_CMD0: begin
                    bit_counter  <= 55;
                    return_state <= ST_CMD8;
                    state        <= ST_SEND_CMD;
                end
                ST_CMD8: begin
                    bit_counter  <= 55;
                    return_state <= ST_CMD55;
                    state        <= ST_SEND_REGREQ;
                end
                ST_CMD55: begin
                    bit_counter  <= 55;
                    return_state <= ST_ACMD41;
                    state        <= ST_SEND_CMD;
                end
                ST_ACMD41: begin
                    bit_counter  <= 55;
                    return_state <= ST_POLL_CMD;
                    state        <= ST_SEND_CMD;
                end
                ST_POLL_CMD: begin
                    if (recv_data[0] == 1'b0) state <= ST_CMD58;
                    else                      state <= ST_CMD55;
                end
                ST_CMD58: begin
                    bit_counter  <= 55;
                    return_state <= ST_CARDSEL;
                    state        <= ST_SEND_REGREQ;
                end
                ST_CARDSEL: begin
                    if (recv_data[31] == 1'b0) state <= ST_CMD58;
                    else                       state <= ST_IDLE;
                end
                ST_IDLE: begin
                    byte_counter <= 0;
                    if (block_read)       state <= ST_READ_BLOCK_CMD;
                    else if (block_write) state <= ST_WRITE_BLOCK_CMD;
                end
                ST_READ_BLOCK_CMD: begin
                    bit_counter  <= 55;
                    return_state <= ST_READ_BLOCK_WAIT;
                    state        <= ST_SEND_CMD;
                end
                ST_READ_BLOCK_WAIT: begin
                    if (!sclk_sig) begin
                        recv_data <= {recv_data[38:0], sdMISO};
                        if ({recv_data[6:0], sdMISO} == 8'hfe) begin
                            byte_counter <= 513;
                            bit_counter  <= 7;
                            return_state <= ST_READ_BLOCK_DATA;
                            state        <= ST_RECEIVE_BYTE;
                        end
                    end
                end
                ST_READ_BLOCK_DATA: begin
                    if (byte_counter == 1) begin
                        byte_counter <= byte_counter - 1;
                        bit_counter  <= 7;
                        return_state <= ST_READ_BLOCK_DATA;
                        state        <= ST_RECEIVE_BYTE;
                    end else if (byte_counter == 0) begin
                        bit_counter  <= 7;
                        return_state <= ST_IDLE;
                        state        <= ST_RECEIVE_BYTE;
                    end else if (sd_read_flag == host_read_flag) begin
                        byte_counter <= byte_counter - 1;
                        bit_counter  <= 7;
                        return_state <= ST_READ_BLOCK_DATA;
                        state        <= ST_RECEIVE_BYTE;
                    end
                end
                ST_SEND_CMD: begin
                    if (sclk_sig) begin
                        if (bit_counter == 0) state <= ST_RECEIVE_BYTE_WAIT;
                        else                  bit_counter <= bit_counter - 1;
                    end
                end
                ST_SEND_REGREQ: begin
                    if (sclk_sig) begin
                        if (bit_counter == 0) state <= ST_RECEIVE_OCR_WAIT;
                        else                  bit_counter <= bit_counter - 1;
                    end
                end
                ST_RECEIVE_OCR_WAIT: begin
                    if (!sclk_sig && !sdMISO) begin
                        recv_data   <= '0;
                        bit_counter <= 38;
                        state       <= ST_RECEIVE_BYTE;
                    end
                end
                ST_RECEIVE_BYTE_WAIT: begin
                    if (!sclk_sig && !sdMISO) begin
                        recv_data   <= '0;
                        bit_counter <= (response_mode == 1'b0) ? 3 : 6;
                        state       <= ST_RECEIVE_BYTE;
                    end
                end
                ST_RECEIVE_BYTE: begin
                    if (!sclk_sig) begin
                        recv_data <= {recv_data[38:0], sdMISO};
                        if (bit_counter == 0) state <= return_state;
                        else                  bit_counter <= bit_counter - 1;
                    end
                end
                ST_WRITE_BLOCK_CMD: begin
                    bit_counter  <= 55;
                    return_state <= ST_WRITE_BLOCK_INIT;
                    state        <= ST_SEND_CMD;
                end
                ST_WRITE_BLOCK_INIT: begin
                    byte_counter <= WRITE_DATA_SIZE;
                    state        <= ST_WRITE_BLOCK_DATA;
                end
                ST_WRITE_BLOCK_DATA: begin
                    if (byte_counter == 0) begin
                        return_state <= ST_WRITE_BLOCK_WAIT;
                        state        <= ST_RECEIVE_BYTE_WAIT;
                    end else if ((byte_counter == 2) || (byte_counter == 1) ||
                               (byte_counter == WRITE_DATA_SIZE) ||
                               (host_write_flag != sd_write_flag)) begin
                        bit_counter  <= 7;
                        byte_counter <= byte_counter - 1;
                        state        <= ST_WRITE_BLOCK_BYTE;
                    end
                end
                ST_WRITE_BLOCK_BYTE: begin
                    if (sclk_sig) begin
                        if (bit_counter == 0) state <= ST_WRITE_BLOCK_DATA;
                        else                  bit_counter <= bit_counter - 1;
                    end
                end
                ST_WRITE_BLOCK_WAIT: begin
                    if (!sclk_sig && sdMISO) state <= ST_IDLE;
                end
                default: state <= ST_IDLE;
            endcase
        end
    end

    // 2. sclk_sig
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) sclk_sig <= 1'b0;
        else if (clkEn) begin
            case (state)
                ST_RST, ST_IDLE: sclk_sig <= 1'b0;
                ST_INIT, ST_READ_BLOCK_WAIT, ST_SEND_CMD, ST_SEND_REGREQ,
                ST_RECEIVE_OCR_WAIT, ST_RECEIVE_BYTE_WAIT, ST_RECEIVE_BYTE,
                ST_WRITE_BLOCK_BYTE, ST_WRITE_BLOCK_WAIT:
                    sclk_sig <= ~sclk_sig;
                default: ;
            endcase
        end
    end

    // 3. sdCS
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset)         sdCS <= 1'b1;
        else if (clkEn) begin
            if (state == ST_RST)       sdCS <= 1'b1;
            else if (state == ST_INIT) sdCS <= 1'b0;
        end
    end

    // 4. HighSpeed
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset)         HighSpeed <= 1'b0;
        else if (clkEn) begin
            if (state == ST_IDLE) HighSpeed <= 1'b0;
        end
    end

    // 5. sd_read_flag
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) sd_read_flag <= 1'b0;
        else if (clkEn) begin
            if ((state == ST_RST) || (state == ST_IDLE))
                sd_read_flag <= host_read_flag;
            else if ((state == ST_RECEIVE_BYTE) && !sclk_sig &&
                     (return_state == ST_READ_BLOCK_DATA) && (byte_counter > 0))
                sd_read_flag <= ~sd_read_flag;
        end
    end

    // 6. sd_write_flag
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) sd_write_flag <= 1'b0;
        else if (clkEn) begin
            if ((state == ST_RST) || (state == ST_IDLE))
                sd_write_flag <= host_write_flag;
            else if ((state == ST_WRITE_BLOCK_DATA) && (host_write_flag != sd_write_flag))
                sd_write_flag <= ~sd_write_flag;
        end
    end

    // 7. cmd_out
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) cmd_out <= '1;
        else if (clkEn) begin
            case (state)
                ST_RST, ST_IDLE:    cmd_out <= '1;
                ST_CMD0:            cmd_out <= 56'hff_40_00_00_00_00_95;
                ST_CMD8:            cmd_out <= 56'hff_48_00_00_01_aa_87;
                ST_CMD55:           cmd_out <= 56'hff_77_00_00_00_00_01;
                ST_ACMD41:          cmd_out <= 56'hff_69_40_00_00_00_77;
                ST_CMD58:           cmd_out <= 56'hff_7a_00_00_00_00_fd;
                ST_READ_BLOCK_CMD:  cmd_out <= {8'hff, 8'h51, address, 8'hff};
                ST_WRITE_BLOCK_CMD: cmd_out <= {8'hff, 8'h58, address, 8'hff};
                ST_SEND_CMD, ST_SEND_REGREQ:
                    if (sclk_sig) cmd_out <= {cmd_out[54:0], 1'b1};
                default: ;
            endcase
        end
    end

    // 8. cmd_mode
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) cmd_mode <= 1'b1;
        else if (clkEn) begin
            case (state)
                ST_RST, ST_IDLE, ST_WRITE_BLOCK_CMD, ST_WRITE_BLOCK_WAIT: cmd_mode <= 1'b1;
                ST_WRITE_BLOCK_INIT:                                       cmd_mode <= 1'b0;
                default: ;
            endcase
        end
    end

    // 9. response_mode
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) response_mode <= 1'b1;
        else if (clkEn) begin
            case (state)
                ST_RST, ST_IDLE, ST_WRITE_BLOCK_WAIT: response_mode <= 1'b1;
                ST_WRITE_BLOCK_DATA:                  response_mode <= 1'b0;
                default: ;
            endcase
        end
    end

    // 10. init_busy
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) init_busy <= 1'b1;
        else if (clkEn) begin
            if (state == ST_RST)       init_busy <= 1'b1;
            else if (state == ST_IDLE) init_busy <= 1'b0;
        end
    end

    // 11. block_busy
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) block_busy <= 1'b0;
        else if (clkEn) begin
            case (state)
                ST_IDLE:                                   block_busy <= 1'b0;
                ST_READ_BLOCK_CMD, ST_WRITE_BLOCK_CMD:     block_busy <= 1'b1;
                default: ;
            endcase
        end
    end

    // 12. block_start_ack
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) block_start_ack <= 1'b0;
        else if (clkEn) begin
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
        else if (clkEn) begin
            if ((state == ST_CARDSEL) && (recv_data[31] == 1'b1))
                sdhc <= recv_data[30];
        end
    end

    // 14. dout
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) dout <= 8'h00;
        else if (clkEn) begin
            if (state == ST_IDLE)
                dout <= 8'h00;
            else if ((state == ST_RECEIVE_BYTE) && !sclk_sig &&
                     (return_state == ST_READ_BLOCK_DATA) && (byte_counter > 0))
                dout <= recv_data[7:0];
        end
    end

    // 15. data_sig
    always_ff @(posedge clk or negedge n_reset) begin
        if (!n_reset) data_sig <= '1;
        else if (clkEn) begin
            case (state)
                ST_IDLE: data_sig <= '1;
                ST_WRITE_BLOCK_DATA: begin
                    if ((byte_counter == 2) || (byte_counter == 1)) data_sig <= 8'hff;
                    else if (byte_counter == WRITE_DATA_SIZE)         data_sig <= 8'hfe;
                    else if (host_write_flag != sd_write_flag)        data_sig <= din_latched;
                end
                ST_WRITE_BLOCK_BYTE: begin
                    if (sclk_sig) data_sig <= {data_sig[6:0], 1'b1};
                end
                default: ;
            endcase
        end
    end

    assign sdSCLK = sclk_sig;
    assign sdMOSI = cmd_mode ? cmd_out[55] : data_sig[7];

    assign status[7]   = (host_write_flag == sd_write_flag) ? 1'b1 : 1'b0;
    assign status[6]   = (host_read_flag  != sd_read_flag)  ? 1'b1 : 1'b0;
    assign status[5]   = block_busy;
    assign status[4]   = init_busy;
    assign status[3:0] = 4'b0000;
    assign red = status[7:4];

    // Synchronous drive LED stretcher
    always_ff @(posedge clk) begin
        if (block_busy || init_busy) begin
            led_on_count <= 200;
            driveLED     <= 1'b1;
        end else if (led_on_count > 0) begin
            led_on_count <= led_on_count - 1;
            driveLED     <= 1'b1;
        end else begin
            driveLED     <= 1'b0;
        end
    end

endmodule
