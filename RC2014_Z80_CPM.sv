// This file is copyright by Grant Searle 2014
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

// converted to SystemVerilog - andyr

module MicrocomputerZ80CPM #(
    // 50MHz master input clock:
    // Baud Increment: 115200=2416, 38400=805, 19200=403, 9600=201, 4800=101, 2400=50
    parameter int baud_increment = 2416
) (
    input  logic        CLK100MHZ,

    input  logic        uart_rx,
    output logic        uart_tx,

    output logic        uart2_dtr = 1'b1,
    output logic        uart2_rts = 1'b1,
    input  logic        uart2_cts,
    output logic        uart2_tx,
    input  logic        uart2_rx,

    output logic        sdCS,
    output logic        sdMOSI,
    input  logic        sdMISO,
    output logic        sdSCLK,

    input  logic [3:0]  sw,
    input  logic [3:0]  btn,
    output logic [3:0]  led,

    output logic [2:0]  rgb0,
    output logic [2:0]  rgb1,
    output logic [2:0]  rgb2,
    output logic [2:0]  rgb3,
    output logic        ck_scl,

    output logic [15:0] address,
    output logic [7:0]  data,
    input  logic        N_RESET
);

    logic [15:0] reset_counter = 16'h0000;
    logic        reset_n_internal = 1'b0;  // Active-low internal reset

    logic        n_WR;
    logic        n_RD;
    logic [15:0] cpuAddress;
    logic [7:0]  cpuDataOut;
    logic [7:0]  cpuDataIn;

    logic [7:0]  basRomData;
    logic [7:0]  internalRam1DataOut;
    logic [7:0]  interface1DataOut;
    logic [7:0]  interface2DataOut;

    logic [7:0]  rdFifoIn;
    logic [7:0]  rdFifoOut;
    logic        rdFifoPush;
    logic        rdFifoEmpty;
    logic        rdFifoFull;
    logic        rdFifoHalf;
    wire         rdFifoPop;

    logic [7:0]  wrFifoIn;
    logic [7:0]  wrFifoOut;
    logic        wrFifoPush;
    logic        wrFifoEmpty;
    logic        wrFifoFull;
    logic        wrFifoHalf;
    wire         wrFifoPop;

    logic        n_memWR;
    logic        n_memRD;

    logic        n_ioWR;
    logic        n_ioRD;
    wire         ioRD, ioWR;

    wire         n_sdCard_rd, n_sdCard_st, n_sdCard_inf;

    logic        n_MREQ  = 1'b1;
    logic        n_IORQ  = 1'b1;
    logic        n_M1;

    logic        n_int1  = 1'b1;
    logic        n_int2  = 1'b1;

    logic        n_internalRam1CS;
    logic        n_switchesCS;
    logic        n_basRomCS;
    logic        n_interface1CS;
    logic        n_interface2CS;
    logic        sdCard_wr;
    logic        init_busy;
    logic        block_busy;
    logic        sd_cmd_error;
    logic        sd_init_error;
    logic        sd_crc_on;       // card accepted CMD59, CRCs are being checked

    logic [15:0] serialClkCount = 16'h0000;
    logic [5:0]  cpuClkCount    = 6'd0;
    logic        cpuClock       = 1'b0;
    logic        serialClock;

    logic        ram1_wren;
    logic        io1_nwr;
    logic        io1_nrd;
    logic        io2_nwr;
    logic        io2_nrd;
    logic        uart_tx_s;

    // CPM ROM disable flag ($38)
    reg          n_RomActive;

    // RGB LEDs: 4 LEDs x 3 channels x 8-bit brightness
    logic [7:0]  rgb_leds [0:3][0:2];
    logic [2:0]  rgb_out  [0:3];
    logic [10:0] pwm_cnt  = 11'd0;

    logic [7:0]  switchesDataOut;

    logic        clk = 1'b0;

    // 100 MHz -> 50 MHz system clock
    always_ff @(posedge CLK100MHZ) begin
        clk <= ~clk;
    end

    // Read/write strobes

    assign n_ioWR  = n_WR | n_IORQ;
    assign n_memWR = n_WR | n_MREQ;
    assign n_ioRD  = n_RD | n_IORQ;
    assign n_memRD = n_RD | n_MREQ;
    // ioRD, ioWR is asserted for multiple clk cycles. we need a single cycle versions
    logic        prev_ioRD, prev_ioWR;
    always_ff @(posedge clk) begin
        prev_ioRD <= n_ioRD;
        prev_ioWR <= n_ioWR;
    end
    assign       ioRD = ~prev_ioRD && n_ioRD;   // rising edge, end of cycle, positive logic
    assign       ioWR = prev_ioWR && ~n_ioWR;   // falling edge, beginning of cycle, positive logic

    // assign address = cpuAddress;
    assign data[7:0] = cpuDataOut;

    // assign led[0] = ~n_interface1CS;
    // assign led[1] = ~n_sdCardCS;
    // assign led[2] = 1'b0;
    // led[3] driven by sd1.driveLED

    // Disable ROM on OUT ($38), re-enable on async N_RESET
    always_ff @(posedge clk) begin
        if (!N_RESET) begin
            n_RomActive <= 1'b0;
        end else if (ioWR && (cpuAddress[7:0] == 8'h38)) begin
            n_RomActive <= 1'b1;
        end
    end

    // Power-on / reset stretch counter
    always_ff @(posedge clk) begin
        if (!N_RESET) begin
            reset_counter    <= 16'h0000;
            reset_n_internal <= 1'b0;
        end else if (reset_counter != 16'hFFFF) begin
            reset_counter    <= reset_counter + 16'd1;
            reset_n_internal <= 1'b0;
        end else begin
            reset_n_internal <= 1'b1;
        end
    end

    // CPU
    t80s #(
        .Mode   (1),
        .T2Write(1),
        .IOWait (0)
    ) cpu1 (
        .RESET_n (reset_n_internal),
        .CLK_n   (cpuClock),
        .WAIT_n  (1'b1),
        .INT_n   (1'b1),
        .NMI_n   (1'b1),
        .BUSRQ_n (1'b1),
        .M1_n    (n_M1),
        .MREQ_n  (n_MREQ),
        .IORQ_n  (n_IORQ),
        .RD_n    (n_RD),
        .WR_n    (n_WR),
        .A       (cpuAddress),
        .DI      (cpuDataIn),
        .\DO      (cpuDataOut)
    );

    // ROM
    Z80_CPM_BASIC_ROM rom1 (
        .address (cpuAddress[12:0]),
        .clock   (clk),
        .q       (basRomData)
    );

    // RAM
    assign ram1_wren = ~(n_memWR | n_internalRam1CS);

    InternalRam64K ram1 (
        .address (cpuAddress),
        .clock   (clk),
        .data    (cpuDataOut),
        .wren    (ram1_wren),
        .q       (internalRam1DataOut)
    );

    // Serial I/O
    assign io1_nwr = n_interface1CS | n_ioWR;
    assign io1_nrd = n_interface1CS | n_ioRD;
    assign io2_nwr = n_interface2CS | n_ioWR;
    assign io2_nrd = n_interface2CS | n_ioRD;

    assign ck_scl  = uart_tx_s;
    assign uart_tx = uart_tx_s;

    bufferedUART io1 (
        .clk     (clk),
        .n_wr    (io1_nwr),
        .n_rd    (io1_nrd),
        .n_int   (n_int1),
        .regSel  (cpuAddress[0]),
        .dataIn  (cpuDataOut),
        .dataOut (interface1DataOut),
        .rxClock (serialClock),
        .txClock (serialClock),
        .rxd     (uart_rx),
        .txd     (uart_tx_s),
        .n_cts   (1'b0),
        .n_dcd   (1'b0)
    );

    bufferedUART io2 (
        .clk     (clk),
        .n_wr    (io2_nwr),
        .n_rd    (io2_nrd),
        .n_int   (n_int2),
        .regSel  (cpuAddress[0]),
        .dataIn  (cpuDataOut),
        .dataOut (interface2DataOut),
        .rxClock (serialClock),
        .txClock (serialClock),
        .rxd     (uart2_rx),
        .txd     (uart2_tx),
        .n_cts   (1'b0),
        .n_dcd   (1'b0)
    );

    logic [4:0]  ad_state;
    logic [5:0]  ad_bit_count;
    logic [7:0]  ad_data_sig;
    logic [3:0]  ad_byte_count;
    logic        ad_byte_count_zero;

    wire [7:0] instruction = cpuDataIn;
    wire is_m1_fetch = ~n_M1;

    wire is_jp_any   = (instruction == 8'hC3) ||                    // JP nn
                       (instruction == 8'hE9) ||                    // JP (HL)
                       ((instruction & 8'hC7) == 8'hC2);            // JP cc, nn (NZ,Z,NC,C,PO,PE,P,M)

    wire is_jr_any   = (instruction == 8'h18) ||                    // JR d
                       (instruction == 8'h10) ||                    // DJNZ d
                       ((instruction & 8'hE7) == 8'h20);            // JR cc, d (NZ,Z,NC,C)

    wire is_call_any = (instruction == 8'hCD) ||                    // CALL nn
                       ((instruction & 8'hC7) == 8'hC4);            // CALL cc, nn

    wire is_ret_any  = (instruction == 8'hC9) ||                    // RET
                       ((instruction & 8'hC7) == 8'hC0);            // RET cc

    wire is_rst_any  = ((instruction & 8'hC7) == 8'hC7);            // RST p

    wire is_flow_opc = is_m1_fetch && (
                           is_jp_any   ||
                           is_jr_any   ||
                           is_call_any ||
                           is_ret_any  ||
                           is_rst_any
                       );

    // monitor mux
    always_comb begin
        if (sw[0]) begin
            address[15:1] = cpuAddress[15:1];
            address[0]    = is_flow_opc;
        end else begin
            // address[7:0] = rdFifoOut;
            // address[8] = n_interface1CS;
            // address[9] = n_interface2CS;
            // address[10] = ad_byte_count_zero;
            address[4:0] = ad_state;
            address[5] =  wrFifoEmpty;
            address[6] =  wrFifoHalf;
            address[7] =  wrFifoPush;

            address[11:8] = wrFifoOut[3:0];
            // address[9] =  ad_byte_count_zero;
            // address[10] = ad_data_sig[6];
            // address[11] = ad_data_sig[7];
            address[12] = sdCS;
            address[13] = sdSCLK;
            address[14] = sdMOSI;
            address[15] = sdMISO;
        end
    end

    // assign address[10] = cpuAddress[0];
    // assign address[12] = uart_rx;
    // assign address[13] = uart_tx_s;
    // assign address[14] = uart2_rx;
    // assign address[15] = uart2_tx;

    // assign address[7:0] = fifoOut;
    // assign address[8] = ~n_sdCard_fifo;
    // assign address[9] = fifoPush;

    sd_controller sd1 (
        .sdCS,                             // output
        .sdMOSI,                           // output
        .sdMISO,                            // input
        .sdSCLK,                           // output
        .controlWr      (sdCard_wr),        // input
        .controlData    (cpuDataOut),       // input
        .controlAddr    (cpuAddress[2:0]),  // input

        .readData       (rdFifoIn),        // output
        .readPush       (rdFifoPush),      // output

        .writeData      (wrFifoOut),        // input
        .writePop       (wrFifoPop),      // output

        .init_busy,                        // output
        .block_busy,                       // output
        .cmd_error      (sd_cmd_error),    // output
        .init_error     (sd_init_error),   // output
        .crc_on         (sd_crc_on),       // output
        .n_reset        (reset_n_internal), // input
        .clk,                               // input
        .ad_state,
        .ad_bit_count,
        .ad_data_sig,
        .ad_byte_count_zero
        // .driveLED (led[3])
    );

    // RGB LEDs ($90-$9B)
    always_ff @(posedge clk) begin
        pwm_cnt <= pwm_cnt + 11'd1;
    end

    always_ff @(posedge clk) begin
        if (!n_ioWR && (cpuAddress[7:4] == 4'b1001)) begin
            int unsigned led_num;
            int unsigned rgb_ch;
            led_num = cpuAddress[3:2];
            rgb_ch  = cpuAddress[1:0];
            if (rgb_ch < 3) begin
                rgb_leds[led_num][rgb_ch] <= cpuDataOut;
            end
        end
    end

    genvar l, c;
    generate
        for (l = 0; l < 4; l++) begin : gen_leds
            for (c = 0; c < 3; c++) begin : gen_ch
                assign rgb_out[l][c] = (rgb_leds[l][c] > pwm_cnt) ? 1'b1 : 1'b0;
            end
        end
    endgenerate

    assign rgb0 = rgb_out[0];
    assign rgb1 = rgb_out[1];
    assign rgb2 = rgb_out[2];
    assign rgb3 = rgb_out[3];

    // Switches & buttons ($9C)
    assign switchesDataOut = {btn, sw};

    // Chip selects
    assign n_basRomCS       = ((cpuAddress[15:13] == 3'b000) && !n_RomActive) ? 0 : 1; // 8K at 0000h
    assign n_interface1CS   = ((cpuAddress[7:1] == 7'b1000000) && (!n_ioWR || !n_ioRD)) ? 0 : 1; // $80-$81
    assign n_interface2CS   = ((cpuAddress[7:1] == 7'b0100000) && (!n_ioWR || !n_ioRD)) ? 0 : 1; // $40-$41
    assign sdCard_wr    = ((cpuAddress[7:3] == 5'b10001)   && (ioWR)); // $88-$8F positive logic
    assign n_sdCard_rd      = ((cpuAddress[7:0] == 8'h88)      && (!n_ioRD))            ? 0 : 1; // $88
    assign n_sdCard_st      = ((cpuAddress[7:0] == 8'h89)      && (!n_ioRD))         ? 0 : 1; // $89
    assign n_sdCard_inf     = ((cpuAddress[7:0] == 8'h8A)      && (!n_ioRD))         ? 0 : 1; // $8A
    assign n_switchesCS     = ((cpuAddress[7:0] == 8'h9C)      && (!n_ioRD))         ? 0 : 1; // $9C
    assign n_internalRam1CS = ~n_basRomCS;

    assign rdFifoPop    = ((cpuAddress[7:0] == 8'h88) && ioRD); // $88 - blip
    assign wrFifoPush   = ((cpuAddress[7:0] == 8'h88) && ioWR); // $88 - blip

    queue #(
        .DWIDTH(8),
        .AWIDTH(9)
    ) _sdRdFifo (
        .clk        (clk),
        .read_cmd   (rdFifoPop),              // input
        .write_cmd  (rdFifoPush),
        .write_data (rdFifoIn),    // write data to FIFO
        .read_data  (rdFifoOut),    // read data from FIFO
        .full       (rdFifoFull),         // no space to write in FIFO
        .empty      (rdFifoEmpty),        // nothing to read from FIFO
        .half       (rdFifoHalf),
        .reset      (~reset_n_internal)
    );

    queue #(
        .DWIDTH(8),
        .AWIDTH(10)
    ) _sdWrFifo (
        .clk        (clk),
        .read_cmd   (wrFifoPop),              // input
        .write_cmd  (wrFifoPush),
        .write_data (cpuDataOut),    // write data to FIFO
        .read_data  (wrFifoOut),    // read data from FIFO
        .full       (wrFifoFull),         // no space to write in FIFO
        .empty      (wrFifoEmpty),        // nothing to read from FIFO
        .half       (wrFifoHalf),
        .reset      (~reset_n_internal)
    );

    // CPU read data mux
    always_comb begin
        if (!n_interface1CS)      cpuDataIn = interface1DataOut;
        else if (!n_interface2CS) cpuDataIn = interface2DataOut;
        else if (!n_switchesCS)   cpuDataIn = switchesDataOut;
        else if (!n_sdCard_rd)    cpuDataIn = rdFifoOut;
        else if (!n_sdCard_st)    cpuDataIn = { ~wrFifoFull, !rdFifoEmpty, block_busy, init_busy, sd_cmd_error, sd_init_error, 2'b00 } ;
        else if (!n_sdCard_inf)   cpuDataIn = { 7'b0, sd_crc_on };
        else if (!n_basRomCS)     cpuDataIn = basRomData;
        else if (!n_internalRam1CS) cpuDataIn = internalRam1DataOut;
        else                      cpuDataIn = 8'hFF;
    end

    assign led        = { ~wrFifoFull, !rdFifoEmpty, block_busy, init_busy };

    // Clock dividers & DDS baud generator
    assign serialClock = serialClkCount[15];

    always_ff @(posedge clk) begin
        if (cpuClkCount < 6'd4) cpuClkCount <= cpuClkCount + 6'd1;
        else                    cpuClkCount <= 6'd0;

        cpuClock <= (cpuClkCount < 6'd2) ? 1'b0 : 1'b1;

        serialClkCount <= serialClkCount + baud_increment;
    end

endmodule
