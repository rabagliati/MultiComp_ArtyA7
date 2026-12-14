`timescale 1ns / 1ps

module Z80_CPM_BASIC_ROM #(
    parameter int ADDR_WIDTH = 13,
    parameter int DEPTH      = 8192,
    // BASIC.mem jumps straight to Microsoft Basic -
    // BASMON.mem ??
    // monitor.mem ?
    // GS32kwithmon.mem boots, displays, hangs
    // SCMonitor-v100-R1-RC2014-08k-ROM.mem
    parameter string MEM_FILE = "SCMonitor-v100-R1-RC2014-08k-ROM.mem"
) (
    input  logic [ADDR_WIDTH-1:0] address,
    input  logic                  clock,
    output logic [7:0]            q
);

    (* rom_style = "block" *) logic [7:0] rom_mem [0:DEPTH-1];

    initial begin
        $readmemh(MEM_FILE, rom_mem);
    end

    always_ff @(posedge clock) begin
        q <= rom_mem[address];
    end

endmodule
