`timescale 1ns / 1ps

module InternalRam64K (
    input  logic [15:0] address,
    input  logic        clock,
    input  logic [7:0]  data,
    input  logic        wren,
    output logic [7:0]  q
);
    (* ram_style = "block" *) logic [7:0] ram_store [0:65535];

    always_ff @(posedge clock) begin
        if (wren) begin
            ram_store[address] <= data;
        end
        q <= ram_store[address];
    end
endmodule
