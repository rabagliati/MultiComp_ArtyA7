// queue.v
`timescale 10ns/1ns

// queue with first-in first-out operation. 

module queue
#(parameter DWIDTH = 4,  // number of bits in each data
            AWIDTH = 4   // total addresses = 2^4
) (
    input   wire clk, reset,
    input   wire read_cmd, write_cmd, // read and write command 
    input   wire [DWIDTH-1:0] write_data,  // write data to FIFO
    output  wire [DWIDTH-1:0] read_data,  // read data from FIFO
    output  wire half,
    output logic full,  // no space to write in FIFO
    output logic empty // nothing to read from FIFO
);

logic [DWIDTH-1:0] queue_reg [1<<AWIDTH];

// pointer-front is for reading
// pointer-rear is for writing
// how full
logic     [AWIDTH-1:0]  front_reg,  rear_reg,  count_reg;
wire      [AWIDTH-1:0]  front_next, rear_next;

assign  front_next = front_reg + 1;
assign  rear_next  = rear_reg + 1;

assign  read_data   = queue_reg[front_reg];
assign  half        = count_reg[AWIDTH-1];
assign  full        = (count_reg == {AWIDTH{1'b1}});
assign  empty       = (count_reg == 0);

// status of the queue and location of pointers i.e. front and rear
always_ff @(posedge clk) begin
    if (reset) begin
        front_reg <= 0;
        rear_reg <= 0;
        count_reg <= 0;
    end
    else begin
        // no operation for {write_cmd, read_cmd} = 00 

        // only read operation
        if ({write_cmd, read_cmd} == 2'b01) begin // write = 0, read = 1
            if (~empty) begin // not empty
                front_reg <= front_next;
                count_reg <= count_reg - 1;
            end
        end
        // only write operation
        else if ({write_cmd, read_cmd} == 2'b10) begin // write = 1, read = 0 
            if (~full) begin
                queue_reg[rear_reg] <= write_data; 

                rear_reg <= rear_next;
                count_reg <= count_reg + 1;
            end
        end
        // both read and write operation
        else if ({write_cmd, read_cmd} == 2'b11) begin // write = 1, read = 1 
            queue_reg[rear_reg] <= write_data; 

            front_reg <= front_next;
            rear_reg <= rear_next;
        end
    end
end

endmodule
