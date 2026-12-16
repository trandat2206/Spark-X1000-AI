//==============================================================================
// Module  : sram_array_39x16k
// Project : SPARK-X1000 Mini SoC (IP #4: SRAM Controller)
// Desc    : Single-Port Synchronous SRAM Macro (16,384 Words x 39 Bits = 64 KB + ECC)
//           Directly synthesizable to FPGA BRAM or swappable with Foundry SRAM
//==============================================================================
`timescale 1ns/1ps

module sram_array_39x16k #(
    parameter ADDR_W = 14 // 2^14 = 16,384 words = 64 KB payload
) (
    input  wire              clk,
    input  wire              cs,
    input  wire              we,
    input  wire [ADDR_W-1:0] addr,
    input  wire [38:0]       din,
    output reg  [38:0]       dout
);

    localparam integer DEPTH = (1 << ADDR_W);

    reg [38:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (cs) begin
            if (we) begin
                mem[addr] <= din;
            end else begin
                dout <= mem[addr];
            end
        end
    end

endmodule
