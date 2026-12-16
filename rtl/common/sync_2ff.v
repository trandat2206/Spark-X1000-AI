//==============================================================================
// Module  : sync_2ff
// Project : SPARK-X1000 Mini SoC
// Desc    : 2-stage Flip-Flop CDC Synchronizer (Verilog-2001 Synthesizable)
//==============================================================================
`timescale 1ns/1ps

module sync_2ff #(
    parameter WIDTH   = 1,
    parameter RST_VAL = 0
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire [WIDTH-1:0] d_in,
    output wire [WIDTH-1:0] q_out
);

    localparam [WIDTH-1:0] RST_VAL_VEC = RST_VAL;

    reg [WIDTH-1:0] sync_ff1;
    reg [WIDTH-1:0] sync_ff2;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sync_ff1 <= RST_VAL_VEC;
            sync_ff2 <= RST_VAL_VEC;
        end else begin
            sync_ff1 <= d_in;
            sync_ff2 <= sync_ff1;
        end
    end

    assign q_out = sync_ff2;

endmodule
