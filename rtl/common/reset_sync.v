//==============================================================================
// Module  : reset_sync
// Project : SPARK-X1000 Mini SoC
// Desc    : Asynchronous Assert, Synchronous Deassert Reset Synchronizer
//==============================================================================
`timescale 1ns/1ps

module reset_sync #(
    parameter STAGES = 2
) (
    input  wire clk,
    input  wire async_rst_n,
    output wire sync_rst_n
);

    reg [STAGES-1:0] rst_pipe;

    always @(posedge clk or negedge async_rst_n) begin
        if (!async_rst_n) begin
            rst_pipe <= {STAGES{1'b0}};
        end else begin
            rst_pipe <= {rst_pipe[STAGES-2:0], 1'b1};
        end
    end

    assign sync_rst_n = rst_pipe[STAGES-1];

endmodule
