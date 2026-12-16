//==============================================================================
// Module  : icg_cell
// Project : SPARK-X1000 Mini SoC
// Desc    : Glitch-Free Integrated Clock Gating Cell (Active-Low Latch + AND)
//           Replace with foundry standard ICG cell (e.g. CKLNQD/TLATNTSCA)
//           during ASIC synthesis.
//==============================================================================
`timescale 1ns/1ps

module icg_cell (
    input  wire clk_in,
    input  wire en_in,
    input  wire test_en,
    output wire clk_out
);

    reg en_latched;

    /* verilator lint_off LATCH */
    always @(clk_in or en_in or test_en) begin
        if (!clk_in) begin
            en_latched = en_in | test_en;
        end
    end
    /* verilator lint_on LATCH */

    assign clk_out = clk_in & en_latched;

endmodule
