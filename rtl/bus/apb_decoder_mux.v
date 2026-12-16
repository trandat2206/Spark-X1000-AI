//==============================================================================
// Module  : apb_decoder_mux
// Project : SPARK-X1000 Mini SoC (IP #3: AHB-to-APB Synchronous Bridge)
// Desc    : 4 KB Slot One-Hot PSEL Decoder & APB Slave Response Multiplexer
//==============================================================================
`timescale 1ns/1ps

module apb_decoder_mux #(
    parameter NUM_SLAVES = 2 // 2 for APB1 (ATIM, SPI), 4 for APB2 (GPIO..UART)
) (
    // From ahb_apb_bridge_fsm
    input  wire                     psel_req_i,
    input  wire [3:0]               paddr_slot_i,

    // One-Hot PSEL Vector to APB Peripherals
    output reg  [NUM_SLAVES-1:0]    psel_o,

    // Flattened APB Slave Response Vectors
    input  wire [NUM_SLAVES*32-1:0] prdata_s_i,
    input  wire [NUM_SLAVES-1:0]    pready_s_i,
    input  wire [NUM_SLAVES-1:0]    pslverr_s_i,

    // Multiplexed Response back to ahb_apb_bridge_fsm
    output reg  [31:0]              prdata_o,
    output reg                      pready_o,
    output reg                      pslverr_o
);

    integer i;
    integer j;

    //--------------------------------------------------------------------------
    // 1. One-Hot PSEL Decoder (4 KB per Slave Slot)
    //--------------------------------------------------------------------------
    always @(*) begin
        psel_o = {NUM_SLAVES{1'b0}};
        if (psel_req_i) begin
            for (i = 0; i < NUM_SLAVES; i = i + 1) begin
                if ({28'd0, paddr_slot_i} == i) begin
                    psel_o[i] = 1'b1;
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // 2. APB Slave Response Multiplexer (Default Error Fallback for Unmapped)
    //--------------------------------------------------------------------------
    always @(*) begin
        prdata_o  = 32'h0000_0000;
        pready_o  = 1'b1;
        pslverr_o = 1'b1;
        for (j = 0; j < NUM_SLAVES; j = j + 1) begin
            if ({28'd0, paddr_slot_i} == j) begin
                prdata_o  = prdata_s_i[j*32 +: 32];
                pready_o  = pready_s_i[j];
                pslverr_o = pslverr_s_i[j];
            end
        end
    end

endmodule
