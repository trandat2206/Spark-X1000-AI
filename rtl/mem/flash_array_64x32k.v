//==============================================================================
// Module  : flash_array_64x32k
// Project : SPARK-X1000 Mini SoC (IP #5: Flash Controller)
// Desc    : Behavioral Embedded NOR Flash Array Macro (256 KB = 32,768 x 64-bit)
//           - Erased state = all 1s (64'hFFFF_FFFF_FFFF_FFFF)
//           - True NOR eFlash physics: Program only clears bits (1 -> 0)
//           - Optional $readmemh firmware preload via INIT_HEX_FILE parameter
//==============================================================================
`timescale 1ns/1ps

module flash_array_64x32k #(
    parameter LINE_ADDR_W   = 15, // 2^15 = 32,768 double-words x 8 bytes = 256 KB
    parameter INIT_HEX_FILE = ""  // Optional hex file for SoC Bootloader/Firmware
) (
    input  wire                   clk,

    // Synchronous 64-bit Read Port (shared between AHB Read/Prefetch & PE Pre-Check)
    input  wire                   rd_en,
    input  wire [LINE_ADDR_W-1:0] rd_addr,
    output reg  [63:0]            rd_dout,

    // Program (32-bit word) & Erase (64-bit line) Write Port from flash_pe_fsm
    input  wire                   pe_prog_en,
    input  wire                   pe_erase_en,
    input  wire [LINE_ADDR_W-1:0] pe_addr,
    input  wire                   pe_word_hi,  // 0 = lower 32-bit, 1 = upper 32-bit
    input  wire [31:0]            pe_prog_data
);

    localparam integer NUM_LINES = (1 << LINE_ADDR_W);

    reg [63:0] mem [0:NUM_LINES-1];

`ifndef SYNTHESIS
    integer idx;
    initial begin
        for (idx = 0; idx < NUM_LINES; idx = idx + 1) begin
            mem[idx] = 64'hFFFF_FFFF_FFFF_FFFF;
        end
        if (INIT_HEX_FILE != "") begin
            $readmemh(INIT_HEX_FILE, mem);
        end
    end
`endif

    wire [63:0] prog_and_mask;
    assign prog_and_mask = pe_word_hi ? {pe_prog_data, 32'hFFFF_FFFF}
                                      : {32'hFFFF_FFFF, pe_prog_data};

    always @(posedge clk) begin
        if (pe_erase_en) begin
            mem[pe_addr] <= 64'hFFFF_FFFF_FFFF_FFFF;
        end else if (pe_prog_en) begin
            // True NOR eFlash physical behavior: programming can only pull 1 -> 0
            mem[pe_addr] <= mem[pe_addr] & prog_and_mask;
        end

        if (rd_en) begin
            rd_dout <= mem[rd_addr];
        end
    end

endmodule
