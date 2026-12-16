//==============================================================================
// Module  : ahb_decoder
// Project : SPARK-X1000 Mini SoC (IP #2: AHB Bus Matrix)
// Desc    : Per-Master Global Address Decoder (S0..S6 + S_DEF), Boot Remap,
//           and Data-Phase Response Multiplexer
//==============================================================================
`timescale 1ns/1ps

module ahb_decoder (
    input  wire        hclk,
    input  wire        hreset_n,
    input  wire        boot_remap,

    // From ahb_input_stage
    input  wire        pend_valid_i,
    input  wire        req_valid_i,
    input  wire [31:0] addr_i,

    // One-Hot Slave Request Outputs (Address Phase)
    output reg  [6:0]  sel_s_o,
    output reg         sel_def_o,

    // Acceptance Feedback from 7 Output Stages + Per-Master Default Slave
    input  wire [6:0]  accept_s_i,
    input  wire        accept_def_i,
    output wire        addr_accept_o,

    // Slave Data-Phase Responses (S0..S6 + Default Slave)
    input  wire [31:0] hrdata_s0_i, input wire hreadyout_s0_i, input wire hresp_s0_i,
    input  wire [31:0] hrdata_s1_i, input wire hreadyout_s1_i, input wire hresp_s1_i,
    input  wire [31:0] hrdata_s2_i, input wire hreadyout_s2_i, input wire hresp_s2_i,
    input  wire [31:0] hrdata_s3_i, input wire hreadyout_s3_i, input wire hresp_s3_i,
    input  wire [31:0] hrdata_s4_i, input wire hreadyout_s4_i, input wire hresp_s4_i,
    input  wire [31:0] hrdata_s5_i, input wire hreadyout_s5_i, input wire hresp_s5_i,
    input  wire [31:0] hrdata_s6_i, input wire hreadyout_s6_i, input wire hresp_s6_i,
    input  wire [31:0] hrdata_def_i,input wire hreadyout_def_i,input wire hresp_def_i,

    // Multiplexed Data-Phase Response back to ahb_input_stage
    output reg  [31:0] data_hrdata_o,
    output reg         data_hready_o,
    output reg         data_hresp_o
);

    //--------------------------------------------------------------------------
    // 1. Global Address Map Decoding (Strict One-Hot)
    //    S0 (Flash)  : 0x0000_0000-0x0003_FFFF (remap=0), 0x0800_0000-0x0803_FFFF, 0x4002_3000-3FFF
    //    S1 (SRAM)   : 0x0000_0000-0x0000_FFFF (remap=1), 0x2000_0000-0x2000_FFFF, 0x4002_4000-4FFF
    //    S2 (SYSCTRL): 0x4002_0000-0x4002_0FFF
    //    S3 (INTC)   : 0x4002_1000-0x4002_1FFF
    //    S4 (DMA CSR): 0x4002_2000-0x4002_2FFF
    //    S5 (APB1 Br): 0x4001_0000-0x4001_FFFF
    //    S6 (APB2 Br): 0x4000_0000-0x4000_FFFF
    //    S_DEF       : 0x0001_0000-0x0003_FFFF (remap=1) & all unmapped regions
    //--------------------------------------------------------------------------
    always @(*) begin
        sel_s_o   = 7'b000_0000;
        sel_def_o = 1'b0;

        if (req_valid_i) begin
            // Boot Alias Region: 0x0000_0000 - 0x0003_FFFF (256 KB)
            if (addr_i[31:18] == 14'h0000) begin
                if (!boot_remap) begin
                    sel_s_o[0] = 1'b1; // S0: eFlash (full 256 KB)
                end else if (addr_i[17:16] == 2'b00) begin
                    sel_s_o[1] = 1'b1; // S1: SRAM (first 64 KB only)
                end else begin
                    sel_def_o  = 1'b1; // 0x0001_0000-0x0003_FFFF -> Error when remap=1
                end
            end
            // Native eFlash: 0x0800_0000 - 0x0803_FFFF (256 KB)
            else if (addr_i[31:18] == 14'h0200) begin
                sel_s_o[0] = 1'b1;
            end
            // Native SRAM: 0x2000_0000 - 0x2000_FFFF (64 KB)
            else if (addr_i[31:16] == 16'h2000) begin
                sel_s_o[1] = 1'b1;
            end
            // APB2 Bridge: 0x4000_0000 - 0x4000_FFFF (64 KB)
            else if (addr_i[31:16] == 16'h4000) begin
                sel_s_o[6] = 1'b1;
            end
            // APB1 Bridge: 0x4001_0000 - 0x4001_FFFF (64 KB)
            else if (addr_i[31:16] == 16'h4001) begin
                sel_s_o[5] = 1'b1;
            end
            // AHB CSR Window: 0x4002_0000 - 0x4002_4FFF (5x 4 KB)
            else if (addr_i[31:16] == 16'h4002) begin
                case (addr_i[15:12])
                    4'h0:    sel_s_o[2] = 1'b1; // S2: SYSCTRL
                    4'h1:    sel_s_o[3] = 1'b1; // S3: INTC
                    4'h2:    sel_s_o[4] = 1'b1; // S4: DMA CSR
                    4'h3:    sel_s_o[0] = 1'b1; // S0: Flash CSR
                    4'h4:    sel_s_o[1] = 1'b1; // S1: SRAM CSR
                    default: sel_def_o  = 1'b1; // Unmapped 0x4002_5000..FFFF
                endcase
            end
            // All other unmapped regions
            else begin
                sel_def_o = 1'b1;
            end
        end
    end

    // Combine one-hot acceptance feedback
    assign addr_accept_o = |(sel_s_o & accept_s_i) || (sel_def_o && accept_def_i);

    //--------------------------------------------------------------------------
    // 2. Data-Phase Slave Tracker & Response Multiplexer
    //--------------------------------------------------------------------------
    reg [7:0] data_sel_reg; // [6:0] = S0..S6, [7] = Default Slave

    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            data_sel_reg <= 8'h00;
        end else if (pend_valid_i || data_hready_o) begin
            if (addr_accept_o) begin
                data_sel_reg <= {sel_def_o, sel_s_o};
            end else begin
                data_sel_reg <= 8'h00;
            end
        end
    end

    always @(*) begin
        case (data_sel_reg)
            8'b0000_0001: begin
                data_hrdata_o = hrdata_s0_i;
                data_hready_o = hreadyout_s0_i;
                data_hresp_o  = hresp_s0_i;
            end
            8'b0000_0010: begin
                data_hrdata_o = hrdata_s1_i;
                data_hready_o = hreadyout_s1_i;
                data_hresp_o  = hresp_s1_i;
            end
            8'b0000_0100: begin
                data_hrdata_o = hrdata_s2_i;
                data_hready_o = hreadyout_s2_i;
                data_hresp_o  = hresp_s2_i;
            end
            8'b0000_1000: begin
                data_hrdata_o = hrdata_s3_i;
                data_hready_o = hreadyout_s3_i;
                data_hresp_o  = hresp_s3_i;
            end
            8'b0001_0000: begin
                data_hrdata_o = hrdata_s4_i;
                data_hready_o = hreadyout_s4_i;
                data_hresp_o  = hresp_s4_i;
            end
            8'b0010_0000: begin
                data_hrdata_o = hrdata_s5_i;
                data_hready_o = hreadyout_s5_i;
                data_hresp_o  = hresp_s5_i;
            end
            8'b0100_0000: begin
                data_hrdata_o = hrdata_s6_i;
                data_hready_o = hreadyout_s6_i;
                data_hresp_o  = hresp_s6_i;
            end
            8'b1000_0000: begin
                data_hrdata_o = hrdata_def_i;
                data_hready_o = hreadyout_def_i;
                data_hresp_o  = hresp_def_i;
            end
            default: begin
                // No active Data Phase (IDLE / BUSY)
                data_hrdata_o = 32'h0000_0000;
                data_hready_o = 1'b1;
                data_hresp_o  = 1'b0;
            end
        endcase
    end

endmodule
