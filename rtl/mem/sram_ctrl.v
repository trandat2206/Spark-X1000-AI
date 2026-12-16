//==============================================================================
// Module  : sram_ctrl
// Project : SPARK-X1000 Mini SoC (IP #4: SRAM Controller)
// Desc    : 64 KB On-Chip SRAM Controller with SECDED 39-bit ECC, Atomic RMW,
//           Auto-Scrubbing, HW Zero-Init & Fault Injection
//           Mem Windows: 0x2000_0000 (64KB) / 0x0000_0000 (Remap=1)
//           CSR Window : 0x4002_4000 (4KB, haddr[30]==1)
//==============================================================================
`timescale 1ns/1ps

module sram_ctrl #(
    parameter ADDR_W = 14 // 16,384 words x 32-bit = 64 KB (+ 7-bit ECC/word)
) (
    input  wire        hclk,
    input  wire        hreset_n,

    // AMBA 3 AHB-Lite Slave Interface (Slave S1)
    input  wire        hsel,
    input  wire        hready_in,
    input  wire [31:0] haddr,
    input  wire [1:0]  htrans,
    input  wire        hwrite,
    input  wire [2:0]  hsize,
    input  wire [31:0] hwdata,
    output wire [31:0] hrdata,
    output wire        hreadyout,
    output wire        hresp,

    // ECC / Zero-Init Interrupt Output (-> INTC IRQ[3])
    output wire        sram_irq
);

    //--------------------------------------------------------------------------
    // Internal Interconnect Wires
    //--------------------------------------------------------------------------
    wire [31:0]       ecc_wr_data;
    wire              ecc_inj_en;
    wire [31:0]       ecc_inj_data_mask;
    wire [6:0]        ecc_inj_ecc_mask;
    wire [38:0]       ecc_enc_cw;
    wire              ecc_en;
    wire [31:0]       ecc_corr_data;
    wire              ecc_sbe_det;
    wire              ecc_dbe_det;
    wire [6:0]        ecc_syndrome;
    wire [7:0]        ecc_err_pos;

    wire              mem_cs;
    wire              mem_we;
    wire [ADDR_W-1:0] mem_addr;
    wire [38:0]       mem_din;
    wire [38:0]       mem_dout;

    //--------------------------------------------------------------------------
    // 1. AHB-Lite Interface, FSM & 9-CSR Bank
    //--------------------------------------------------------------------------
    sram_ahb_if #(
        .ADDR_W (ADDR_W)
    ) u_ahb_if (
        .hclk                (hclk),
        .hreset_n            (hreset_n),
        .hsel                (hsel),
        .hready_in           (hready_in),
        .haddr               (haddr),
        .htrans              (htrans),
        .hwrite              (hwrite),
        .hsize               (hsize),
        .hwdata              (hwdata),
        .hrdata              (hrdata),
        .hreadyout           (hreadyout),
        .hresp               (hresp),
        .sram_irq            (sram_irq),
        .ecc_wr_data_o       (ecc_wr_data),
        .ecc_inj_en_o        (ecc_inj_en),
        .ecc_inj_data_mask_o (ecc_inj_data_mask),
        .ecc_inj_ecc_mask_o  (ecc_inj_ecc_mask),
        .ecc_enc_cw_i        (ecc_enc_cw),
        .ecc_en_o            (ecc_en),
        .ecc_corr_data_i     (ecc_corr_data),
        .ecc_sbe_det_i       (ecc_sbe_det),
        .ecc_dbe_det_i       (ecc_dbe_det),
        .ecc_syndrome_i      (ecc_syndrome),
        .ecc_err_pos_i       (ecc_err_pos),
        .mem_cs_o            (mem_cs),
        .mem_we_o            (mem_we),
        .mem_addr_o          (mem_addr),
        .mem_din_o           (mem_din)
    );

    //--------------------------------------------------------------------------
    // 2. SECDED Extended Hamming (39, 32) ECC Codec + Fault Injector
    //--------------------------------------------------------------------------
    sram_ecc_codec u_ecc_codec (
        .wr_data_i       (ecc_wr_data),
        .inj_en_i        (ecc_inj_en),
        .inj_data_mask_i (ecc_inj_data_mask),
        .inj_ecc_mask_i  (ecc_inj_ecc_mask),
        .enc_cw_o        (ecc_enc_cw),
        .raw_cw_i        (mem_dout),
        .ecc_en_i        (ecc_en),
        .corr_data_o     (ecc_corr_data),
        .sbe_det_o       (ecc_sbe_det),
        .dbe_det_o       (ecc_dbe_det),
        .syndrome_o      (ecc_syndrome),
        .err_pos_o       (ecc_err_pos)
    );

    //--------------------------------------------------------------------------
    // 3. Single-Port Synchronous 64 KB + ECC SRAM Macro
    //--------------------------------------------------------------------------
    sram_array_39x16k #(
        .ADDR_W (ADDR_W)
    ) u_sram_mem (
        .clk  (hclk),
        .cs   (mem_cs),
        .we   (mem_we),
        .addr (mem_addr),
        .din  (mem_din),
        .dout (mem_dout)
    );

endmodule
