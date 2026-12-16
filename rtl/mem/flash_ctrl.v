//==============================================================================
// Module  : flash_ctrl
// Project : SPARK-X1000 Mini SoC (IP #5: Flash Controller)
// Desc    : 256 KB Embedded Flash Controller with Programmable Wait-State,
//           64-bit Line/Prefetch Buffer, Dual-Key Unlock, 32x 8KB WRPR,
//           and Word-Program / Sector-Erase / Mass-Erase Engine
//           Mem Windows: 0x0800_0000 (256KB) / 0x0000_0000 (Remap=0)
//           CSR Window : 0x4002_3000 (4KB, haddr[30]==1)
//==============================================================================
`timescale 1ns/1ps

module flash_ctrl #(
    parameter LINE_ADDR_W   = 15, // 32,768 lines x 8 bytes = 256 KB
    parameter SEC_LINES_W   = 9,  // 512 lines x 8 bytes = 4 KB / sector
    parameter WRP_LINES_W   = 10, // 1,024 lines x 8 bytes = 8 KB / WRP region
    parameter INIT_HEX_FILE = ""  // Optional firmware hex preload
) (
    input  wire        hclk,
    input  wire        hreset_n,

    // AMBA 3 AHB-Lite Slave Interface (Slave S0)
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

    // Flash EOP / Error Interrupt Output (-> INTC IRQ[2])
    output wire        flash_irq
);

    //--------------------------------------------------------------------------
    // Internal Interconnect Wires
    //--------------------------------------------------------------------------
    wire                   ahb_rd_en;
    wire [LINE_ADDR_W-1:0] ahb_rd_addr;
    wire                   pe_rd_en;
    wire [LINE_ADDR_W-1:0] pe_rd_addr;
    wire                   mem_rd_en;
    wire [LINE_ADDR_W-1:0] mem_rd_addr;
    wire [63:0]            mem_rd_dout;

    wire                   cmd_start;
    wire                   cmd_pg;
    wire                   cmd_ser;
    wire                   cmd_mer;
    wire                   lock_sig;
    wire [17:0]            ar_sig;
    wire [31:0]            dr_sig;
    wire [31:0]            wrpr_sig;
    wire [15:0]            t_prog_sig;
    wire [15:0]            t_erase_step_sig;

    wire                   pe_bsy;
    wire                   pe_eop_pulse;
    wire                   pe_pgerr_pulse;
    wire                   pe_wrperr_pulse;
    wire                   pe_operr_pulse;

    wire                   pe_prog_en;
    wire                   pe_erase_en;
    wire [LINE_ADDR_W-1:0] pe_addr;
    wire                   pe_word_hi;
    wire [31:0]            pe_prog_data;

    // Single-Bank Read Port Mux: PE FSM owns array exclusively while pe_bsy==1
    assign mem_rd_en   = pe_bsy ? pe_rd_en   : ahb_rd_en;
    assign mem_rd_addr = pe_bsy ? pe_rd_addr : ahb_rd_addr;

    //--------------------------------------------------------------------------
    // 1. AHB-Lite Interface, 64-bit Line/Prefetch Buffer & 9-CSR Bank
    //--------------------------------------------------------------------------
    flash_ahb_if #(
        .LINE_ADDR_W (LINE_ADDR_W)
    ) u_ahb_if (
        .hclk              (hclk),
        .hreset_n          (hreset_n),
        .hsel              (hsel),
        .hready_in         (hready_in),
        .haddr             (haddr),
        .htrans            (htrans),
        .hwrite            (hwrite),
        .hsize             (hsize),
        .hwdata            (hwdata),
        .hrdata            (hrdata),
        .hreadyout         (hreadyout),
        .hresp             (hresp),
        .flash_irq         (flash_irq),
        .ahb_rd_en_o       (ahb_rd_en),
        .ahb_rd_addr_o     (ahb_rd_addr),
        .mem_rd_dout_i     (mem_rd_dout),
        .cmd_start_o       (cmd_start),
        .cmd_pg_o          (cmd_pg),
        .cmd_ser_o         (cmd_ser),
        .cmd_mer_o         (cmd_mer),
        .lock_o            (lock_sig),
        .ar_o              (ar_sig),
        .dr_o              (dr_sig),
        .wrpr_o            (wrpr_sig),
        .t_prog_o          (t_prog_sig),
        .t_erase_step_o    (t_erase_step_sig),
        .pe_bsy_i          (pe_bsy),
        .pe_eop_pulse_i    (pe_eop_pulse),
        .pe_pgerr_pulse_i  (pe_pgerr_pulse),
        .pe_wrperr_pulse_i (pe_wrperr_pulse),
        .pe_operr_pulse_i  (pe_operr_pulse)
    );

    //--------------------------------------------------------------------------
    // 2. Program / Sector-Erase / Mass-Erase FSM
    //--------------------------------------------------------------------------
    flash_pe_fsm #(
        .LINE_ADDR_W (LINE_ADDR_W),
        .SEC_LINES_W (SEC_LINES_W),
        .WRP_LINES_W (WRP_LINES_W)
    ) u_pe_fsm (
        .hclk           (hclk),
        .hreset_n       (hreset_n),
        .cmd_start_i    (cmd_start),
        .cmd_pg_i       (cmd_pg),
        .cmd_ser_i      (cmd_ser),
        .cmd_mer_i      (cmd_mer),
        .lock_i         (lock_sig),
        .ar_i           (ar_sig),
        .dr_i           (dr_sig),
        .wrpr_i         (wrpr_sig),
        .t_prog_i       (t_prog_sig),
        .t_erase_step_i (t_erase_step_sig),
        .bsy_o          (pe_bsy),
        .eop_pulse_o    (pe_eop_pulse),
        .pgerr_pulse_o  (pe_pgerr_pulse),
        .wrperr_pulse_o (pe_wrperr_pulse),
        .operr_pulse_o  (pe_operr_pulse),
        .pe_rd_en_o     (pe_rd_en),
        .pe_rd_addr_o   (pe_rd_addr),
        .mem_rd_dout_i  (mem_rd_dout),
        .pe_prog_en_o   (pe_prog_en),
        .pe_erase_en_o  (pe_erase_en),
        .pe_addr_o      (pe_addr),
        .pe_word_hi_o   (pe_word_hi),
        .pe_prog_data_o (pe_prog_data)
    );

    //--------------------------------------------------------------------------
    // 3. Behavioral 256 KB eFlash Array Macro (32,768 x 64-bit)
    //--------------------------------------------------------------------------
    flash_array_64x32k #(
        .LINE_ADDR_W   (LINE_ADDR_W),
        .INIT_HEX_FILE (INIT_HEX_FILE)
    ) u_flash_mem (
        .clk          (hclk),
        .rd_en        (mem_rd_en),
        .rd_addr      (mem_rd_addr),
        .rd_dout      (mem_rd_dout),
        .pe_prog_en   (pe_prog_en),
        .pe_erase_en  (pe_erase_en),
        .pe_addr      (pe_addr),
        .pe_word_hi   (pe_word_hi),
        .pe_prog_data (pe_prog_data)
    );

endmodule
