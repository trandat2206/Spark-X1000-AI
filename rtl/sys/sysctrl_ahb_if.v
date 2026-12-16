//==============================================================================
// Module  : sysctrl_ahb_if
// Project : SPARK-X1000 Mini SoC
// Desc    : AHB-Lite Slave Interface (32-bit, 0-WS, 2-Cycle Error) & CSR Bank
// Base    : 0x4002_0000 (Offset 0x000 - 0x034)
//==============================================================================
`timescale 1ns/1ps

module sysctrl_ahb_if (
    input  wire        hclk,
    input  wire        hreset_n,
    input  wire        por_sync_h_rst_n,

    // AHB-Lite Slave Interface
    input  wire        hsel,
    input  wire [11:0] haddr,
    input  wire [1:0]  htrans,
    input  wire        hwrite,
    input  wire [2:0]  hsize,
    input  wire [31:0] hwdata,
    input  wire        hready_in,
    output reg  [31:0] hrdata,
    output wire        hreadyout,
    output wire        hresp,

    // Interface to sysctrl_clk_gen
    output wire [11:0] clk_en_req,
    input  wire [11:0] clk_status,

    // Interface to sysctrl_rst_ctrl
    output wire [11:0] sw_periph_rst_req,
    output wire        sw_sys_rst_trig,
    output wire [2:0]  rst_cause_clr,
    input  wire [2:0]  rst_cause,

    // Interface to sysctrl_clk_mon
    output wire        clk_mon_en,
    output wire [15:0] clk_mon_thresh,
    output wire [1:0]  irq_en,
    output wire [1:0]  irq_status_clr,
    output wire        lock_viol_pulse,
    input  wire [1:0]  irq_status,

    // System Configuration Outputs
    output wire        boot_remap,
    output wire [1:0]  arb_mode
);

    //--------------------------------------------------------------------------
    // Register Offsets & Constants
    //--------------------------------------------------------------------------
    localparam [11:0] ADDR_CHIP_ID       = 12'h000;
    localparam [11:0] ADDR_REG_LOCK      = 12'h004;
    localparam [11:0] ADDR_CLK_EN        = 12'h008;
    localparam [11:0] ADDR_CLK_STATUS    = 12'h00C;
    localparam [11:0] ADDR_SW_PERIPH_RST = 12'h010;
    localparam [11:0] ADDR_SW_SYS_RST    = 12'h014;
    localparam [11:0] ADDR_RST_CAUSE     = 12'h018;
    localparam [11:0] ADDR_BOOT_REMAP    = 12'h01C;
    localparam [11:0] ADDR_ARB_CFG       = 12'h020;
    localparam [11:0] ADDR_CLK_MON_CTRL  = 12'h024;
    localparam [11:0] ADDR_IRQ_EN        = 12'h028;
    localparam [11:0] ADDR_IRQ_STATUS    = 12'h02C;
    localparam [11:0] ADDR_SCRATCH0      = 12'h030;
    localparam [11:0] ADDR_SCRATCH1      = 12'h034;

    localparam [31:0] VAL_CHIP_ID        = 32'h5350_1000;
    localparam [31:0] KEY_UNLOCK         = 32'h5A5A_A5A5;
    localparam [31:0] KEY_SW_SYS_RST     = 32'hDEAD_BEEF;
    localparam [11:0] DEF_CLK_EN         = 12'hD97;
    localparam [15:0] DEF_MON_THRESH     = 16'h0FA0;

    // AHB Transfer Types & Sizes
    localparam [1:0]  HTRANS_NONSEQ      = 2'b10;
    localparam [1:0]  HTRANS_SEQ         = 2'b11;
    localparam [2:0]  HSIZE_WORD         = 3'b010;

    // AHB Response FSM States
    localparam [1:0]  ST_OKAY            = 2'b00;
    localparam [1:0]  ST_ERR_C1          = 2'b01;
    localparam [1:0]  ST_ERR_C2          = 2'b10;

    //--------------------------------------------------------------------------
    // Internal Signals & Registers
    //--------------------------------------------------------------------------
    reg  [1:0]  ahb_state;
    reg         data_phase_valid;
    reg  [11:0] addr_reg;
    reg         write_reg;

    wire        ahb_sel_valid;
    wire        ahb_addr_illegal;
    wire        wr_en;
    wire        is_protected_reg;

    // CSR Storage (hreset_n domain)
    reg         reg_lock;
    reg  [11:0] clk_en_reg;
    reg  [11:0] sw_periph_rst_reg;
    reg         boot_remap_reg;
    reg  [1:0]  arb_mode_reg;
    reg         clk_mon_en_reg;
    reg  [15:0] clk_mon_thresh_reg;
    reg  [1:0]  irq_en_reg;
    reg  [31:0] scratch0_reg;

    // CSR Storage (por_sync_h_rst_n sticky domain)
    reg  [31:0] scratch1_reg;

    //--------------------------------------------------------------------------
    // AHB-Lite Address Phase Decoding & 2-Cycle Error FSM
    //--------------------------------------------------------------------------
    assign ahb_sel_valid    = hsel && hready_in &&
                              ((htrans == HTRANS_NONSEQ) || (htrans == HTRANS_SEQ));

    assign ahb_addr_illegal = (hsize != HSIZE_WORD) ||
                              (haddr[1:0] != 2'b00) ||
                              (haddr > ADDR_SCRATCH1);

    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            ahb_state        <= ST_OKAY;
            data_phase_valid <= 1'b0;
            addr_reg         <= 12'h000;
            write_reg        <= 1'b0;
        end else begin
            if (ahb_state == ST_ERR_C1) begin
                // Unconditionally advance to 2nd cycle of AHB ERROR response
                ahb_state        <= ST_ERR_C2;
                data_phase_valid <= 1'b0;
            end else if (hready_in) begin
                if (ahb_sel_valid) begin
                    if (ahb_addr_illegal) begin
                        ahb_state        <= ST_ERR_C1;
                        data_phase_valid <= 1'b0;
                    end else begin
                        ahb_state        <= ST_OKAY;
                        data_phase_valid <= 1'b1;
                        addr_reg         <= haddr;
                        write_reg        <= hwrite;
                    end
                end else begin
                    ahb_state        <= ST_OKAY;
                    data_phase_valid <= 1'b0;
                end
            end
        end
    end

    assign hreadyout = (ahb_state != ST_ERR_C1);
    assign hresp     = (ahb_state == ST_ERR_C1) || (ahb_state == ST_ERR_C2);

    //--------------------------------------------------------------------------
    // Write Strobes & Lock Protection Logic
    //--------------------------------------------------------------------------
    assign wr_en = data_phase_valid && write_reg && hready_in;

    assign is_protected_reg = (addr_reg == ADDR_CLK_EN)        ||
                              (addr_reg == ADDR_SW_PERIPH_RST) ||
                              (addr_reg == ADDR_SW_SYS_RST)    ||
                              (addr_reg == ADDR_BOOT_REMAP)    ||
                              (addr_reg == ADDR_ARB_CFG);

    // Lock violation pulse asserted during Data Phase -> latched on next posedge hclk
    assign lock_viol_pulse = wr_en && is_protected_reg && reg_lock;

    // Software System Reset trigger pulse (protected by REG_LOCK + magic key)
    assign sw_sys_rst_trig = wr_en && (addr_reg == ADDR_SW_SYS_RST) &&
                             (!reg_lock) && (hwdata == KEY_SW_SYS_RST);

    // W1C clear strobes to external sub-modules
    assign rst_cause_clr   = (wr_en && (addr_reg == ADDR_RST_CAUSE))  ? hwdata[2:0] : 3'b000;
    assign irq_status_clr  = (wr_en && (addr_reg == ADDR_IRQ_STATUS)) ? hwdata[1:0] : 2'b00;

    //--------------------------------------------------------------------------
    // CSR Write Logic (System Reset Domain: hreset_n)
    //--------------------------------------------------------------------------
    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            reg_lock           <= 1'b1;
            clk_en_reg         <= DEF_CLK_EN;
            sw_periph_rst_reg  <= 12'h000;
            boot_remap_reg     <= 1'b0;
            arb_mode_reg       <= 2'b00;
            clk_mon_en_reg     <= 1'b0;
            clk_mon_thresh_reg <= DEF_MON_THRESH;
            irq_en_reg         <= 2'b00;
            scratch0_reg       <= 32'h0000_0000;
        end else if (wr_en) begin
            case (addr_reg)
                ADDR_REG_LOCK: begin
                    reg_lock <= (hwdata == KEY_UNLOCK) ? 1'b0 : 1'b1;
                end

                ADDR_CLK_EN: begin
                    if (!reg_lock) begin
                        clk_en_reg <= hwdata[11:0];
                    end
                end

                ADDR_SW_PERIPH_RST: begin
                    if (!reg_lock) begin
                        sw_periph_rst_reg <= hwdata[11:0];
                    end
                end

                ADDR_BOOT_REMAP: begin
                    if (!reg_lock) begin
                        boot_remap_reg <= hwdata[0];
                    end
                end

                ADDR_ARB_CFG: begin
                    if (!reg_lock) begin
                        arb_mode_reg <= hwdata[1:0];
                    end
                end

                ADDR_CLK_MON_CTRL: begin
                    clk_mon_en_reg     <= hwdata[0];
                    clk_mon_thresh_reg <= hwdata[31:16];
                end

                ADDR_IRQ_EN: begin
                    irq_en_reg <= hwdata[1:0];
                end

                ADDR_SCRATCH0: begin
                    scratch0_reg <= hwdata;
                end

                default: begin
                    // RO registers (CHIP_ID, CLK_STATUS) and WO/W1C registers ignored here
                end
            endcase
        end
    end

    //--------------------------------------------------------------------------
    // Sticky SCRATCH1 Register (POR Reset Domain Only)
    //--------------------------------------------------------------------------
    always @(posedge hclk or negedge por_sync_h_rst_n) begin
        if (!por_sync_h_rst_n) begin
            scratch1_reg <= 32'h0000_0000;
        end else if (wr_en && (addr_reg == ADDR_SCRATCH1)) begin
            scratch1_reg <= hwdata;
        end
    end

    //--------------------------------------------------------------------------
    // CSR Read Multiplexer (0-Wait-State Data Phase)
    //--------------------------------------------------------------------------
    always @(*) begin
        if (data_phase_valid && !write_reg) begin
            case (addr_reg)
                ADDR_CHIP_ID:       hrdata = VAL_CHIP_ID;
                ADDR_REG_LOCK:      hrdata = {31'd0, reg_lock};
                ADDR_CLK_EN:        hrdata = {20'd0, clk_en_reg};
                ADDR_CLK_STATUS:    hrdata = {20'd0, clk_status};
                ADDR_SW_PERIPH_RST: hrdata = {20'd0, sw_periph_rst_reg};
                ADDR_SW_SYS_RST:    hrdata = 32'h0000_0000;
                ADDR_RST_CAUSE:     hrdata = {29'd0, rst_cause};
                ADDR_BOOT_REMAP:    hrdata = {31'd0, boot_remap_reg};
                ADDR_ARB_CFG:       hrdata = {30'd0, arb_mode_reg};
                ADDR_CLK_MON_CTRL:  hrdata = {clk_mon_thresh_reg, 15'd0, clk_mon_en_reg};
                ADDR_IRQ_EN:        hrdata = {30'd0, irq_en_reg};
                ADDR_IRQ_STATUS:    hrdata = {30'd0, irq_status};
                ADDR_SCRATCH0:      hrdata = scratch0_reg;
                ADDR_SCRATCH1:      hrdata = scratch1_reg;
                default:            hrdata = 32'h0000_0000;
            endcase
        end else begin
            hrdata = 32'h0000_0000;
        end
    end

    //--------------------------------------------------------------------------
    // Output Assignments
    //--------------------------------------------------------------------------
    assign clk_en_req        = clk_en_reg;
    assign sw_periph_rst_req = sw_periph_rst_reg;
    assign clk_mon_en        = clk_mon_en_reg;
    assign clk_mon_thresh    = clk_mon_thresh_reg;
    assign irq_en            = irq_en_reg;
    assign boot_remap        = boot_remap_reg;
    assign arb_mode          = arb_mode_reg;

endmodule
