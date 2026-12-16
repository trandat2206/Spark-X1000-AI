//==============================================================================
// Module  : gpio_apb_if
// Project : SPARK-X1000 Mini SoC (IP #8: GPIO & Pinmux Controller)
// Desc    : AMBA 3/4 APB2 Slave Interface (0-WS, PSTRB[3:0], PSLVERR on OOR)
//           + 17-Register CSR Bank (Offsets 0x000..0x040) with Atomic SET/CLR/TOG
//==============================================================================
`timescale 1ns/1ps

module gpio_apb_if (
    input  wire        pclk,
    input  wire        preset_n,

    // AMBA 3/4 APB2 Slave Interface (PSEL[0], Base: 0x4000_0000)
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    output reg  [31:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // Feedback Inputs from gpio_irq_deb
    input  wire [31:0] filt_in_i,
    input  wire [31:0] irq_status_i,

    // Control Outputs to gpio_pin_core & gpio_irq_deb
    output reg  [31:0] data_out_o,
    output reg  [31:0] dir_o,
    output reg  [31:0] otype_o,
    output reg  [31:0] pupd_lo_o,
    output reg  [31:0] pupd_hi_o,
    output reg  [31:0] alt_func_o,
    output reg  [31:0] deb_en_o,
    output reg  [15:0] deb_div_o,
    output reg  [31:0] irq_en_o,
    output reg  [31:0] irq_type_o,
    output reg  [31:0] irq_pol_o,
    output reg  [31:0] irq_both_o,
    output wire        irq_w1c_en_o,
    output wire [31:0] irq_w1c_mask_o
);

    //--------------------------------------------------------------------------
    // Register Word Indices (paddr[11:2])
    //--------------------------------------------------------------------------
    localparam [9:0] REG_DATA_IN    = 10'd0;  // 0x000 RO
    localparam [9:0] REG_DATA_OUT   = 10'd1;  // 0x004 R/W
    localparam [9:0] REG_OUT_SET    = 10'd2;  // 0x008 WO
    localparam [9:0] REG_OUT_CLR    = 10'd3;  // 0x00C WO
    localparam [9:0] REG_OUT_TOG    = 10'd4;  // 0x010 WO
    localparam [9:0] REG_DIR        = 10'd5;  // 0x014 R/W
    localparam [9:0] REG_OTYPE      = 10'd6;  // 0x018 R/W
    localparam [9:0] REG_PUPD_LO    = 10'd7;  // 0x01C R/W
    localparam [9:0] REG_PUPD_HI    = 10'd8;  // 0x020 R/W
    localparam [9:0] REG_ALT_FUNC   = 10'd9;  // 0x024 R/W
    localparam [9:0] REG_DEB_EN     = 10'd10; // 0x028 R/W
    localparam [9:0] REG_DEB_DIV    = 10'd11; // 0x02C R/W
    localparam [9:0] REG_IRQ_EN     = 10'd12; // 0x030 R/W
    localparam [9:0] REG_IRQ_TYPE   = 10'd13; // 0x034 R/W
    localparam [9:0] REG_IRQ_POL    = 10'd14; // 0x038 R/W
    localparam [9:0] REG_IRQ_BOTH   = 10'd15; // 0x03C R/W
    localparam [9:0] REG_IRQ_STATUS = 10'd16; // 0x040 R/W1C

    wire [9:0]  word_idx;
    wire        addr_oor;
    wire        apb_access;
    wire        apb_wr_valid;
    wire [31:0] wmask;

    assign word_idx     = paddr[11:2];
    assign addr_oor     = (word_idx > REG_IRQ_STATUS);
    assign apb_access   = psel && penable;
    assign apb_wr_valid = apb_access && pwrite && (!addr_oor);

    assign pready       = 1'b1; // 0-Wait-State APB2 Slave
    assign pslverr      = apb_access && addr_oor;

    // APB4 32-bit byte-lane write mask derived from pstrb[3:0]
    assign wmask = {{8{pstrb[3]}}, {8{pstrb[2]}}, {8{pstrb[1]}}, {8{pstrb[0]}}};

    // W1C strobe to gpio_irq_deb
    assign irq_w1c_en_o   = apb_wr_valid && (word_idx == REG_IRQ_STATUS);
    assign irq_w1c_mask_o = pwdata & wmask;

    //--------------------------------------------------------------------------
    // 1. Sequential CSR Write Logic (Full PSTRB Byte-Lane Support)
    //--------------------------------------------------------------------------
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            data_out_o <= 32'h0000_0000;
            dir_o      <= 32'h0000_0000; // All 32 pins safe Hi-Z Input
            otype_o    <= 32'h0000_0000; // Push-Pull
            pupd_lo_o  <= 32'h0000_0000; // No pull
            pupd_hi_o  <= 32'h0000_0000;
            alt_func_o <= 32'h0000_0000; // GPIO mode
            deb_en_o   <= 32'h0000_0000; // Debounce bypassed
            deb_div_o  <= 16'h000F;      // Default 16 cycles (1 us @ 16 MHz)
            irq_en_o   <= 32'h0000_0000;
            irq_type_o <= 32'h0000_0000; // Edge-sensitive
            irq_pol_o  <= 32'h0000_0000; // Falling-edge
            irq_both_o <= 32'h0000_0000;
        end else if (apb_wr_valid) begin
            case (word_idx)
                REG_DATA_OUT: data_out_o <= (data_out_o & (~wmask)) | (pwdata & wmask);
                REG_OUT_SET:  data_out_o <= data_out_o | (pwdata & wmask);
                REG_OUT_CLR:  data_out_o <= data_out_o & (~(pwdata & wmask));
                REG_OUT_TOG:  data_out_o <= data_out_o ^ (pwdata & wmask);
                REG_DIR:      dir_o      <= (dir_o      & (~wmask)) | (pwdata & wmask);
                REG_OTYPE:    otype_o    <= (otype_o    & (~wmask)) | (pwdata & wmask);
                REG_PUPD_LO:  pupd_lo_o  <= (pupd_lo_o  & (~wmask)) | (pwdata & wmask);
                REG_PUPD_HI:  pupd_hi_o  <= (pupd_hi_o  & (~wmask)) | (pwdata & wmask);
                REG_ALT_FUNC: alt_func_o <= (alt_func_o & (~wmask)) | (pwdata & wmask);
                REG_DEB_EN:   deb_en_o   <= (deb_en_o   & (~wmask)) | (pwdata & wmask);
                REG_DEB_DIV:  deb_div_o  <= (deb_div_o  & (~wmask[15:0])) | (pwdata[15:0] & wmask[15:0]);
                REG_IRQ_EN:   irq_en_o   <= (irq_en_o   & (~wmask)) | (pwdata & wmask);
                REG_IRQ_TYPE: irq_type_o <= (irq_type_o & (~wmask)) | (pwdata & wmask);
                REG_IRQ_POL:  irq_pol_o  <= (irq_pol_o  & (~wmask)) | (pwdata & wmask);
                REG_IRQ_BOTH: irq_both_o <= (irq_both_o & (~wmask)) | (pwdata & wmask);
                default: ; // REG_DATA_IN (RO) & REG_IRQ_STATUS (handled in u_irq_deb)
            endcase
        end
    end

    //--------------------------------------------------------------------------
    // 2. Combinational APB Read Multiplexer
    //--------------------------------------------------------------------------
    always @(*) begin
        prdata = 32'h0000_0000;
        if (psel && (!pwrite) && (!addr_oor)) begin
            case (word_idx)
                REG_DATA_IN:    prdata = filt_in_i;
                REG_DATA_OUT:   prdata = data_out_o;
                REG_OUT_SET,
                REG_OUT_CLR,
                REG_OUT_TOG:    prdata = 32'h0000_0000; // WO reads 0
                REG_DIR:        prdata = dir_o;
                REG_OTYPE:      prdata = otype_o;
                REG_PUPD_LO:    prdata = pupd_lo_o;
                REG_PUPD_HI:    prdata = pupd_hi_o;
                REG_ALT_FUNC:   prdata = alt_func_o;
                REG_DEB_EN:     prdata = deb_en_o;
                REG_DEB_DIV:    prdata = {16'd0, deb_div_o};
                REG_IRQ_EN:     prdata = irq_en_o;
                REG_IRQ_TYPE:   prdata = irq_type_o;
                REG_IRQ_POL:    prdata = irq_pol_o;
                REG_IRQ_BOTH:   prdata = irq_both_o;
                REG_IRQ_STATUS: prdata = irq_status_i;
                default:        prdata = 32'h0000_0000;
            endcase
        end
    end

endmodule
