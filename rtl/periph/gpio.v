//==============================================================================
// Module  : gpio
// Project : SPARK-X1000 Mini SoC (IP #8: GPIO & Pinmux Controller)
// Desc    : 32-Bit GPIO & Pinmux Peripheral on APB2 (16 MHz, PSEL[0])
//           - Atomic SET/CLR/TOG, Push-Pull/Open-Drain, PU/PD, ALT Pinmux
//           - 2-FF CDC Sync, Digital Debounce & Dual-Bank External IRQ[1:0]
//           Base Address: 0x4000_0000 | INTC IRQ[12]=Bank A, IRQ[13]=Bank B
//==============================================================================
`timescale 1ns/1ps

module gpio (
    input  wire        pclk,
    input  wire        preset_n,

    // AMBA 3/4 APB2 Slave Interface (PSEL[0])
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    output wire [31:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // Split 32-Pin External Pad Ring Interface
    input  wire [31:0] pad_in,
    output wire [31:0] pad_out,
    output wire [31:0] pad_oe,
    output wire [31:0] pad_pu,
    output wire [31:0] pad_pd,

    // Alternate Function Interface (UART[3:0], SPI[10:4], ATIM[19:12])
    input  wire [31:0] alt_out,
    input  wire [31:0] alt_oe,
    output wire [31:0] alt_in,

    // Dual-Bank External Interrupt Outputs (-> INTC IRQ[13:12])
    output wire [1:0]  gpio_irq
);

    //--------------------------------------------------------------------------
    // Internal Interconnect Wires
    //--------------------------------------------------------------------------
    wire [31:0] data_out;
    wire [31:0] dir;
    wire [31:0] otype;
    wire [31:0] pupd_lo;
    wire [31:0] pupd_hi;
    wire [31:0] alt_func;
    wire [31:0] deb_en;
    wire [15:0] deb_div;
    wire [31:0] irq_en;
    wire [31:0] irq_type;
    wire [31:0] irq_pol;
    wire [31:0] irq_both;
    wire        irq_w1c_en;
    wire [31:0] irq_w1c_mask;

    wire [31:0] filt_in;
    wire [31:0] irq_status;

    //--------------------------------------------------------------------------
    // 1. APB4 Slave Interface & 17-CSR Register Bank
    //--------------------------------------------------------------------------
    gpio_apb_if u_apb_if (
        .pclk           (pclk),
        .preset_n       (preset_n),
        .psel           (psel),
        .penable        (penable),
        .pwrite         (pwrite),
        .paddr          (paddr),
        .pwdata         (pwdata),
        .pstrb          (pstrb),
        .prdata         (prdata),
        .pready         (pready),
        .pslverr        (pslverr),
        .filt_in_i      (filt_in),
        .irq_status_i   (irq_status),
        .data_out_o     (data_out),
        .dir_o          (dir),
        .otype_o        (otype),
        .pupd_lo_o      (pupd_lo),
        .pupd_hi_o      (pupd_hi),
        .alt_func_o     (alt_func),
        .deb_en_o       (deb_en),
        .deb_div_o      (deb_div),
        .irq_en_o       (irq_en),
        .irq_type_o     (irq_type),
        .irq_pol_o      (irq_pol),
        .irq_both_o     (irq_both),
        .irq_w1c_en_o   (irq_w1c_en),
        .irq_w1c_mask_o (irq_w1c_mask)
    );

    //--------------------------------------------------------------------------
    // 2. 32-Pin Output Driver & Alternate Function Pinmux Core
    //--------------------------------------------------------------------------
    gpio_pin_core u_pin_core (
        .data_out_i (data_out),
        .dir_i      (dir),
        .otype_i    (otype),
        .pupd_lo_i  (pupd_lo),
        .pupd_hi_i  (pupd_hi),
        .alt_func_i (alt_func),
        .filt_in_i  (filt_in),
        .alt_out_i  (alt_out),
        .alt_oe_i   (alt_oe),
        .alt_in_o   (alt_in),
        .pad_out_o  (pad_out),
        .pad_oe_o   (pad_oe),
        .pad_pu_o   (pad_pu),
        .pad_pd_o   (pad_pd)
    );

    //--------------------------------------------------------------------------
    // 3. 2-FF CDC Sync, Digital Debounce & Dual-Bank External IRQ Engine
    //--------------------------------------------------------------------------
    gpio_irq_deb u_irq_deb (
        .pclk           (pclk),
        .preset_n       (preset_n),
        .pad_in_i       (pad_in),
        .deb_en_i       (deb_en),
        .deb_div_i      (deb_div),
        .irq_en_i       (irq_en),
        .irq_type_i     (irq_type),
        .irq_pol_i      (irq_pol),
        .irq_both_i     (irq_both),
        .irq_w1c_en_i   (irq_w1c_en),
        .irq_w1c_mask_i (irq_w1c_mask),
        .filt_in_o      (filt_in),
        .irq_status_o   (irq_status),
        .gpio_irq_o     (gpio_irq)
    );

endmodule
