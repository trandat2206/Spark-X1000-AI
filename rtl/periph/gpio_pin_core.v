//==============================================================================
// Module  : gpio_pin_core
// Project : SPARK-X1000 Mini SoC (IP #8: GPIO & Pinmux Controller)
// Desc    : 32-Pin Output Driver (Push-Pull / Open-Drain), ALT Function Pinmux,
//           and Safe Pull-Up / Pull-Down Decoder (Never shorts PU & PD)
//==============================================================================
`timescale 1ns/1ps

module gpio_pin_core (
    // Configuration Inputs from gpio_apb_if
    input  wire [31:0] data_out_i,
    input  wire [31:0] dir_i,
    input  wire [31:0] otype_i,
    input  wire [31:0] pupd_lo_i,
    input  wire [31:0] pupd_hi_i,
    input  wire [31:0] alt_func_i,

    // Synchronized / Debounced Input from gpio_irq_deb
    input  wire [31:0] filt_in_i,

    // Alternate Function Peripheral Interface (UART / SPI / ATIM)
    input  wire [31:0] alt_out_i,
    input  wire [31:0] alt_oe_i,
    output wire [31:0] alt_in_o,

    // Split Pad Ring Interface (No internal tri-state)
    output wire [31:0] pad_out_o,
    output wire [31:0] pad_oe_o,
    output wire [31:0] pad_pu_o,
    output wire [31:0] pad_pd_o
);

    // Route synchronized/debounced input cleanly to ALT peripherals
    assign alt_in_o = filt_in_i;

    genvar g;
    generate
        for (g = 0; g < 32; g = g + 1) begin : gen_pin
            wire       gpio_out_w;
            wire       gpio_oe_w;
            wire [1:0] pupd_code;

            // Open-Drain (OTYPE=1): drive LOW when data_out==0, Hi-Z when data_out==1
            assign gpio_out_w = otype_i[g] ? 1'b0 : data_out_i[g];
            assign gpio_oe_w  = otype_i[g] ? (dir_i[g] & (~data_out_i[g])) : dir_i[g];

            // Pinmux between GPIO mode (0) and Peripheral ALT mode (1)
            assign pad_out_o[g] = alt_func_i[g] ? alt_out_i[g] : gpio_out_w;
            assign pad_oe_o[g]  = alt_func_i[g] ? alt_oe_i[g]  : gpio_oe_w;

            // Pull-Up (01) / Pull-Down (10) Decoder; 00 and 11 force both OFF
            if (g < 16) begin : gen_pupd_lo
                assign pupd_code = pupd_lo_i[g*2 +: 2];
            end else begin : gen_pupd_hi
                assign pupd_code = pupd_hi_i[(g-16)*2 +: 2];
            end

            assign pad_pu_o[g] = (pupd_code == 2'b01);
            assign pad_pd_o[g] = (pupd_code == 2'b10);
        end
    endgenerate

endmodule
