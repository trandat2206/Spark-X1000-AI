//==============================================================================
// Module  : uart_baud_gen
// Project : SPARK-X1000 Mini SoC (IP #11: UART Controller)
// Desc    : Q12.4 Fractional Baud Rate Generator (16x Oversampling Tick)
//           - Baud = pclk / (16 * (IBRD + FBRD/16))
//           - Bresenham 4-bit accumulator guarantees <= 1 pclk cycle jitter
//           - Safely gates os16_tick_o = 0 whenever !en_i or ibrd_i == 0
//==============================================================================
`timescale 1ns/1ps

module uart_baud_gen (
    input  wire        pclk,
    input  wire        preset_n,
    input  wire        en_i,
    input  wire [11:0] ibrd_i,
    input  wire [3:0]  fbrd_i,
    output wire        os16_tick_o
);

    reg  [12:0] div_cnt;
    reg  [3:0]  frac_acc;
    reg         cur_carry;

    wire        baud_active;
    wire [12:0] cur_div;
    wire [12:0] cur_limit;
    wire [4:0]  next_frac_sum;

    assign baud_active   = en_i && (ibrd_i != 12'd0);
    assign cur_div       = {1'b0, ibrd_i} + {12'd0, cur_carry};
    assign cur_limit     = (cur_div != 13'd0) ? (cur_div - 13'd1) : 13'd0;
    assign os16_tick_o   = baud_active && (div_cnt >= cur_limit);
    assign next_frac_sum = {1'b0, frac_acc} + {1'b0, fbrd_i};

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            div_cnt   <= 13'd0;
            frac_acc  <= 4'd0;
            cur_carry <= 1'b0;
        end else if (!baud_active) begin
            div_cnt   <= 13'd0;
            frac_acc  <= 4'd0;
            cur_carry <= 1'b0;
        end else if (os16_tick_o) begin
            div_cnt   <= 13'd0;
            frac_acc  <= next_frac_sum[3:0];
            cur_carry <= next_frac_sum[4];
        end else begin
            div_cnt   <= div_cnt + 13'd1;
        end
    end

endmodule
