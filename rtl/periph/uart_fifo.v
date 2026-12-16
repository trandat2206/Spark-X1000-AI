//==============================================================================
// Module  : uart_fifo
// Project : SPARK-X1000 Mini SoC (IP #11: UART Controller)
// Desc    : Synchronous 16-Deep First-Word Fall-Through (FWFT) FIFO
//           - Instantiated twice: TX FIFO (WIDTH=8), RX FIFO (WIDTH=11 w/ Err)
//           - Supports simultaneous push+pop (even at full) & synchronous flush
//==============================================================================
`timescale 1ns/1ps

module uart_fifo #(
    parameter WIDTH = 8
) (
    input  wire             pclk,
    input  wire             preset_n,
    input  wire             flush_i,

    input  wire             push_i,
    input  wire [WIDTH-1:0] din_i,
    input  wire             pop_i,
    output wire [WIDTH-1:0] dout_o,

    output wire             full_o,
    output wire             empty_o,
    output reg  [4:0]       cnt_o
);

    reg  [WIDTH-1:0] mem [0:15];
    reg  [3:0]       wr_ptr;
    reg  [3:0]       rd_ptr;

    wire do_pop;
    wire do_push;

    assign full_o  = (cnt_o == 5'd16);
    assign empty_o = (cnt_o == 5'd0);
    assign dout_o  = empty_o ? {WIDTH{1'b0}} : mem[rd_ptr];

    assign do_pop  = pop_i  && (!empty_o);
    assign do_push = push_i && ((!full_o) || do_pop);

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            wr_ptr <= 4'd0;
            rd_ptr <= 4'd0;
            cnt_o  <= 5'd0;
        end else if (flush_i) begin
            wr_ptr <= 4'd0;
            rd_ptr <= 4'd0;
            cnt_o  <= 5'd0;
        end else begin
            if (do_push) begin
                mem[wr_ptr] <= din_i;
                wr_ptr      <= wr_ptr + 4'd1;
            end
            if (do_pop) begin
                rd_ptr <= rd_ptr + 4'd1;
            end

            case ({do_push, do_pop})
                2'b10:   cnt_o <= cnt_o + 5'd1;
                2'b01:   cnt_o <= cnt_o - 5'd1;
                default: cnt_o <= cnt_o;
            endcase
        end
    end

endmodule
