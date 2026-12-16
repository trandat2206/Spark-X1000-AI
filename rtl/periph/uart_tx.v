//==============================================================================
// Module  : uart_tx
// Project : SPARK-X1000 Mini SoC (IP #11: UART Controller)
// Desc    : Full-Featured 16x-Tick UART TX Serializer FSM
//           - Supports 5/6/7/8-bit, Odd/Even/Stick-0/Stick-1 Parity, 1/2 Stop
//           - Frame-boundary CTS Hardware Flow Control & TX Break (TX_BRK)
//           - Emits 1-cycle tc_pulse_o when final stop bit finishes & FIFO empty
//==============================================================================
`timescale 1ns/1ps

module uart_tx (
    input  wire       pclk,
    input  wire       preset_n,
    input  wire       os16_tick_i,

    // Control & Line Format Configuration
    input  wire       uart_en_i,
    input  wire       tx_en_i,
    input  wire [1:0] wlen_i,       // 00=5b, 01=6b, 10=7b, 11=8b
    input  wire       stp2_i,       // 0=1 Stop, 1=2 Stop
    input  wire       pen_i,        // Parity Enable
    input  wire       eps_i,        // 0=Odd/Stick-1, 1=Even/Stick-0
    input  wire       sps_i,        // 1=Stick Parity
    input  wire       tx_brk_i,     // 1=Force Break (Low) after current frame
    input  wire       cts_en_i,     // 1=Gate frame start with cts_n_eff_i==0
    input  wire       cts_n_eff_i,  // Effective CTS_N (External or Loopback)

    // TX FIFO Interface
    input  wire       fifo_empty_i,
    input  wire [7:0] fifo_dout_i,
    output wire       fifo_pop_o,

    // Serial Output & Status
    output wire       tx_int_o,
    output wire       tx_busy_o,
    output reg        tc_pulse_o
);

    localparam [2:0] TX_IDLE   = 3'd0;
    localparam [2:0] TX_START  = 3'd1;
    localparam [2:0] TX_DATA   = 3'd2;
    localparam [2:0] TX_PARITY = 3'd3;
    localparam [2:0] TX_STOP1  = 3'd4;
    localparam [2:0] TX_STOP2  = 3'd5;

    reg [2:0] state;
    reg [3:0] os_cnt;
    reg [2:0] bit_cnt;
    reg [7:0] shift_reg;
    reg       par_bit;
    reg       tx_bit_reg;

    wire       tx_active_en;
    wire       cts_allow;
    wire       can_start_frame;
    wire [2:0] max_bit_idx;
    reg  [7:0] masked_din;
    wire       calc_par;
    wire       last_stop_end;

    assign tx_active_en    = uart_en_i && tx_en_i;
    assign cts_allow       = (!cts_en_i) || (!cts_n_eff_i);
    assign can_start_frame = tx_active_en && (!tx_brk_i) && cts_allow && (!fifo_empty_i);
    assign max_bit_idx     = {1'b1, wlen_i}; // 4, 5, 6, 7 for 5..8-bit words

    always @(*) begin
        case (wlen_i)
            2'b00:   masked_din = {3'b000, fifo_dout_i[4:0]};
            2'b01:   masked_din = {2'b00,  fifo_dout_i[5:0]};
            2'b10:   masked_din = {1'b0,   fifo_dout_i[6:0]};
            default: masked_din = fifo_dout_i;
        endcase
    end

    assign calc_par = sps_i ? (~eps_i) : (eps_i ? (^masked_din) : (~(^masked_din)));

    assign last_stop_end = ((state == TX_STOP1) && (!stp2_i) && (os_cnt == 4'd15)) ||
                           ((state == TX_STOP2) && (os_cnt == 4'd15));

    // Pop TX FIFO at frame launch (from IDLE or seamless back-to-back at Stop end)
    assign fifo_pop_o = os16_tick_i && can_start_frame &&
                        ((state == TX_IDLE) || last_stop_end);

    assign tx_busy_o  = (state != TX_IDLE);
    assign tx_int_o   = ((state == TX_IDLE) && tx_active_en && tx_brk_i) ? 1'b0 : tx_bit_reg;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            state      <= TX_IDLE;
            os_cnt     <= 4'd0;
            bit_cnt    <= 3'd0;
            shift_reg  <= 8'h00;
            par_bit    <= 1'b0;
            tx_bit_reg <= 1'b1;
            tc_pulse_o <= 1'b0;
        end else begin
            tc_pulse_o <= 1'b0;

            if (!tx_active_en) begin
                state      <= TX_IDLE;
                os_cnt     <= 4'd0;
                bit_cnt    <= 3'd0;
                tx_bit_reg <= 1'b1;
            end else if (os16_tick_i) begin
                case (state)
                    TX_IDLE: begin
                        if (can_start_frame) begin
                            shift_reg  <= masked_din;
                            par_bit    <= calc_par;
                            tx_bit_reg <= 1'b0; // Start bit
                            os_cnt     <= 4'd0;
                            bit_cnt    <= 3'd0;
                            state      <= TX_START;
                        end else begin
                            tx_bit_reg <= 1'b1;
                        end
                    end

                    TX_START: begin
                        if (os_cnt == 4'd15) begin
                            os_cnt     <= 4'd0;
                            bit_cnt    <= 3'd0;
                            tx_bit_reg <= shift_reg[0];
                            state      <= TX_DATA;
                        end else begin
                            os_cnt <= os_cnt + 4'd1;
                        end
                    end

                    TX_DATA: begin
                        if (os_cnt == 4'd15) begin
                            os_cnt <= 4'd0;
                            if (bit_cnt == max_bit_idx) begin
                                if (pen_i) begin
                                    tx_bit_reg <= par_bit;
                                    state      <= TX_PARITY;
                                end else begin
                                    tx_bit_reg <= 1'b1;
                                    state      <= TX_STOP1;
                                end
                            end else begin
                                bit_cnt    <= bit_cnt + 3'd1;
                                tx_bit_reg <= shift_reg[bit_cnt + 3'd1];
                            end
                        end else begin
                            os_cnt <= os_cnt + 4'd1;
                        end
                    end

                    TX_PARITY: begin
                        if (os_cnt == 4'd15) begin
                            os_cnt     <= 4'd0;
                            tx_bit_reg <= 1'b1;
                            state      <= TX_STOP1;
                        end else begin
                            os_cnt <= os_cnt + 4'd1;
                        end
                    end

                    TX_STOP1: begin
                        if (os_cnt == 4'd15) begin
                            os_cnt <= 4'd0;
                            if (stp2_i) begin
                                tx_bit_reg <= 1'b1;
                                state      <= TX_STOP2;
                            end else if (can_start_frame) begin
                                // Seamless back-to-back next frame
                                shift_reg  <= masked_din;
                                par_bit    <= calc_par;
                                tx_bit_reg <= 1'b0;
                                bit_cnt    <= 3'd0;
                                state      <= TX_START;
                            end else begin
                                tx_bit_reg <= 1'b1;
                                state      <= TX_IDLE;
                                if (fifo_empty_i) begin
                                    tc_pulse_o <= 1'b1;
                                end
                            end
                        end else begin
                            os_cnt <= os_cnt + 4'd1;
                        end
                    end

                    TX_STOP2: begin
                        if (os_cnt == 4'd15) begin
                            os_cnt <= 4'd0;
                            if (can_start_frame) begin
                                shift_reg  <= masked_din;
                                par_bit    <= calc_par;
                                tx_bit_reg <= 1'b0;
                                bit_cnt    <= 3'd0;
                                state      <= TX_START;
                            end else begin
                                tx_bit_reg <= 1'b1;
                                state      <= TX_IDLE;
                                if (fifo_empty_i) begin
                                    tc_pulse_o <= 1'b1;
                                end
                            end
                        end else begin
                            os_cnt <= os_cnt + 4'd1;
                        end
                    end

                    default: begin
                        state      <= TX_IDLE;
                        tx_bit_reg <= 1'b1;
                    end
                endcase
            end
        end
    end

endmodule
