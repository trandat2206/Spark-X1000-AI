//==============================================================================
// Module  : uart_rx
// Project : SPARK-X1000 Mini SoC (IP #11: UART Controller)
// Desc    : 16x Oversampling UART Receiver with 3-Sample Majority Voter
//           - False-Start glitch rejection at os_cnt = 6, 7, 8
//           - Per-byte error tagging {BE, FE, PE, data[7:0]} into RX FIFO
//           - Early Stop-bit release @ os_cnt==8 (handles +/-4% baud drift)
//           - RX_BREAK_WAIT anti-spam guard, RX Idle Timeout (RTO) & Auto-RTS
//==============================================================================
`timescale 1ns/1ps

module uart_rx (
    input  wire        pclk,
    input  wire        preset_n,
    input  wire        os16_tick_i,
    input  wire        rx_eff_i,       // Synchronized External RX or Loopback TX

    // Control & Line Format Configuration
    input  wire        uart_en_i,
    input  wire        rx_en_i,
    input  wire [1:0]  wlen_i,
    input  wire        pen_i,
    input  wire        eps_i,
    input  wire        sps_i,
    input  wire [7:0]  rto_bits_i,
    input  wire        rts_en_i,
    input  wire        rts_sw_i,
    input  wire [3:0]  rts_trig_i,

    // RX FIFO Interface
    input  wire [4:0]  fifo_cnt_i,
    input  wire        fifo_full_i,
    input  wire        fifo_empty_i,
    input  wire        fifo_pop_i,
    input  wire        fifo_flush_i,
    output wire        fifo_push_o,
    output wire [10:0] fifo_din_o,     // {BE, FE, PE, data[7:0]}

    // Status, Flow Control & Event Pulses
    output wire        rx_busy_o,
    output wire        rts_int_o,      // Active-Low RTS (0=Ready, 1=Throttle)
    output wire        pe_pulse_o,
    output wire        fe_pulse_o,
    output wire        be_pulse_o,
    output wire        oe_pulse_o,
    output reg         rto_pulse_o
);

    localparam [2:0] RX_IDLE       = 3'd0;
    localparam [2:0] RX_START      = 3'd1;
    localparam [2:0] RX_DATA       = 3'd2;
    localparam [2:0] RX_PARITY     = 3'd3;
    localparam [2:0] RX_STOP       = 3'd4;
    localparam [2:0] RX_FE_WAIT    = 3'd5;
    localparam [2:0] RX_BREAK_WAIT = 3'd6;

    reg [2:0]  state;
    reg [3:0]  os_cnt;
    reg [2:0]  bit_cnt;
    reg [7:0]  rx_shift;
    reg        par_sample;
    reg        s0;
    reg        s1;

    reg [11:0] rto_cnt;
    reg        rto_fired;

    wire       rx_active_en;
    wire [2:0] max_bit_idx;
    wire       maj_bit;

    reg  [7:0] rx_data_masked;
    wire       exp_par;
    wire       stop_eval_now;
    wire       is_break;
    wire       is_fe;
    wire       is_pe;
    wire       push_attempt;
    wire       fifo_has_room;

    assign rx_active_en = uart_en_i && rx_en_i;
    assign max_bit_idx  = {1'b1, wlen_i};

    // 3-Sample Majority Voter at os_cnt == 8 (samples taken at 6, 7, 8)
    assign maj_bit      = (s0 & s1) | (s1 & rx_eff_i) | (s0 & rx_eff_i);

    always @(*) begin
        case (wlen_i)
            2'b00:   rx_data_masked = {3'b000, rx_shift[4:0]};
            2'b01:   rx_data_masked = {2'b00,  rx_shift[5:0]};
            2'b10:   rx_data_masked = {1'b0,   rx_shift[6:0]};
            default: rx_data_masked = rx_shift;
        endcase
    end

    assign exp_par = sps_i ? (~eps_i) : (eps_i ? (^rx_data_masked) : (~(^rx_data_masked)));

    // Evaluate completed frame at exact Stop-bit center (os_cnt == 8)
    assign stop_eval_now = rx_active_en && os16_tick_i &&
                           (state == RX_STOP) && (os_cnt == 4'd8);

    assign is_break      = (maj_bit == 1'b0) && (rx_data_masked == 8'h00) &&
                           ((!pen_i) || (par_sample == 1'b0));
    assign is_fe         = (maj_bit == 1'b0) && (!is_break);
    assign is_pe         = pen_i && (!is_break) && (par_sample != exp_par);

    assign push_attempt  = stop_eval_now;
    assign fifo_has_room = (!fifo_full_i) || fifo_pop_i;

    assign fifo_push_o   = push_attempt && fifo_has_room;
    assign fifo_din_o    = {is_break, is_fe, is_pe, rx_data_masked};

    assign be_pulse_o    = stop_eval_now && is_break;
    assign fe_pulse_o    = stop_eval_now && is_fe;
    assign pe_pulse_o    = stop_eval_now && is_pe;
    assign oe_pulse_o    = push_attempt  && (!fifo_has_room);

    assign rx_busy_o     = (state != RX_IDLE);

    // Hardware Auto-RTS (active-low: 1=throttle when rx_cnt >= rts_trig)
    assign rts_int_o     = rts_en_i ? (fifo_cnt_i >= {1'b0, rts_trig_i}) : (~rts_sw_i);

    //--------------------------------------------------------------------------
    // 1. 16x Oversampling RX State Machine
    //--------------------------------------------------------------------------
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            state      <= RX_IDLE;
            os_cnt     <= 4'd0;
            bit_cnt    <= 3'd0;
            rx_shift   <= 8'h00;
            par_sample <= 1'b0;
            s0         <= 1'b1;
            s1         <= 1'b1;
        end else if (!rx_active_en) begin
            state      <= RX_IDLE;
            os_cnt     <= 4'd0;
            bit_cnt    <= 3'd0;
            rx_shift   <= 8'h00;
            par_sample <= 1'b0;
            s0         <= 1'b1;
            s1         <= 1'b1;
        end else if (os16_tick_i) begin
            case (state)
                RX_IDLE: begin
                    if (rx_eff_i == 1'b0) begin
                        // First tick seeing LOW -> count from os_cnt=1
                        os_cnt   <= 4'd1;
                        bit_cnt  <= 3'd0;
                        rx_shift <= 8'h00;
                        state    <= RX_START;
                    end
                end

                RX_START: begin
                    if (os_cnt == 4'd6) begin
                        s0     <= rx_eff_i;
                        os_cnt <= os_cnt + 4'd1;
                    end else if (os_cnt == 4'd7) begin
                        s1     <= rx_eff_i;
                        os_cnt <= os_cnt + 4'd1;
                    end else if (os_cnt == 4'd8) begin
                        if (maj_bit == 1'b1) begin
                            // False-Start glitch rejected!
                            os_cnt <= 4'd0;
                            state  <= RX_IDLE;
                        end else begin
                            os_cnt <= os_cnt + 4'd1;
                        end
                    end else if (os_cnt == 4'd15) begin
                        os_cnt  <= 4'd0;
                        bit_cnt <= 3'd0;
                        state   <= RX_DATA;
                    end else begin
                        os_cnt <= os_cnt + 4'd1;
                    end
                end

                RX_DATA: begin
                    if (os_cnt == 4'd6) begin
                        s0     <= rx_eff_i;
                        os_cnt <= os_cnt + 4'd1;
                    end else if (os_cnt == 4'd7) begin
                        s1     <= rx_eff_i;
                        os_cnt <= os_cnt + 4'd1;
                    end else if (os_cnt == 4'd8) begin
                        rx_shift[bit_cnt] <= maj_bit;
                        os_cnt            <= os_cnt + 4'd1;
                    end else if (os_cnt == 4'd15) begin
                        os_cnt <= 4'd0;
                        if (bit_cnt == max_bit_idx) begin
                            state <= pen_i ? RX_PARITY : RX_STOP;
                        end else begin
                            bit_cnt <= bit_cnt + 3'd1;
                        end
                    end else begin
                        os_cnt <= os_cnt + 4'd1;
                    end
                end

                RX_PARITY: begin
                    if (os_cnt == 4'd6) begin
                        s0     <= rx_eff_i;
                        os_cnt <= os_cnt + 4'd1;
                    end else if (os_cnt == 4'd7) begin
                        s1     <= rx_eff_i;
                        os_cnt <= os_cnt + 4'd1;
                    end else if (os_cnt == 4'd8) begin
                        par_sample <= maj_bit;
                        os_cnt     <= os_cnt + 4'd1;
                    end else if (os_cnt == 4'd15) begin
                        os_cnt <= 4'd0;
                        state  <= RX_STOP;
                    end else begin
                        os_cnt <= os_cnt + 4'd1;
                    end
                end

                RX_STOP: begin
                    if (os_cnt == 4'd6) begin
                        s0     <= rx_eff_i;
                        os_cnt <= os_cnt + 4'd1;
                    end else if (os_cnt == 4'd7) begin
                        s1     <= rx_eff_i;
                        os_cnt <= os_cnt + 4'd1;
                    end else if (os_cnt == 4'd8) begin
                        if (is_break) begin
                            os_cnt <= 4'd0;
                            state  <= RX_BREAK_WAIT;
                        end else if (is_fe) begin
                            os_cnt <= os_cnt + 4'd1;
                            state  <= RX_FE_WAIT;
                        end else begin
                            // Valid Stop=1 -> Early release (+7 ticks drift margin)
                            os_cnt <= 4'd0;
                            state  <= RX_IDLE;
                        end
                    end else begin
                        os_cnt <= os_cnt + 4'd1;
                    end
                end

                RX_FE_WAIT: begin
                    if (os_cnt == 4'd15) begin
                        os_cnt <= 4'd0;
                        state  <= RX_IDLE;
                    end else begin
                        os_cnt <= os_cnt + 4'd1;
                    end
                end

                RX_BREAK_WAIT: begin
                    // Wait for line to return Mark (1) so continuous Break pushes 1x only
                    if (rx_eff_i == 1'b1) begin
                        os_cnt <= 4'd0;
                        state  <= RX_IDLE;
                    end
                end

                default: begin
                    state  <= RX_IDLE;
                    os_cnt <= 4'd0;
                end
            endcase
        end
    end

    //--------------------------------------------------------------------------
    // 2. RX Idle Timeout (RTO) Counter (Triggers Once per Idle Period)
    //--------------------------------------------------------------------------
    wire [11:0] rto_limit;
    assign rto_limit = ({rto_bits_i, 4'b0000} != 12'd0) ?
                       ({rto_bits_i, 4'b0000} - 12'd1)  : 12'd0;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            rto_cnt     <= 12'd0;
            rto_fired   <= 1'b0;
            rto_pulse_o <= 1'b0;
        end else begin
            rto_pulse_o <= 1'b0;

            if ((!rx_active_en) || (rto_bits_i == 8'd0) || fifo_flush_i ||
                fifo_empty_i || (state != RX_IDLE) || fifo_push_o || fifo_pop_i) begin
                rto_cnt   <= 12'd0;
                rto_fired <= 1'b0;
            end else if (os16_tick_i && (!rto_fired)) begin
                if (rto_cnt >= rto_limit) begin
                    rto_pulse_o <= 1'b1;
                    rto_fired   <= 1'b1;
                    rto_cnt     <= 12'd0;
                end else begin
                    rto_cnt <= rto_cnt + 12'd1;
                end
            end
        end
    end

endmodule
