//==============================================================================
// Module  : spi_master_engine
// Project : SPARK-X1000 Mini SoC (IP #12: SPI Controller)
// Desc    : Full-Duplex SPI Master Engine (up to 16 MHz @ pclk1 = 32 MHz)
//           - Supports Mode 0..3 (CPOL/CPHA), 8/16-bit, MSB/LSB-First
//           - Auto Hardware CS (CS_SETUP/HOLD/IDLE) & Manual SW CS
//           - Seamless Back-to-Back Multi-Word Transfer (0 Inter-Word Gap)
//           - Trailing-Edge MISO Sampling (Full Setup Margin & 16MHz Loopback)
//==============================================================================
`timescale 1ns/1ps

module spi_master_engine (
    input  wire        pclk,
    input  wire        preset_n,

    // Control & Timing Configuration
    input  wire        spi_en_i,
    input  wire        mstr_i,
    input  wire        cpol_i,
    input  wire        cpha_i,
    input  wire        data16_i,
    input  wire        lsbfirst_i,
    input  wire        rx_ignore_i,
    input  wire [7:0]  sck_div_i,
    input  wire        cs_mode_i,      // 0 = Auto HW CS, 1 = Manual SW CS
    input  wire        sw_cs_assert_i, // Used when cs_mode_i == 1
    input  wire [3:0]  cs_setup_i,
    input  wire [3:0]  cs_hold_i,
    input  wire [3:0]  cs_idle_i,

    // TX / RX FIFO Interfaces
    input  wire        tx_fifo_empty_i,
    input  wire [15:0] tx_fifo_dout_i,
    output reg         tx_fifo_pop_o,

    input  wire        rx_fifo_full_i,
    input  wire        rx_fifo_pop_i,
    output reg         rx_fifo_push_o,
    output reg  [15:0] rx_fifo_din_o,

    // SPI Serial Outputs & Input
    output wire        sclk_m_o,
    output reg         mosi_m_o,
    input  wire        miso_eff_i,
    output wire        cs_active_m_o,  // 1 = Assert selected CS_N low

    // Status & Event Pulses
    output wire        busy_m_o,
    output reg         tc_pulse_o,
    output reg         rx_ovr_pulse_o
);

    //--------------------------------------------------------------------------
    // FSM States
    //--------------------------------------------------------------------------
    localparam [2:0] M_IDLE     = 3'd0;
    localparam [2:0] M_CS_SETUP = 3'd1;
    localparam [2:0] M_PHASE1   = 3'd2; // SCLK = ~CPOL (Leading Edge)
    localparam [2:0] M_PHASE2   = 3'd3; // SCLK =  CPOL (Trailing Edge)
    localparam [2:0] M_CS_HOLD  = 3'd4;
    localparam [2:0] M_CS_IDLE  = 3'd5;

    reg [2:0]  state;
    reg [7:0]  div_cnt;
    reg [3:0]  delay_cnt;
    reg [3:0]  bit_cnt;
    reg [15:0] tx_shift;
    reg [15:0] rx_shift;
    reg        cs_auto_reg;
    reg        b2b_loaded;

    wire       active_en;
    wire       half_tick;
    wire [3:0] last_bit_idx;

    assign active_en    = spi_en_i && mstr_i;
    assign half_tick    = (div_cnt >= sck_div_i);
    assign last_bit_idx = data16_i ? 4'd15 : 4'd7;

    // SCLK idles at CPOL everywhere except during M_PHASE1 (~CPOL)
    assign sclk_m_o      = (state == M_PHASE1) ? (~cpol_i) : cpol_i;
    assign cs_active_m_o = cs_mode_i ? sw_cs_assert_i : cs_auto_reg;
    assign busy_m_o      = (state != M_IDLE);

    //--------------------------------------------------------------------------
    // Helper Functions for MSB/LSB & 8/16-Bit Indexing
    //--------------------------------------------------------------------------
    function [0:0] get_tx_bit;
        input [15:0] word;
        input [3:0]  idx;
        input        is16;
        input        lsb;
        begin
            if (lsb) begin
                get_tx_bit = word[idx];
            end else if (is16) begin
                get_tx_bit = word[4'd15 - idx];
            end else begin
                get_tx_bit = word[4'd7 - {1'b0, idx[2:0]}];
            end
        end
    endfunction

    function [15:0] shift_rx_word;
        input [15:0] cur_rx;
        input        din_bit;
        input        is16;
        input        lsb;
        begin
            if (lsb) begin
                if (is16) begin
                    shift_rx_word = {din_bit, cur_rx[15:1]};
                end else begin
                    shift_rx_word = {8'h00, din_bit, cur_rx[7:1]};
                end
            end else begin
                if (is16) begin
                    shift_rx_word = {cur_rx[14:0], din_bit};
                end else begin
                    shift_rx_word = {8'h00, cur_rx[6:0], din_bit};
                end
            end
        end
    endfunction

    wire [15:0] next_rx_sampled;
    wire        rx_has_room;

    assign next_rx_sampled = shift_rx_word(rx_shift, miso_eff_i, data16_i, lsbfirst_i);
    assign rx_has_room     = (!rx_fifo_full_i) || rx_fifo_pop_i;

    //--------------------------------------------------------------------------
    // Combinational TX FIFO Pop & RX FIFO Push Qualifiers (0-Cycle FWFT)
    //--------------------------------------------------------------------------
    wire pop_from_idle;
    wire pop_b2b_cpha0;
    wire pop_b2b_cpha1;
    wire rx_done_now;

    assign pop_from_idle = active_en && (state == M_IDLE) && (!tx_fifo_empty_i);
    assign pop_b2b_cpha0 = active_en && (state == M_PHASE1) && half_tick &&
                           (!cpha_i) && (bit_cnt == last_bit_idx) && (!tx_fifo_empty_i);
    assign pop_b2b_cpha1 = active_en && (state == M_PHASE2) && half_tick &&
                           cpha_i && (bit_cnt == last_bit_idx) && (!tx_fifo_empty_i);

    assign rx_done_now   = active_en && (state == M_PHASE1) && half_tick &&
                           (bit_cnt == last_bit_idx);

    always @(*) begin
        tx_fifo_pop_o  = pop_from_idle || pop_b2b_cpha0 || pop_b2b_cpha1;
        rx_fifo_push_o = rx_done_now && (!rx_ignore_i) && rx_has_room;
        rx_fifo_din_o  = next_rx_sampled;
        rx_ovr_pulse_o = rx_done_now && (!rx_ignore_i) && (!rx_has_room);
    end

    //--------------------------------------------------------------------------
    // Main Sequential SPI Master FSM
    //--------------------------------------------------------------------------
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            state       <= M_IDLE;
            div_cnt     <= 8'd0;
            delay_cnt   <= 4'd0;
            bit_cnt     <= 4'd0;
            tx_shift    <= 16'h0000;
            rx_shift    <= 16'h0000;
            mosi_m_o    <= 1'b0;
            cs_auto_reg <= 1'b0;
            b2b_loaded  <= 1'b0;
            tc_pulse_o  <= 1'b0;
        end else begin
            tc_pulse_o <= 1'b0;

            if (!active_en) begin
                state       <= M_IDLE;
                div_cnt     <= 8'd0;
                delay_cnt   <= 4'd0;
                bit_cnt     <= 4'd0;
                mosi_m_o    <= 1'b0;
                cs_auto_reg <= 1'b0;
                b2b_loaded  <= 1'b0;
            end else begin
                case (state)
                    //----------------------------------------------------------
                    // M_IDLE: Launch Transaction on TX FIFO Non-Empty
                    //----------------------------------------------------------
                    M_IDLE: begin
                        div_cnt    <= 8'd0;
                        bit_cnt    <= 4'd0;
                        b2b_loaded <= 1'b0;

                        if (!tx_fifo_empty_i) begin
                            tx_shift <= tx_fifo_dout_i;
                            rx_shift <= 16'h0000;
                            mosi_m_o <= get_tx_bit(tx_fifo_dout_i, 4'd0, data16_i, lsbfirst_i);

                            if (!cs_mode_i) begin
                                // Auto Hardware CS
                                cs_auto_reg <= 1'b1;
                                if (cs_setup_i == 4'd0) begin
                                    if (!cpha_i) begin
                                        // Guarantee >=1 pclk MOSI setup for CPHA=0
                                        delay_cnt <= 4'd0;
                                        state     <= M_CS_SETUP;
                                    end else begin
                                        state <= M_PHASE1;
                                    end
                                end else begin
                                    delay_cnt <= cs_setup_i - 4'd1;
                                    state     <= M_CS_SETUP;
                                end
                            end else begin
                                // Manual SW CS: CS already controlled by software
                                if (!cpha_i) begin
                                    delay_cnt <= 4'd0;
                                    state     <= M_CS_SETUP;
                                end else begin
                                    state <= M_PHASE1;
                                end
                            end
                        end
                    end

                    //----------------------------------------------------------
                    // M_CS_SETUP: CS-to-SCLK Setup Window (MOSI Pre-Driven)
                    //----------------------------------------------------------
                    M_CS_SETUP: begin
                        if ((!cs_mode_i && (cs_setup_i == 4'd0)) || cs_mode_i) begin
                            // Minimal 1-cycle setup for CPHA=0 when setup==0 or Manual CS
                            div_cnt <= 8'd0;
                            state   <= M_PHASE1;
                        end else if (half_tick) begin
                            div_cnt <= 8'd0;
                            if (delay_cnt == 4'd0) begin
                                state <= M_PHASE1;
                            end else begin
                                delay_cnt <= delay_cnt - 4'd1;
                            end
                        end else begin
                            div_cnt <= div_cnt + 8'd1;
                        end
                    end

                    //----------------------------------------------------------
                    // M_PHASE1: SCLK = ~CPOL -> Sample MISO at Trailing Edge
                    //----------------------------------------------------------
                    M_PHASE1: begin
                        if (half_tick) begin
                            div_cnt  <= 8'd0;
                            rx_shift <= next_rx_sampled;
                            state    <= M_PHASE2;

                            if (!cpha_i) begin
                                // CPHA=0 shifts next MOSI bit on Trailing Edge
                                if (bit_cnt < last_bit_idx) begin
                                    mosi_m_o <= get_tx_bit(tx_shift, bit_cnt + 4'd1, data16_i, lsbfirst_i);
                                end else if (!tx_fifo_empty_i) begin
                                    // Pre-load next word for 0-gap back-to-back CPHA=0
                                    tx_shift   <= tx_fifo_dout_i;
                                    mosi_m_o   <= get_tx_bit(tx_fifo_dout_i, 4'd0, data16_i, lsbfirst_i);
                                    b2b_loaded <= 1'b1;
                                end else begin
                                    b2b_loaded <= 1'b0;
                                end
                            end
                        end else begin
                            div_cnt <= div_cnt + 8'd1;
                        end
                    end

                    //----------------------------------------------------------
                    // M_PHASE2: SCLK = CPOL -> Advance Bit / Back-to-Back / Hold
                    //----------------------------------------------------------
                    M_PHASE2: begin
                        if (half_tick) begin
                            div_cnt <= 8'd0;

                            if (bit_cnt < last_bit_idx) begin
                                bit_cnt <= bit_cnt + 4'd1;
                                if (cpha_i) begin
                                    // CPHA=1 drives next MOSI bit on next Leading Edge
                                    mosi_m_o <= get_tx_bit(tx_shift, bit_cnt + 4'd1, data16_i, lsbfirst_i);
                                end
                                state <= M_PHASE1;
                            end else if ((!cpha_i) && b2b_loaded) begin
                                // Seamless back-to-back word (CPHA=0)
                                bit_cnt    <= 4'd0;
                                rx_shift   <= 16'h0000;
                                b2b_loaded <= 1'b0;
                                state      <= M_PHASE1;
                            end else if (cpha_i && (!tx_fifo_empty_i)) begin
                                // Seamless back-to-back word (CPHA=1)
                                tx_shift <= tx_fifo_dout_i;
                                rx_shift <= 16'h0000;
                                bit_cnt  <= 4'd0;
                                mosi_m_o <= get_tx_bit(tx_fifo_dout_i, 4'd0, data16_i, lsbfirst_i);
                                state    <= M_PHASE1;
                            end else begin
                                // All queued words transmitted
                                bit_cnt    <= 4'd0;
                                b2b_loaded <= 1'b0;
                                if (cs_mode_i) begin
                                    tc_pulse_o <= 1'b1;
                                    state      <= M_IDLE;
                                end else if (cs_hold_i != 4'd0) begin
                                    delay_cnt <= cs_hold_i - 4'd1;
                                    state     <= M_CS_HOLD;
                                end else begin
                                    cs_auto_reg <= 1'b0;
                                    tc_pulse_o  <= 1'b1;
                                    if (cs_idle_i != 4'd0) begin
                                        delay_cnt <= cs_idle_i - 4'd1;
                                        state     <= M_CS_IDLE;
                                    end else begin
                                        state <= M_IDLE;
                                    end
                                end
                            end
                        end else begin
                            div_cnt <= div_cnt + 8'd1;
                        end
                    end

                    //----------------------------------------------------------
                    // M_CS_HOLD: Hold CS_N Low After Last SCLK Trailing Edge
                    //----------------------------------------------------------
                    M_CS_HOLD: begin
                        if (half_tick) begin
                            div_cnt <= 8'd0;
                            if (delay_cnt == 4'd0) begin
                                cs_auto_reg <= 1'b0;
                                tc_pulse_o  <= 1'b1;
                                if (cs_idle_i != 4'd0) begin
                                    delay_cnt <= cs_idle_i - 4'd1;
                                    state     <= M_CS_IDLE;
                                end else begin
                                    state <= M_IDLE;
                                end
                            end else begin
                                delay_cnt <= delay_cnt - 4'd1;
                            end
                        end else begin
                            div_cnt <= div_cnt + 8'd1;
                        end
                    end

                    //----------------------------------------------------------
                    // M_CS_IDLE: Minimum CS_N High Recovery Window Between Frames
                    //----------------------------------------------------------
                    M_CS_IDLE: begin
                        if (half_tick) begin
                            div_cnt <= 8'd0;
                            if (delay_cnt == 4'd0) begin
                                state <= M_IDLE;
                            end else begin
                                delay_cnt <= delay_cnt - 4'd1;
                            end
                        end else begin
                            div_cnt <= div_cnt + 8'd1;
                        end
                    end

                    default: begin
                        state       <= M_IDLE;
                        cs_auto_reg <= 1'b0;
                    end
                endcase
            end
        end
    end

endmodule
