//==============================================================================
// Module  : spi_slave_engine
// Project : SPARK-X1000 Mini SoC (IP #12: SPI Controller)
// Desc    : Synchronous 2-FF Oversampled SPI Slave Engine (up to 4 MHz @ 32 MHz)
//           - Zero external clock domains (clean STA/DFT on pclk1)
//           - Supports Mode 0..3, 8/16-bit, MSB/LSB-First, Continuous Multi-Word
//           - Peek-Before-Pop on CPHA=0 eliminates false TX_UR / wasted pops
//           - Auto MISO Tri-State (miso_oe = spi_en & !mstr & !cs_n_s)
//==============================================================================
`timescale 1ns/1ps

module spi_slave_engine (
    input  wire        pclk,
    input  wire        preset_n,

    // Control Configuration
    input  wire        spi_en_i,
    input  wire        mstr_i,
    input  wire        cpol_i,
    input  wire        cpha_i,
    input  wire        data16_i,
    input  wire        lsbfirst_i,
    input  wire        rx_ignore_i,

    // External Asynchronous SPI Bus Inputs
    input  wire        sclk_in_i,
    input  wire        cs_n_in_i,
    input  wire        mosi_in_i,

    // Slave MISO Output & Auto Tri-State Enable
    output wire        miso_s_o,
    output wire        miso_oe_s_o,

    // TX / RX FIFO Interfaces
    input  wire        tx_fifo_empty_i,
    input  wire [15:0] tx_fifo_dout_i,
    output wire        tx_fifo_pop_o,

    input  wire        rx_fifo_full_i,
    input  wire        rx_fifo_pop_i,
    output wire        rx_fifo_push_o,
    output wire [15:0] rx_fifo_din_o,

    // Status & Event Pulses
    output wire        busy_s_o,
    output wire        cs_n_sync_o,
    output reg         tc_pulse_o,
    output wire        rx_ovr_pulse_o,
    output wire        tx_ur_pulse_o
);

    //--------------------------------------------------------------------------
    // 1. 2-FF Input Synchronizers (cs_n resets to 1'b1 = Deselected)
    //--------------------------------------------------------------------------
    reg sclk_ff1, sclk_ff2, sclk_d1;
    reg cs_ff1,   cs_ff2,   cs_d1;
    reg mosi_ff1, mosi_ff2;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            sclk_ff1 <= 1'b0;
            sclk_ff2 <= 1'b0;
            sclk_d1  <= 1'b0;
            cs_ff1   <= 1'b1;
            cs_ff2   <= 1'b1;
            cs_d1    <= 1'b1;
            mosi_ff1 <= 1'b0;
            mosi_ff2 <= 1'b0;
        end else begin
            sclk_ff1 <= sclk_in_i;
            sclk_ff2 <= sclk_ff1;
            sclk_d1  <= sclk_ff2;

            cs_ff1   <= cs_n_in_i;
            cs_ff2   <= cs_ff1;
            cs_d1    <= cs_ff2;

            mosi_ff1 <= mosi_in_i;
            mosi_ff2 <= mosi_ff1;
        end
    end

    wire active_en   = spi_en_i && (!mstr_i);
    wire cs_active   = active_en && (!cs_ff2);
    wire cs_fall     = active_en && (!cs_ff2) && cs_d1;
    wire cs_rise     = active_en && cs_ff2 && (!cs_d1);

    wire sclk_rise   = sclk_ff2 && (!sclk_d1);
    wire sclk_fall   = (!sclk_ff2) && sclk_d1;
    wire lead_edge   = cpol_i ? sclk_fall : sclk_rise;
    wire trail_edge  = cpol_i ? sclk_rise : sclk_fall;

    wire sample_edge = cs_active && (cpha_i ? trail_edge : lead_edge);
    wire shift_edge  = cs_active && (cpha_i ? lead_edge  : trail_edge);

    assign cs_n_sync_o = cs_ff2;
    assign miso_oe_s_o = cs_active;
    assign busy_s_o    = cs_active;

    //--------------------------------------------------------------------------
    // 2. Helper Functions for 8/16-Bit & MSB/LSB Bit Access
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

    //--------------------------------------------------------------------------
    // 3. Slave Shift Registers & Peek-Before-Pop Handshake
    //--------------------------------------------------------------------------
    reg [3:0]  bit_cnt;
    reg [15:0] tx_shift;
    reg [15:0] rx_shift;
    reg        miso_reg;
    reg        tx_peek_pending;     // CPHA=0: peeking next TX word's first bit
    reg        need_peek_on_trail;  // CPHA=0: re-arm peek at trailing edge of last bit
    reg        word_completed;

    wire [3:0]  last_bit_idx;
    wire        peek_first_bit;
    wire        commit_tx_now;
    wire [15:0] next_rx_sampled;
    wire        rx_done_now;
    wire        rx_has_room;

    assign last_bit_idx    = data16_i ? 4'd15 : 4'd7;
    assign peek_first_bit  = tx_fifo_empty_i ? 1'b0 :
                             get_tx_bit(tx_fifo_dout_i, 4'd0, data16_i, lsbfirst_i);

    // Pop TX FIFO ONLY when a word's first clock edge genuinely starts!
    // - CPHA=0: commit on first sample_edge while tx_peek_pending==1
    // - CPHA=1: commit on first shift_edge (Leading Edge) when bit_cnt==0
    assign commit_tx_now   = (!cpha_i) ? (sample_edge && tx_peek_pending) :
                                         (shift_edge  && (bit_cnt == 4'd0));

    assign tx_fifo_pop_o   = commit_tx_now && (!tx_fifo_empty_i);
    assign tx_ur_pulse_o   = commit_tx_now && tx_fifo_empty_i;

    assign next_rx_sampled = shift_rx_word(rx_shift, mosi_ff2, data16_i, lsbfirst_i);
    assign rx_done_now     = sample_edge && (bit_cnt == last_bit_idx);
    assign rx_has_room     = (!rx_fifo_full_i) || rx_fifo_pop_i;

    assign rx_fifo_push_o  = rx_done_now && (!rx_ignore_i) && rx_has_room;
    assign rx_fifo_din_o   = next_rx_sampled;
    assign rx_ovr_pulse_o  = rx_done_now && (!rx_ignore_i) && (!rx_has_room);

    // Glitch-free MISO mux: peeks FWFT head on CPHA=0 before Leading Edge 0
    assign miso_s_o        = ((!cpha_i) && tx_peek_pending) ? peek_first_bit : miso_reg;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            bit_cnt            <= 4'd0;
            tx_shift           <= 16'h0000;
            rx_shift           <= 16'h0000;
            miso_reg           <= 1'b0;
            tx_peek_pending    <= 1'b0;
            need_peek_on_trail <= 1'b0;
            word_completed     <= 1'b0;
            tc_pulse_o         <= 1'b0;
        end else begin
            tc_pulse_o <= 1'b0;

            if (!active_en) begin
                bit_cnt            <= 4'd0;
                rx_shift           <= 16'h0000;
                miso_reg           <= 1'b0;
                tx_peek_pending    <= 1'b0;
                need_peek_on_trail <= 1'b0;
                word_completed     <= 1'b0;
            end else if (cs_rise) begin
                // End of transaction (or mid-frame abort): reset cleanly
                if (word_completed) begin
                    tc_pulse_o <= 1'b1;
                end
                bit_cnt            <= 4'd0;
                rx_shift           <= 16'h0000;
                miso_reg           <= 1'b0;
                tx_peek_pending    <= 1'b0;
                need_peek_on_trail <= 1'b0;
                word_completed     <= 1'b0;
            end else if (cs_fall) begin
                bit_cnt            <= 4'd0;
                rx_shift           <= 16'h0000;
                miso_reg           <= 1'b0;
                tx_peek_pending    <= (!cpha_i);
                need_peek_on_trail <= 1'b0;
                word_completed     <= 1'b0;
            end else if (cs_active) begin
                if (!cpha_i) begin
                    //----------------------------------------------------------
                    // CPHA = 0 (Mode 0 / Mode 2): Sample Leading, Shift Trailing
                    //----------------------------------------------------------
                    if (sample_edge) begin
                        if (tx_peek_pending) begin
                            tx_shift        <= tx_fifo_empty_i ? 16'h0000 : tx_fifo_dout_i;
                            miso_reg        <= peek_first_bit; // Holds exact same bit!
                            tx_peek_pending <= 1'b0;
                        end

                        if (bit_cnt == last_bit_idx) begin
                            bit_cnt            <= 4'd0;
                            rx_shift           <= 16'h0000;
                            need_peek_on_trail <= 1'b1;
                            word_completed     <= 1'b1;
                        end else begin
                            bit_cnt  <= bit_cnt + 4'd1;
                            rx_shift <= next_rx_sampled;
                        end
                    end else if (shift_edge) begin
                        if (need_peek_on_trail) begin
                            tx_peek_pending    <= 1'b1;
                            need_peek_on_trail <= 1'b0;
                        end else begin
                            miso_reg <= get_tx_bit(tx_shift, bit_cnt, data16_i, lsbfirst_i);
                        end
                    end
                end else begin
                    //----------------------------------------------------------
                    // CPHA = 1 (Mode 1 / Mode 3): Shift Leading, Sample Trailing
                    //----------------------------------------------------------
                    if (shift_edge) begin
                        if (bit_cnt == 4'd0) begin
                            tx_shift <= tx_fifo_empty_i ? 16'h0000 : tx_fifo_dout_i;
                            miso_reg <= peek_first_bit;
                        end else begin
                            miso_reg <= get_tx_bit(tx_shift, bit_cnt, data16_i, lsbfirst_i);
                        end
                    end else if (sample_edge) begin
                        if (bit_cnt == last_bit_idx) begin
                            bit_cnt        <= 4'd0;
                            rx_shift       <= 16'h0000;
                            word_completed <= 1'b1;
                        end else begin
                            bit_cnt  <= bit_cnt + 4'd1;
                            rx_shift <= next_rx_sampled;
                        end
                    end
                end
            end
        end
    end

endmodule
