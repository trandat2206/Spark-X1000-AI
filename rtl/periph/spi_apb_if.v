//==============================================================================
// Module  : spi_apb_if
// Project : SPARK-X1000 Mini SoC (IP #12: SPI Controller)
// Desc    : AMBA 3/4 APB1 Slave Interface (PSEL[1], Base: 0x4001_1000, 0-WS)
//           + 8-Register CSR Bank, 5-Source Interrupt Aggregator & Dual DMA Req
//==============================================================================
`timescale 1ns/1ps

module spi_apb_if (
    input  wire        pclk,
    input  wire        preset_n,

    // AMBA 3/4 APB1 Slave Interface (PSEL[1], 32 MHz)
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    output reg  [31:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // Configuration Outputs to Master, Slave & Pinmux
    output reg         spi_en_o,
    output reg         mstr_o,
    output reg         cpol_o,
    output reg         cpha_o,
    output reg         data16_o,
    output reg         lsbfirst_o,
    output reg         loopback_en_o,
    output reg         rx_ignore_o,
    output reg  [7:0]  sck_div_o,
    output reg  [1:0]  cs_sel_o,
    output reg         cs_mode_o,
    output reg         sw_cs_assert_o,
    output reg  [3:0]  cs_setup_o,
    output reg  [3:0]  cs_hold_o,
    output reg  [3:0]  cs_idle_o,

    // FIFO Control & Data Interfaces
    output wire        tx_fifo_push_o,
    output wire [15:0] tx_fifo_din_o,
    output wire        tx_fifo_flush_o,
    input  wire        tx_fifo_full_i,
    input  wire        tx_fifo_empty_i,
    input  wire [4:0]  tx_fifo_cnt_i,

    output wire        rx_fifo_pop_o,
    output wire        rx_fifo_flush_o,
    input  wire [15:0] rx_fifo_dout_i,
    input  wire        rx_fifo_full_i,
    input  wire        rx_fifo_empty_i,
    input  wire [4:0]  rx_fifo_cnt_i,

    // Status & Event Pulses from Active Engine
    input  wire        busy_i,
    input  wire        tc_pulse_i,
    input  wire        rx_ovr_pulse_i,
    input  wire        tx_ur_pulse_i,

    // DMA Requests & Interrupt Output
    output wire        spi_tx_dma_req_o,
    output wire        spi_rx_dma_req_o,
    output wire        spi_irq_o
);

    //--------------------------------------------------------------------------
    // Register Word Indices (paddr[11:2])
    //--------------------------------------------------------------------------
    localparam [9:0] REG_DR      = 10'd0; // 0x000 R/W (FIFO Push/Pop)
    localparam [9:0] REG_SR      = 10'd1; // 0x004 RO
    localparam [9:0] REG_CR      = 10'd2; // 0x008 R/W
    localparam [9:0] REG_CLK_DIV = 10'd3; // 0x00C R/W
    localparam [9:0] REG_CS_CTRL = 10'd4; // 0x010 R/W
    localparam [9:0] REG_FCR     = 10'd5; // 0x014 R/W
    localparam [9:0] REG_IER     = 10'd6; // 0x018 R/W
    localparam [9:0] REG_ISR     = 10'd7; // 0x01C RO/W1C

    wire [9:0] word_idx;
    wire       addr_oor;
    wire       apb_access;
    wire       apb_wr_valid;
    wire       apb_rd_valid;

    reg        tx_dma_en_reg;
    reg        rx_dma_en_reg;
    reg  [3:0] tx_trig_reg;
    reg  [3:0] rx_trig_reg;
    reg  [4:0] ier_reg;

    reg        tc_flag;
    reg        rx_ovr_flag;
    reg        tx_ur_flag;

    wire       tx_lvl_flag;
    wire       rx_lvl_flag;
    wire [4:0] isr_vec;

    assign word_idx        = paddr[11:2];
    assign addr_oor        = (word_idx > REG_ISR);
    assign apb_access      = psel && penable;
    assign apb_wr_valid    = apb_access && pwrite    && (!addr_oor);
    assign apb_rd_valid    = apb_access && (!pwrite) && (!addr_oor);

    assign pready          = 1'b1; // 0-Wait-State APB1 Slave
    assign pslverr         = apb_access && addr_oor;

    // FIFO Action Strobes (Supports 8-bit, 16-bit & 32-bit APB/DMA accesses)
    assign tx_fifo_push_o  = apb_wr_valid && (word_idx == REG_DR) && (|pstrb[1:0]);
    assign tx_fifo_din_o   = {(pstrb[1] ? pwdata[15:8] : 8'h00),
                              (pstrb[0] ? pwdata[7:0]  : 8'h00)};
    assign tx_fifo_flush_o = apb_wr_valid && (word_idx == REG_FCR) && pstrb[2] && pwdata[16];

    assign rx_fifo_pop_o   = apb_rd_valid && (word_idx == REG_DR);
    assign rx_fifo_flush_o = apb_wr_valid && (word_idx == REG_FCR) && pstrb[2] && pwdata[17];

    // Live Level Flags & 5-Source Interrupt Masking (SVA_P07)
    assign tx_lvl_flag = spi_en_o && (tx_fifo_cnt_i <= {1'b0, tx_trig_reg});
    assign rx_lvl_flag = spi_en_o && (!rx_fifo_empty_i) &&
                         (rx_fifo_cnt_i >= {1'b0, rx_trig_reg});

    assign isr_vec     = {tx_ur_flag, rx_ovr_flag, tc_flag, rx_lvl_flag, tx_lvl_flag};
    assign spi_irq_o   = |(isr_vec & ier_reg);

    // Dual-Channel DMA Level Requests (SVA_P06)
    assign spi_tx_dma_req_o = tx_dma_en_reg && spi_en_o && (!tx_fifo_full_i);
    assign spi_rx_dma_req_o = rx_dma_en_reg && spi_en_o && (!rx_fifo_empty_i);

    //--------------------------------------------------------------------------
    // 1. Sequential CSR Writes & Sticky Event Flags (HW Set > SW W1C)
    //--------------------------------------------------------------------------
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            spi_en_o       <= 1'b0;
            mstr_o         <= 1'b1;   // Default Master Mode 0
            cpol_o         <= 1'b0;
            cpha_o         <= 1'b0;
            data16_o       <= 1'b0;
            lsbfirst_o     <= 1'b0;
            loopback_en_o  <= 1'b0;
            rx_ignore_o    <= 1'b0;
            tx_dma_en_reg  <= 1'b0;
            rx_dma_en_reg  <= 1'b0;
            sck_div_o      <= 8'h03;  // Default 4 MHz @ 32 MHz
            cs_sel_o       <= 2'd0;
            cs_mode_o      <= 1'b0;
            sw_cs_assert_o <= 1'b0;
            cs_setup_o     <= 4'd1;
            cs_hold_o      <= 4'd1;
            cs_idle_o      <= 4'd1;
            tx_trig_reg    <= 4'd4;
            rx_trig_reg    <= 4'd4;
            ier_reg        <= 5'd0;
            tc_flag        <= 1'b0;
            rx_ovr_flag    <= 1'b0;
            tx_ur_flag     <= 1'b0;
        end else begin
            // 1A. APB CSR Writes (Before HW Set so HW Set > SW W1C)
            if (apb_wr_valid) begin
                case (word_idx)
                    REG_CR: begin
                        if (pstrb[0]) begin
                            spi_en_o      <= pwdata[0];
                            mstr_o        <= pwdata[1];
                            cpol_o        <= pwdata[2];
                            cpha_o        <= pwdata[3];
                            data16_o      <= pwdata[4];
                            lsbfirst_o    <= pwdata[5];
                            loopback_en_o <= pwdata[6];
                            rx_ignore_o   <= pwdata[7];
                        end
                        if (pstrb[1]) begin
                            tx_dma_en_reg <= pwdata[8];
                            rx_dma_en_reg <= pwdata[9];
                        end
                    end
                    REG_CLK_DIV: begin
                        if (pstrb[0]) sck_div_o <= pwdata[7:0];
                    end
                    REG_CS_CTRL: begin
                        if (pstrb[0]) begin
                            cs_sel_o       <= pwdata[1:0];
                            cs_mode_o      <= pwdata[4];
                            sw_cs_assert_o <= pwdata[5];
                        end
                        if (pstrb[1]) begin
                            cs_setup_o <= pwdata[11:8];
                            cs_hold_o  <= pwdata[15:12];
                        end
                        if (pstrb[2]) begin
                            cs_idle_o <= pwdata[19:16];
                        end
                    end
                    REG_FCR: begin
                        if (pstrb[0]) begin
                            tx_trig_reg <= pwdata[3:0];
                            rx_trig_reg <= pwdata[7:4];
                        end
                    end
                    REG_IER: begin
                        if (pstrb[0]) ier_reg <= pwdata[4:0];
                    end
                    REG_ISR: begin
                        if (pstrb[0]) begin
                            if (pwdata[2]) tc_flag     <= 1'b0;
                            if (pwdata[3]) rx_ovr_flag <= 1'b0;
                            if (pwdata[4]) tx_ur_flag  <= 1'b0;
                        end
                    end
                    default: ; // DR (FIFO) & SR (RO)
                endcase
            end

            // 1B. Hardware Event Flag Sets (Priority: HW Set > SW W1C)
            if (tc_pulse_i)     tc_flag     <= 1'b1;
            if (rx_ovr_pulse_i) rx_ovr_flag <= 1'b1;
            if (tx_ur_pulse_i)  tx_ur_flag  <= 1'b1;
        end
    end

    //--------------------------------------------------------------------------
    // 2. Combinational APB Read Multiplexer
    //--------------------------------------------------------------------------
    always @(*) begin
        prdata = 32'h0000_0000;
        if (psel && (!pwrite) && (!addr_oor)) begin
            case (word_idx)
                REG_DR:      prdata = data16_o ? {16'd0, rx_fifo_dout_i}
                                               : {24'd0, rx_fifo_dout_i[7:0]};
                REG_SR:      prdata = {11'd0, rx_fifo_cnt_i, 3'd0, tx_fifo_cnt_i,
                                       rx_fifo_full_i, rx_fifo_empty_i,
                                       tx_fifo_full_i, tx_fifo_empty_i,
                                       3'd0, busy_i};
                REG_CR:      prdata = {22'd0, rx_dma_en_reg, tx_dma_en_reg,
                                       rx_ignore_o, loopback_en_o, lsbfirst_o,
                                       data16_o, cpha_o, cpol_o, mstr_o, spi_en_o};
                REG_CLK_DIV: prdata = {24'd0, sck_div_o};
                REG_CS_CTRL: prdata = {12'd0, cs_idle_o, cs_hold_o, cs_setup_o,
                                       2'd0, sw_cs_assert_o, cs_mode_o, 2'd0, cs_sel_o};
                REG_FCR:     prdata = {24'd0, rx_trig_reg, tx_trig_reg};
                REG_IER:     prdata = {27'd0, ier_reg};
                REG_ISR:     prdata = {27'd0, isr_vec};
                default:     prdata = 32'h0000_0000;
            endcase
        end
    end

endmodule
