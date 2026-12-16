//==============================================================================
// Module  : uart_apb_if
// Project : SPARK-X1000 Mini SoC (IP #11: UART Controller)
// Desc    : AMBA 3/4 APB2 Slave Interface (PSEL[3], Base: 0x4000_3000, 0-WS)
//           + 10-Register CSR Bank, 8-Source Interrupt Aggregator & Dual DMA Req
//==============================================================================
`timescale 1ns/1ps

module uart_apb_if (
    input  wire        pclk,
    input  wire        preset_n,

    // AMBA 3/4 APB2 Slave Interface (PSEL[3])
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    output reg  [31:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // Configuration Outputs to Baud, TX, RX & Loopback Mux
    output reg  [11:0] ibrd_o,
    output reg  [3:0]  fbrd_o,
    output reg  [1:0]  wlen_o,
    output reg         stp2_o,
    output reg         pen_o,
    output reg         eps_o,
    output reg         sps_o,
    output reg         tx_brk_o,
    output reg         uart_en_o,
    output reg         tx_en_o,
    output reg         rx_en_o,
    output reg         loopback_en_o,
    output reg         rts_en_o,
    output reg         cts_en_o,
    output reg         rts_sw_o,
    output reg  [3:0]  rts_trig_o,
    output reg  [7:0]  rto_bits_o,

    // FIFO Control & Data Interfaces
    output wire        tx_fifo_push_o,
    output wire [7:0]  tx_fifo_din_o,
    output wire        tx_fifo_flush_o,
    input  wire        tx_fifo_full_i,
    input  wire        tx_fifo_empty_i,
    input  wire [4:0]  tx_fifo_cnt_i,

    output wire        rx_fifo_pop_o,
    output wire        rx_fifo_flush_o,
    input  wire [10:0] rx_fifo_dout_i,
    input  wire        rx_fifo_full_i,
    input  wire        rx_fifo_empty_i,
    input  wire [4:0]  rx_fifo_cnt_i,

    // Live Status & Event Pulses from TX / RX Engines
    input  wire        tx_busy_i,
    input  wire        rx_busy_i,
    input  wire        cts_n_eff_i,
    input  wire        tc_pulse_i,
    input  wire        rto_pulse_i,
    input  wire        pe_pulse_i,
    input  wire        fe_pulse_i,
    input  wire        be_pulse_i,
    input  wire        oe_pulse_i,

    // DMA Handshake & Interrupt Outputs
    output wire        uart_tx_dma_req_o,
    output wire        uart_rx_dma_req_o,
    output wire        uart_irq_o
);

    //--------------------------------------------------------------------------
    // Register Word Indices (paddr[11:2])
    //--------------------------------------------------------------------------
    localparam [9:0] REG_DR      = 10'd0; // 0x000 R/W (FIFO Push/Pop)
    localparam [9:0] REG_SR      = 10'd1; // 0x004 RO
    localparam [9:0] REG_IBRD    = 10'd2; // 0x008 R/W
    localparam [9:0] REG_FBRD    = 10'd3; // 0x00C R/W
    localparam [9:0] REG_LCR     = 10'd4; // 0x010 R/W
    localparam [9:0] REG_CR      = 10'd5; // 0x014 R/W
    localparam [9:0] REG_FCR     = 10'd6; // 0x018 R/W
    localparam [9:0] REG_IER     = 10'd7; // 0x01C R/W
    localparam [9:0] REG_ISR     = 10'd8; // 0x020 RO/W1C
    localparam [9:0] REG_RTO_CFG = 10'd9; // 0x024 R/W

    wire [9:0]  word_idx;
    wire        addr_oor;
    wire        apb_access;
    wire        apb_wr_valid;
    wire        apb_rd_valid;
    wire [31:0] wmask;

    reg         tx_dma_en_reg;
    reg         rx_dma_en_reg;
    reg  [3:0]  tx_trig_reg;
    reg  [3:0]  rx_trig_reg;
    reg  [7:0]  ier_reg;

    reg         tc_flag;
    reg         rto_flag;
    reg         pe_flag;
    reg         fe_flag;
    reg         be_flag;
    reg         oe_flag;

    wire        tx_lvl_flag;
    wire        rx_lvl_flag;
    wire [7:0]  isr_vec;

    assign word_idx        = paddr[11:2];
    assign addr_oor        = (word_idx > REG_RTO_CFG);
    assign apb_access      = psel && penable;
    assign apb_wr_valid    = apb_access && pwrite    && (!addr_oor);
    assign apb_rd_valid    = apb_access && (!pwrite) && (!addr_oor);

    assign pready          = 1'b1; // 0-Wait-State APB2 Slave
    assign pslverr         = apb_access && addr_oor;
    assign wmask           = {{8{pstrb[3]}}, {8{pstrb[2]}}, {8{pstrb[1]}}, {8{pstrb[0]}}};

    // FIFO Action Strobes (Qualified strictly with APB ACCESS phase)
    assign tx_fifo_push_o  = apb_wr_valid && (word_idx == REG_DR) && pstrb[0];
    assign tx_fifo_din_o   = pwdata[7:0];
    assign tx_fifo_flush_o = apb_wr_valid && (word_idx == REG_FCR) && pstrb[2] && pwdata[16];

    assign rx_fifo_pop_o   = apb_rd_valid && (word_idx == REG_DR);
    assign rx_fifo_flush_o = apb_wr_valid && (word_idx == REG_FCR) && pstrb[2] && pwdata[17];

    // Live Level Flags & Aggregated Interrupt
    assign tx_lvl_flag = uart_en_o && tx_en_o && (tx_fifo_cnt_i <= {1'b0, tx_trig_reg});
    assign rx_lvl_flag = uart_en_o && rx_en_o && (!rx_fifo_empty_i) &&
                         (rx_fifo_cnt_i >= {1'b0, rx_trig_reg});

    assign isr_vec     = {oe_flag, be_flag, fe_flag, pe_flag,
                          rto_flag, rx_lvl_flag, tc_flag, tx_lvl_flag};
    assign uart_irq_o  = |(isr_vec & ier_reg);

    // Dual-Channel DMA Level Requests (Strict SVA_U03 & SVA_U04 Compliance)
    assign uart_tx_dma_req_o = tx_dma_en_reg && uart_en_o && tx_en_o && (!tx_fifo_full_i);
    assign uart_rx_dma_req_o = rx_dma_en_reg && uart_en_o && rx_en_o && (!rx_fifo_empty_i);

    //--------------------------------------------------------------------------
    // 1. Sequential CSR Writes & Interrupt Flag Latches (HW Set > SW W1C)
    //--------------------------------------------------------------------------
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            ibrd_o        <= 12'h008; // Default 115200 bps @ 16 MHz
            fbrd_o        <= 4'hB;
            wlen_o        <= 2'b11;   // Default 8N1
            stp2_o        <= 1'b0;
            pen_o         <= 1'b0;
            eps_o         <= 1'b0;
            sps_o         <= 1'b0;
            tx_brk_o      <= 1'b0;
            uart_en_o     <= 1'b0;
            tx_en_o       <= 1'b0;
            rx_en_o       <= 1'b0;
            loopback_en_o <= 1'b0;
            rts_en_o      <= 1'b0;
            cts_en_o      <= 1'b0;
            rts_sw_o      <= 1'b0;
            tx_dma_en_reg <= 1'b0;
            rx_dma_en_reg <= 1'b0;
            tx_trig_reg   <= 4'd4;
            rx_trig_reg   <= 4'd4;
            rts_trig_o    <= 4'd8;
            ier_reg       <= 8'h00;
            rto_bits_o    <= 8'h20;   // Default 32 bit-times
            tc_flag       <= 1'b0;
            rto_flag      <= 1'b0;
            pe_flag       <= 1'b0;
            fe_flag       <= 1'b0;
            be_flag       <= 1'b0;
            oe_flag       <= 1'b0;
        end else begin
            // 1A. APB CSR Writes (Applied before HW Set so HW Set > SW W1C)
            if (apb_wr_valid) begin
                case (word_idx)
                    REG_IBRD: begin
                        ibrd_o <= (ibrd_o & (~wmask[11:0])) | (pwdata[11:0] & wmask[11:0]);
                    end
                    REG_FBRD: begin
                        if (pstrb[0]) fbrd_o <= pwdata[3:0];
                    end
                    REG_LCR: begin
                        if (pstrb[0]) begin
                            wlen_o   <= pwdata[1:0];
                            stp2_o   <= pwdata[2];
                            pen_o    <= pwdata[3];
                            eps_o    <= pwdata[4];
                            sps_o    <= pwdata[5];
                            tx_brk_o <= pwdata[6];
                        end
                    end
                    REG_CR: begin
                        if (pstrb[0]) begin
                            uart_en_o     <= pwdata[0];
                            tx_en_o       <= pwdata[1];
                            rx_en_o       <= pwdata[2];
                            loopback_en_o <= pwdata[3];
                            rts_en_o      <= pwdata[4];
                            cts_en_o      <= pwdata[5];
                            rts_sw_o      <= pwdata[6];
                        end
                        if (pstrb[1]) begin
                            tx_dma_en_reg <= pwdata[8];
                            rx_dma_en_reg <= pwdata[9];
                        end
                    end
                    REG_FCR: begin
                        if (pstrb[0]) begin
                            tx_trig_reg <= pwdata[3:0];
                            rx_trig_reg <= pwdata[7:4];
                        end
                        if (pstrb[1]) begin
                            rts_trig_o <= pwdata[11:8];
                        end
                    end
                    REG_IER: begin
                        if (pstrb[0]) ier_reg <= pwdata[7:0];
                    end
                    REG_ISR: begin
                        if (pstrb[0]) begin
                            if (pwdata[1]) tc_flag  <= 1'b0;
                            if (pwdata[3]) rto_flag <= 1'b0;
                            if (pwdata[4]) pe_flag  <= 1'b0;
                            if (pwdata[5]) fe_flag  <= 1'b0;
                            if (pwdata[6]) be_flag  <= 1'b0;
                            if (pwdata[7]) oe_flag  <= 1'b0;
                        end
                    end
                    REG_RTO_CFG: begin
                        if (pstrb[0]) rto_bits_o <= pwdata[7:0];
                    end
                    default: ; // DR (FIFO) & SR (RO)
                endcase
            end

            // 1B. Hardware Event Flag Sets (Priority: HW Set > SW W1C)
            if (tc_pulse_i)  tc_flag  <= 1'b1;
            if (rto_pulse_i) rto_flag <= 1'b1;
            if (pe_pulse_i)  pe_flag  <= 1'b1;
            if (fe_pulse_i)  fe_flag  <= 1'b1;
            if (be_pulse_i)  be_flag  <= 1'b1;
            if (oe_pulse_i)  oe_flag  <= 1'b1;
        end
    end

    //--------------------------------------------------------------------------
    // 2. Combinational APB Read Multiplexer
    //--------------------------------------------------------------------------
    always @(*) begin
        prdata = 32'h0000_0000;
        if (psel && (!pwrite) && (!addr_oor)) begin
            case (word_idx)
                REG_DR:      prdata = {21'd0, rx_fifo_dout_i};
                REG_SR:      prdata = {11'd0, rx_fifo_cnt_i, 3'd0, tx_fifo_cnt_i,
                                       rx_fifo_full_i, rx_fifo_empty_i,
                                       tx_fifo_full_i, tx_fifo_empty_i,
                                       1'b0, (~cts_n_eff_i), rx_busy_i, tx_busy_i};
                REG_IBRD:    prdata = {20'd0, ibrd_o};
                REG_FBRD:    prdata = {28'd0, fbrd_o};
                REG_LCR:     prdata = {25'd0, tx_brk_o, sps_o, eps_o, pen_o, stp2_o, wlen_o};
                REG_CR:      prdata = {22'd0, rx_dma_en_reg, tx_dma_en_reg, 1'b0,
                                       rts_sw_o, cts_en_o, rts_en_o, loopback_en_o,
                                       rx_en_o, tx_en_o, uart_en_o};
                REG_FCR:     prdata = {20'd0, rts_trig_o, rx_trig_reg, tx_trig_reg};
                REG_IER:     prdata = {24'd0, ier_reg};
                REG_ISR:     prdata = {24'd0, isr_vec};
                REG_RTO_CFG: prdata = {24'd0, rto_bits_o};
                default:     prdata = 32'h0000_0000;
            endcase
        end
    end

endmodule
