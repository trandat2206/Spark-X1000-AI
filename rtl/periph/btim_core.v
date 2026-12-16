//==============================================================================
// Module  : btim_core
// Project : SPARK-X1000 Mini SoC (IP #9: BTIM — 32-Bit Basic Timer)
// Desc    : 16-Bit Prescaler (Shadow-Buffered), 32-Bit Up/Down Counter,
//           Auto-Reload Shadow (ARPE), One-Pulse Mode (OPM), Update Event
//           Filter (UDIS/URS), Interrupt & DMA Request/Ack Handshake
//==============================================================================
`timescale 1ns/1ps

module btim_core (
    input  wire        pclk,
    input  wire        preset_n,

    // Control & Configuration Inputs from btim_apb_if
    input  wire        cen_i,
    input  wire        udis_i,
    input  wire        urs_i,
    input  wire        opm_i,
    input  wire        dir_i,          // 0 = Up-Counting, 1 = Down-Counting
    input  wire        arpe_i,         // 1 = Buffer ARR until Update Event
    input  wire        uie_i,
    input  wire        ude_i,
    input  wire        ug_pulse_i,     // 1-cycle Software Update Generation strobe

    input  wire        cnt_wr_en_i,
    input  wire [31:0] cnt_wr_data_i,
    input  wire [31:0] cnt_wr_mask_i,

    input  wire [15:0] psc_reg_i,
    input  wire [31:0] arr_reg_i,

    input  wire        sr_w1c_en_i,
    input  wire [31:0] sr_w1c_mask_i,

    input  wire        uev_cnt_wr_en_i,
    input  wire [31:0] uev_cnt_wr_data_i,
    input  wire [31:0] uev_cnt_wr_mask_i,

    // DMA Handshake Interface (DMA REQ[6] / ACK[6])
    output reg         btim_dma_req_o,
    input  wire        btim_dma_ack_i,

    // Interrupt & Trigger Outputs
    output wire        btim_irq_o,
    output reg         btim_trgo_o,
    output wire        opm_stop_o,

    // Status & Active Shadow Outputs back to btim_apb_if
    output reg  [31:0] cnt_o,
    output wire [31:0] arr_shadow_o,
    output reg  [15:0] psc_shadow_o,
    output reg  [15:0] psc_cnt_o,
    output reg         uif_o,
    output reg         dma_ovf_o,
    output reg  [31:0] uev_cnt_o
);

    //--------------------------------------------------------------------------
    // 1. Active Auto-Reload Value (0-Cycle Transparent When ARPE=0)
    //--------------------------------------------------------------------------
    reg  [31:0] arr_shadow_reg;
    wire [31:0] arr_eff;

    assign arr_eff      = arpe_i ? arr_shadow_reg : arr_reg_i;
    assign arr_shadow_o = arr_eff;

    //--------------------------------------------------------------------------
    // 2. Prescaler Tick & Counter Wrap Combinational Qualification
    //--------------------------------------------------------------------------
    wire        psc_tick;
    wire        cnt_wrap;
    wire        uev_hw;
    wire        uev_sw;
    wire        uev_any;
    wire        uev_irq_dma;
    wire [31:0] cnt_sw_next;

    assign psc_tick    = cen_i && (psc_cnt_o >= psc_shadow_o);
    assign cnt_wrap    = psc_tick && (dir_i ? (cnt_o == 32'd0) : (cnt_o >= arr_eff));

    // Hardware overflow UEV vs. Software EGR.UG UEV (both strictly gated by ~udis_i)
    assign uev_hw      = cnt_wrap && (!udis_i);
    assign uev_sw      = ug_pulse_i && (!udis_i);
    assign uev_any     = uev_hw || uev_sw;

    // URS=1 suppresses UIF & DMA_REQ on software UG (unless simultaneous HW wrap)
    assign uev_irq_dma = uev_hw || (uev_sw && (!urs_i));

    // Auto-clear CR1.CEN on One-Pulse Mode hardware update
    assign opm_stop_o  = opm_i && uev_hw;

    // Interrupt output (Level-High)
    assign btim_irq_o  = uif_o && uie_i;

    // Byte-masked Software Write value to BTIM_CNT
    assign cnt_sw_next = (cnt_o & (~cnt_wr_mask_i)) | (cnt_wr_data_i & cnt_wr_mask_i);

    //--------------------------------------------------------------------------
    // 3. Prescaler Counter & Shadow Reload
    //--------------------------------------------------------------------------
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            psc_cnt_o    <= 16'd0;
            psc_shadow_o <= 16'd0;
        end else begin
            if (uev_any) begin
                psc_shadow_o <= psc_reg_i;
            end

            if (uev_sw || psc_tick) begin
                psc_cnt_o <= 16'd0;
            end else if (cen_i) begin
                psc_cnt_o <= psc_cnt_o + 16'd1;
            end
        end
    end

    //--------------------------------------------------------------------------
    // 4. Auto-Reload Shadow Register (Tracks arr_reg when ARPE=0 to avoid stale jump)
    //--------------------------------------------------------------------------
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            arr_shadow_reg <= 32'hFFFF_FFFF;
        end else if ((!arpe_i) || uev_any) begin
            arr_shadow_reg <= arr_reg_i;
        end
    end

    //--------------------------------------------------------------------------
    // 5. 32-Bit Up/Down Counter (Priority: SW Write CNT > uev_sw > Wrap/Step)
    //--------------------------------------------------------------------------
    wire [31:0] reload_val_wrap;
    assign reload_val_wrap = uev_hw ? arr_reg_i : arr_eff;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            cnt_o <= 32'd0;
        end else if (cnt_wr_en_i) begin
            cnt_o <= cnt_sw_next;
        end else if (uev_sw) begin
            cnt_o <= dir_i ? arr_reg_i : 32'd0;
        end else if (psc_tick) begin
            if (cnt_wrap) begin
                cnt_o <= dir_i ? reload_val_wrap : 32'd0;
            end else if (dir_i) begin
                cnt_o <= cnt_o - 32'd1;
            end else begin
                cnt_o <= cnt_o + 32'd1;
            end
        end
    end

    //--------------------------------------------------------------------------
    // 6. Status Flags (UIF, DMA_OVF), UEV Saturating Counter, TRGO & DMA Req
    //--------------------------------------------------------------------------
    wire dma_trig_now;
    assign dma_trig_now = uev_irq_dma && ude_i;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            uif_o          <= 1'b0;
            dma_ovf_o      <= 1'b0;
            btim_dma_req_o <= 1'b0;
            btim_trgo_o    <= 1'b0;
            uev_cnt_o      <= 32'd0;
        end else begin
            btim_trgo_o <= uev_any;

            // UIF Flag (Priority: HW Set > SW W1C)
            if (uev_irq_dma) begin
                uif_o <= 1'b1;
            end else if (sr_w1c_en_i && sr_w1c_mask_i[0]) begin
                uif_o <= 1'b0;
            end

            // Saturating 32-bit UEV Event Counter
            if (uev_cnt_wr_en_i) begin
                uev_cnt_o <= (uev_cnt_o & (~uev_cnt_wr_mask_i)) |
                             (uev_cnt_wr_data_i & uev_cnt_wr_mask_i);
            end else if (uev_any && (uev_cnt_o != 32'hFFFF_FFFF)) begin
                uev_cnt_o <= uev_cnt_o + 32'd1;
            end

            // DMA Handshake Request & Overrun Flag (Cleared immediately if UDE==0)
            if (!ude_i) begin
                btim_dma_req_o <= 1'b0;
                if (sr_w1c_en_i && sr_w1c_mask_i[1]) begin
                    dma_ovf_o <= 1'b0;
                end
            end else begin
                if (dma_trig_now) begin
                    btim_dma_req_o <= 1'b1;
                    if (btim_dma_req_o && (!btim_dma_ack_i)) begin
                        dma_ovf_o <= 1'b1;
                    end else if (sr_w1c_en_i && sr_w1c_mask_i[1]) begin
                        dma_ovf_o <= 1'b0;
                    end
                end else begin
                    if (btim_dma_ack_i) begin
                        btim_dma_req_o <= 1'b0;
                    end
                    if (sr_w1c_en_i && sr_w1c_mask_i[1]) begin
                        dma_ovf_o <= 1'b0;
                    end
                end
            end
        end
    end

endmodule
