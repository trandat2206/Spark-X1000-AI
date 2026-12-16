//==============================================================================
// Module  : atim_timebase
// Project : SPARK-X1000 Mini SoC (IP #13: ATIM — Advanced-Control Timer)
// Desc    : 16-Bit Prescaler + 16-Bit Edge/Center-Aligned Counter + 8-Bit RCR
//           - Supports Edge Up/Down (CMS=00) & Center-Aligned Triangle (CMS!=00)
//           - 0-Cycle Transparent ARR when ARPE=0; UEV Shadow Load when ARPE=1
//           - Repetition Counter (RCR), One-Pulse Mode (OPM) & UDIS/URS Filter
//==============================================================================
`timescale 1ns/1ps

module atim_timebase (
    input  wire        pclk,
    input  wire        preset_n,

    // Control & Preload Inputs from atim_apb_if
    input  wire        cen_i,
    input  wire        udis_i,
    input  wire        urs_i,
    input  wire        opm_i,
    input  wire        dir_i,
    input  wire [1:0]  cms_i,
    input  wire        arpe_i,
    input  wire        ug_pulse_i,

    input  wire        cnt_wr_en_i,
    input  wire [15:0] cnt_wr_data_i,
    input  wire [15:0] cnt_wr_mask_i,

    input  wire [15:0] psc_reg_i,
    input  wire [15:0] arr_reg_i,
    input  wire [7:0]  rcr_reg_i,

    // Outputs to atim_cc_unit, atim_dtg_break & atim_apb_if
    output reg  [15:0] cnt_o,
    output wire        dir_cur_o,
    output wire        psc_tick_o,
    output wire        uev_hw_o,
    output wire        uev_sw_o,
    output wire        uev_any_o,
    output wire        uev_irq_dma_o,
    output wire        opm_stop_o
);

    //--------------------------------------------------------------------------
    // 1. Active Shadow Registers (0-Cycle Transparent ARR when ARPE==0)
    //--------------------------------------------------------------------------
    reg  [15:0] psc_cnt;
    reg  [15:0] psc_shadow;
    reg  [15:0] arr_shadow_reg;
    reg  [7:0]  rep_cnt;
    reg         cms_dir_reg; // 0 = Up, 1 = Down in Center-Aligned mode

    wire [15:0] arr_eff;
    wire        is_center;

    assign is_center     = (cms_i != 2'b00);
    assign arr_eff       = arpe_i ? arr_shadow_reg : arr_reg_i;
    assign dir_cur_o     = is_center ? cms_dir_reg : dir_i;

    //--------------------------------------------------------------------------
    // 2. Prescaler Tick, Overflow / Turnaround & Repetition Counter Logic
    //--------------------------------------------------------------------------
    wire        edge_wrap;
    wire        center_peak;
    wire        center_bot;
    wire        raw_ovf;
    wire [15:0] cnt_sw_next;

    assign psc_tick_o    = cen_i && (psc_cnt >= psc_shadow);

    assign edge_wrap     = (!is_center) && psc_tick_o &&
                           (dir_i ? (cnt_o == 16'd0) : (cnt_o >= arr_eff));
    assign center_peak   = is_center && psc_tick_o && (!cms_dir_reg) && (cnt_o >= arr_eff);
    assign center_bot    = is_center && psc_tick_o &&   cms_dir_reg  && (cnt_o == 16'd0);

    assign raw_ovf       = edge_wrap || center_peak || center_bot;

    // Hardware Update Event occurs only when Repetition Counter reaches 0
    assign uev_hw_o      = raw_ovf && (rep_cnt == 8'd0) && (!udis_i);
    assign uev_sw_o      = ug_pulse_i && (!udis_i);
    assign uev_any_o     = uev_hw_o || uev_sw_o;

    // URS=1 suppresses UIF & UP_DMA on software UG (unless simultaneous HW UEV)
    assign uev_irq_dma_o = uev_hw_o || (uev_sw_o && (!urs_i));
    assign opm_stop_o    = opm_i && uev_hw_o;

    assign cnt_sw_next   = (cnt_o & (~cnt_wr_mask_i)) | (cnt_wr_data_i & cnt_wr_mask_i);

    //--------------------------------------------------------------------------
    // 3. Prescaler Counter, ARR Shadow & Repetition Counter Sequential Logic
    //--------------------------------------------------------------------------
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            psc_cnt        <= 16'd0;
            psc_shadow     <= 16'd0;
            arr_shadow_reg <= 16'hFFFF;
            rep_cnt        <= 8'd0;
        end else begin
            // Prescaler shadow loads strictly on UEV (HW or SW)
            if (uev_any_o) begin
                psc_shadow <= psc_reg_i;
            end

            if (uev_sw_o || psc_tick_o) begin
                psc_cnt <= 16'd0;
            end else if (cen_i) begin
                psc_cnt <= psc_cnt + 16'd1;
            end

            // ARR shadow tracks arr_reg_i when ARPE=0 to prevent stale jump on ARPE 0->1
            if ((!arpe_i) || uev_any_o) begin
                arr_shadow_reg <= arr_reg_i;
            end

            // 8-Bit Repetition Counter
            if (uev_sw_o) begin
                rep_cnt <= rcr_reg_i;
            end else if (raw_ovf) begin
                if (rep_cnt == 8'd0) begin
                    rep_cnt <= rcr_reg_i;
                end else begin
                    rep_cnt <= rep_cnt - 8'd1;
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // 4. 16-Bit Up / Down / Center-Aligned Counter
    //    Priority: SW Write CNT > uev_sw (UG) > Normal Step / Wrap / Turnaround
    //--------------------------------------------------------------------------
    wire [15:0] reload_val_wrap;
    assign reload_val_wrap = uev_hw_o ? arr_reg_i : arr_eff;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            cnt_o       <= 16'd0;
            cms_dir_reg <= 1'b0;
        end else begin
            // Keep cms_dir_reg cleanly initialized when in Edge-Aligned mode
            if (!is_center) begin
                cms_dir_reg <= 1'b0;
            end else if (uev_sw_o) begin
                cms_dir_reg <= 1'b0;
            end else if (center_peak) begin
                cms_dir_reg <= 1'b1;
            end else if (center_bot) begin
                cms_dir_reg <= 1'b0;
            end

            if (cnt_wr_en_i) begin
                cnt_o <= cnt_sw_next;
            end else if (uev_sw_o) begin
                cnt_o <= ((!is_center) && dir_i) ? arr_reg_i : 16'd0;
            end else if (psc_tick_o) begin
                if (!is_center) begin
                    // Edge-Aligned Up / Down
                    if (edge_wrap) begin
                        cnt_o <= dir_i ? reload_val_wrap : 16'd0;
                    end else if (dir_i) begin
                        cnt_o <= cnt_o - 16'd1;
                    end else begin
                        cnt_o <= cnt_o + 16'd1;
                    end
                end else begin
                    // Center-Aligned Triangle: 0 -> ARR -> 0 (Period = 2 * ARR)
                    if (center_peak) begin
                        cnt_o <= (arr_eff != 16'd0) ? (arr_eff - 16'd1) : 16'd0;
                    end else if (center_bot) begin
                        cnt_o <= (reload_val_wrap != 16'd0) ? 16'd1 : 16'd0;
                    end else if (cms_dir_reg) begin
                        cnt_o <= cnt_o - 16'd1;
                    end else begin
                        cnt_o <= cnt_o + 16'd1;
                    end
                end
            end
        end
    end

endmodule
