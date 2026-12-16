//==============================================================================
// Module  : intc_ahb_if
// Project : SPARK-X1000 Mini SoC (IP #6: INTC)
// Desc    : AMBA 3 AHB-Lite Slave S3 (0-WS, 2-Cycle Error on Illegal Access)
//           + 14-Register INTC CSR Bank (Base: 0x4002_1000, Offsets 0x000..0x034)
//==============================================================================
`timescale 1ns/1ps

module intc_ahb_if (
    input  wire        hclk,
    input  wire        hreset_n,

    // AMBA 3 AHB-Lite Slave Interface (Slave S3)
    input  wire        hsel,
    input  wire        hready_in,
    input  wire [11:0] haddr,
    input  wire [1:0]  htrans,
    input  wire        hwrite,
    input  wire [2:0]  hsize,
    input  wire [31:0] hwdata,
    output reg  [31:0] hrdata,
    output wire        hreadyout,
    output wire        hresp,

    // Control Outputs to intc_trigger & intc_prio_arb
    output reg         global_en_o,
    output reg         nest_en_o,
    output reg         auto_clr_edge_o,
    output reg  [2:0]  sw_thresh_o,
    output reg  [31:0] ier_o,
    output reg  [31:0] trig_mode_o,
    output reg  [31:0] sw_force_o,
    output wire [63:0] prio_packed_o,

    // Strobes to intc_trigger & intc_prio_arb
    output wire        pend_w1c_en_o,
    output wire [31:0] pend_w1c_mask_o,
    output wire        claim_fire_o,
    output wire        comp_fire_o,
    output wire [4:0]  comp_id_o,

    // Status Inputs from intc_trigger & intc_prio_arb
    input  wire [31:0] eff_pend_i,
    input  wire [31:0] active_mask_i,
    input  wire        win_valid_i,
    input  wire [4:0]  win_id_i,
    input  wire [1:0]  win_prio_i,
    input  wire [2:0]  eff_thresh_i,
    input  wire [2:0]  nest_depth_i,
    input  wire        nest_err_pulse_i
);

    //--------------------------------------------------------------------------
    // Constants & CSR Offsets
    //--------------------------------------------------------------------------
    localparam [1:0]  HTRANS_NONSEQ     = 2'b10;
    localparam [1:0]  HTRANS_SEQ        = 2'b11;
    localparam [2:0]  HSIZE_WORD        = 3'b010;

    localparam [11:0] OFF_INTC_CTRL      = 12'h000;
    localparam [11:0] OFF_INTC_THRESH    = 12'h004;
    localparam [11:0] OFF_INTC_IER       = 12'h008;
    localparam [11:0] OFF_INTC_ISER      = 12'h00C;
    localparam [11:0] OFF_INTC_ICER      = 12'h010;
    localparam [11:0] OFF_INTC_TRIG_MODE = 12'h014;
    localparam [11:0] OFF_INTC_PEND      = 12'h018;
    localparam [11:0] OFF_INTC_SW_FORCE  = 12'h01C;
    localparam [11:0] OFF_INTC_ACTIVE    = 12'h020;
    localparam [11:0] OFF_INTC_STATUS    = 12'h024;
    localparam [11:0] OFF_INTC_CLAIM     = 12'h028;
    localparam [11:0] OFF_INTC_COMPLETE  = 12'h02C;
    localparam [11:0] OFF_INTC_PRIO0     = 12'h030;
    localparam [11:0] OFF_INTC_PRIO1     = 12'h034;

    localparam [1:0]  ST_OKAY            = 2'b00;
    localparam [1:0]  ST_ERR_C1          = 2'b01;
    localparam [1:0]  ST_ERR_C2          = 2'b10;

    //--------------------------------------------------------------------------
    // 1. AHB-Lite Address-Phase Capture & 2-Cycle Error FSM
    //--------------------------------------------------------------------------
    reg [1:0]  err_state;
    reg        dp_valid;
    reg        dp_write;
    reg [11:0] dp_addr;

    reg [31:0] prio0_reg;
    reg [31:0] prio1_reg;
    reg        nest_err_flag;

    wire       ahb_req;
    wire       req_illegal;

    assign ahb_req     = hsel && hready_in &&
                         ((htrans == HTRANS_NONSEQ) || (htrans == HTRANS_SEQ));
    assign req_illegal = (hsize != HSIZE_WORD) || (haddr[1:0] != 2'b00) ||
                         (haddr > OFF_INTC_PRIO1);

    assign hreadyout     = (err_state != ST_ERR_C1);
    assign hresp         = (err_state == ST_ERR_C1) || (err_state == ST_ERR_C2);
    assign prio_packed_o = {prio1_reg, prio0_reg};

    //--------------------------------------------------------------------------
    // 2. Data-Phase Action Strobes (Qualified with hready_in for AMBA safety)
    //--------------------------------------------------------------------------
    wire csr_wr_fire;
    wire csr_rd_fire;
    wire claim_valid;

    assign csr_wr_fire     = dp_valid && dp_write  && hready_in && hreadyout;
    assign csr_rd_fire     = dp_valid && (!dp_write) && hready_in && hreadyout;
    assign claim_valid     = global_en_o && win_valid_i;

    assign pend_w1c_en_o   = csr_wr_fire && (dp_addr == OFF_INTC_PEND);
    assign pend_w1c_mask_o = hwdata;

    assign claim_fire_o    = csr_rd_fire && (dp_addr == OFF_INTC_CLAIM) && claim_valid;
    assign comp_fire_o     = csr_wr_fire && (dp_addr == OFF_INTC_COMPLETE);
    assign comp_id_o       = hwdata[4:0];

    //--------------------------------------------------------------------------
    // 3. Combinational CSR Read Multiplexer
    //--------------------------------------------------------------------------
    always @(*) begin
        hrdata = 32'h0000_0000;
        if (dp_valid && (!dp_write)) begin
            case (dp_addr)
                OFF_INTC_CTRL:      hrdata = {29'd0, auto_clr_edge_o, nest_en_o, global_en_o};
                OFF_INTC_THRESH:    hrdata = {29'd0, sw_thresh_o};
                OFF_INTC_IER,
                OFF_INTC_ISER,
                OFF_INTC_ICER:      hrdata = ier_o;
                OFF_INTC_TRIG_MODE: hrdata = trig_mode_o;
                OFF_INTC_PEND:      hrdata = eff_pend_i;
                OFF_INTC_SW_FORCE:  hrdata = sw_force_o;
                OFF_INTC_ACTIVE:    hrdata = active_mask_i;
                OFF_INTC_STATUS:    hrdata = {11'd0, nest_err_flag, 1'b0, nest_depth_i,
                                              1'b0, eff_thresh_i, 2'd0, win_prio_i,
                                              2'd0, win_valid_i, win_id_i};
                OFF_INTC_CLAIM:     hrdata = claim_valid ? {1'b1, 26'd0, win_id_i} : 32'h0000_0000;
                OFF_INTC_COMPLETE:  hrdata = 32'h0000_0000; // WO reads 0
                OFF_INTC_PRIO0:     hrdata = prio0_reg;
                OFF_INTC_PRIO1:     hrdata = prio1_reg;
                default:            hrdata = 32'h0000_0000;
            endcase
        end
    end

    //--------------------------------------------------------------------------
    // 4. Sequential AHB Pipeline & CSR Register Updates
    //--------------------------------------------------------------------------
    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            err_state       <= ST_OKAY;
            dp_valid        <= 1'b0;
            dp_write        <= 1'b0;
            dp_addr         <= 12'h000;

            global_en_o     <= 1'b0; // Reset=0 for safe boot initialization
            nest_en_o       <= 1'b1;
            auto_clr_edge_o <= 1'b1;
            sw_thresh_o     <= 3'd0;
            ier_o           <= 32'h0000_0000;
            trig_mode_o     <= 32'h0000_0000;
            sw_force_o      <= 32'h0000_0000;
            prio0_reg       <= 32'h0000_0000;
            prio1_reg       <= 32'h0000_0000;
            nest_err_flag   <= 1'b0;
        end else begin
            // 4A. AHB Error FSM & Address-Phase Latch
            if (err_state == ST_ERR_C1) begin
                err_state <= ST_ERR_C2;
                dp_valid  <= 1'b0;
            end else if (hready_in) begin
                if (ahb_req) begin
                    if (req_illegal) begin
                        err_state <= ST_ERR_C1;
                        dp_valid  <= 1'b0;
                    end else begin
                        err_state <= ST_OKAY;
                        dp_valid  <= 1'b1;
                        dp_write  <= hwrite;
                        dp_addr   <= haddr;
                    end
                end else begin
                    err_state <= ST_OKAY;
                    dp_valid  <= 1'b0;
                end
            end

            // 4B. CSR Writes (Executed Before HW Set so HW Set > SW W1C)
            if (csr_wr_fire) begin
                case (dp_addr)
                    OFF_INTC_CTRL: begin
                        global_en_o     <= hwdata[0];
                        nest_en_o       <= hwdata[1];
                        auto_clr_edge_o <= hwdata[2];
                    end
                    OFF_INTC_THRESH:    sw_thresh_o <= hwdata[2:0];
                    OFF_INTC_IER:       ier_o       <= hwdata;
                    OFF_INTC_ISER:      ier_o       <= ier_o | hwdata;
                    OFF_INTC_ICER:      ier_o       <= ier_o & (~hwdata);
                    OFF_INTC_TRIG_MODE: trig_mode_o <= hwdata;
                    OFF_INTC_SW_FORCE:  sw_force_o  <= hwdata;
                    OFF_INTC_STATUS: begin
                        if (hwdata[20]) nest_err_flag <= 1'b0; // W1C NEST_ERR
                    end
                    OFF_INTC_PRIO0:     prio0_reg   <= hwdata;
                    OFF_INTC_PRIO1:     prio1_reg   <= hwdata;
                    default: ; // RO / WO / Trigger-handled regs
                endcase
            end

            // 4C. Sticky NEST_ERR Set (HW Set > SW W1C)
            if (nest_err_pulse_i) begin
                nest_err_flag <= 1'b1;
            end
        end
    end

endmodule
