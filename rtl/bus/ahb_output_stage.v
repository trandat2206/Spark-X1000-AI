//==============================================================================
// Module  : ahb_output_stage
// Project : SPARK-X1000 Mini SoC (IP #2: AHB Bus Matrix)
// Desc    : Per-Slave Output Stage (2-to-1 Arbiter + Burst/Lock Guard +
//           Wait-State Address Stability Guard + Separate Addr/WData Mux)
//==============================================================================
`timescale 1ns/1ps

module ahb_output_stage (
    input  wire        hclk,
    input  wire        hreset_n,
    input  wire [1:0]  arb_mode, // 00: M0>M1, 01: M1>M0, 10: RR, 11: M0>M1

    // Master 0 (CPU) Inputs
    input  wire        req_m0,
    input  wire [31:0] haddr_m0,
    input  wire [1:0]  htrans_m0,
    input  wire        hwrite_m0,
    input  wire [2:0]  hsize_m0,
    input  wire [2:0]  hburst_m0,
    input  wire [3:0]  hprot_m0,
    input  wire        hmastlock_m0,
    input  wire [31:0] hwdata_m0,

    // Master 1 (DMA) Inputs
    input  wire        req_m1,
    input  wire [31:0] haddr_m1,
    input  wire [1:0]  htrans_m1,
    input  wire        hwrite_m1,
    input  wire [2:0]  hsize_m1,
    input  wire [2:0]  hburst_m1,
    input  wire [3:0]  hprot_m1,
    input  wire        hmastlock_m1,
    input  wire [31:0] hwdata_m1,

    // Acceptance Feedback to M0 / M1 Decoders
    output wire        accept_m0_o,
    output wire        accept_m1_o,

    // Target Slave AHB-Lite Interface
    output wire        hsel_s,
    output wire        hready_s,
    output wire [31:0] haddr_s,
    output wire [1:0]  htrans_s,
    output wire        hwrite_s,
    output wire [2:0]  hsize_s,
    output wire [2:0]  hburst_s,
    output wire [3:0]  hprot_s,
    output wire        hmastlock_s,
    output wire [31:0] hwdata_s,
    input  wire        hreadyout_s,
    input  wire        hresp_s
);

    localparam [1:0] HTRANS_IDLE   = 2'b00;
    localparam [1:0] HTRANS_BUSY   = 2'b01;
    localparam [1:0] HTRANS_NONSEQ = 2'b10;
    localparam [1:0] HTRANS_SEQ    = 2'b11;

    localparam [2:0] HBURST_WRAP4  = 3'b010;
    localparam [2:0] HBURST_INCR4  = 3'b011;
    localparam [2:0] HBURST_WRAP8  = 3'b100;
    localparam [2:0] HBURST_INCR8  = 3'b101;
    localparam [2:0] HBURST_WRAP16 = 3'b110;
    localparam [2:0] HBURST_INCR16 = 3'b111;

    //--------------------------------------------------------------------------
    // Arbiter State: Round-Robin, Burst-Lock, HMASTLOCK, Wait-State Freeze
    //--------------------------------------------------------------------------
    reg       last_grant;      // 1 -> M0 wins first on simultaneous RR tie
    reg [3:0] burst_cnt;       // Remaining beats of active Fixed-Length Burst
    reg       burst_owner;     // 0 = M0, 1 = M1
    reg       lock_active;     // 1 = HMASTLOCK atomic lock held
    reg       lock_owner;      // 0 = M0, 1 = M1
    reg       wait_hold;       // Freezes Address Phase grant during hreadyout_s=0
    reg       wait_owner;      // 0 = M0, 1 = M1
    reg       data_master_sel; // Registered Data-Phase owner for HWDATA Mux

    wire      burst_locked;
    wire      owner_is_busy;
    reg       cur_grant;       // Combinational Address-Phase owner (0=M0, 1=M1)
    wire      active_sel;      // 1 when Slave S should be selected (hsel_s=1)
    wire      grant_valid;     // 1 when a NONSEQ/SEQ transfer is driven to S

    assign burst_locked = (burst_cnt != 4'd0);

    //--------------------------------------------------------------------------
    // 1. Combinational Arbiter (Priority: Wait-Freeze > Burst/Lock > Policy)
    //--------------------------------------------------------------------------
    always @(*) begin
        if (wait_hold) begin
            cur_grant = wait_owner;
        end else if (burst_locked) begin
            cur_grant = burst_owner;
        end else if (lock_active) begin
            cur_grant = lock_owner;
        end else if (req_m0 && req_m1) begin
            case (arb_mode)
                2'b01:   cur_grant = 1'b1;        // Fixed: M1 (DMA) > M0 (CPU)
                2'b10:   cur_grant = ~last_grant; // Round-Robin
                default: cur_grant = 1'b0;        // Fixed: M0 (CPU) > M1 (DMA)
            endcase
        end else if (req_m1) begin
            cur_grant = 1'b1;
        end else begin
            cur_grant = 1'b0;
        end
    end

    // Check if the locked burst/HMASTLOCK owner is currently inserting BUSY
    assign owner_is_busy = (burst_locked || lock_active) &&
                           ((cur_grant ? htrans_m1 : htrans_m0) == HTRANS_BUSY);

    // Valid transfer driven onto Slave S (either M0 or M1 granted & requesting)
    assign grant_valid = (cur_grant == 1'b0) ? req_m0 : req_m1;

    // Slave is selected on valid transfer OR during BUSY inside a locked burst
    assign active_sel  = grant_valid || owner_is_busy;

    // Acceptance feedback (ONLY when Slave S is ready to sample Address Phase)
    assign accept_m0_o = (cur_grant == 1'b0) && req_m0 && hreadyout_s;
    assign accept_m1_o = (cur_grant == 1'b1) && req_m1 && hreadyout_s;

    //--------------------------------------------------------------------------
    // 2. Address / Control Output Multiplexer to Slave S
    //--------------------------------------------------------------------------
    assign hsel_s      = active_sel;
    assign hready_s    = hreadyout_s; // Independent per-slave HREADY in Matrix
    assign haddr_s     = cur_grant ? haddr_m1     : haddr_m0;
    assign htrans_s    = active_sel ? (cur_grant ? htrans_m1 : htrans_m0) : HTRANS_IDLE;
    assign hwrite_s    = cur_grant ? hwrite_m1    : hwrite_m0;
    assign hsize_s     = cur_grant ? hsize_m1     : hsize_m0;
    assign hburst_s    = cur_grant ? hburst_m1    : hburst_m0;
    assign hprot_s     = cur_grant ? hprot_m1     : hprot_m0;
    assign hmastlock_s = active_sel ? (cur_grant ? hmastlock_m1 : hmastlock_m0) : 1'b0;

    //--------------------------------------------------------------------------
    // 3. Sequential State Updates (Arbiter, Burst/Lock, Wait-Freeze, HWDATA)
    //--------------------------------------------------------------------------
    reg [3:0] next_burst_load;
    always @(*) begin
        case (hburst_s)
            HBURST_WRAP4,
            HBURST_INCR4:  next_burst_load = 4'd3;
            HBURST_WRAP8,
            HBURST_INCR8:  next_burst_load = 4'd7;
            HBURST_WRAP16,
            HBURST_INCR16: next_burst_load = 4'd15;
            default:       next_burst_load = 4'd0;
        endcase
    end

    always @(posedge hclk or negedge hreset_n) begin
        if (!hreset_n) begin
            last_grant      <= 1'b1; // M0 wins first on initial RR contention
            burst_cnt       <= 4'd0;
            burst_owner     <= 1'b0;
            lock_active     <= 1'b0;
            lock_owner      <= 1'b0;
            wait_hold       <= 1'b0;
            wait_owner      <= 1'b0;
            data_master_sel <= 1'b0;
        end else begin
            // Wait-state Address Phase Stability Guard (guarantees SVA_M03)
            if (!hreadyout_s) begin
                if (grant_valid && !wait_hold) begin
                    wait_hold  <= 1'b1;
                    wait_owner <= cur_grant;
                end
            end else begin
                wait_hold <= 1'b0;

                // On Slave ERROR (HRESP=1), immediately release Burst & Lock
                if (hresp_s) begin
                    burst_cnt   <= 4'd0;
                    lock_active <= 1'b0;
                end else if (grant_valid) begin
                    // Record Data-Phase HWDATA owner & Round-Robin history
                    data_master_sel <= cur_grant;
                    last_grant      <= cur_grant;

                    // Update HMASTLOCK tracker
                    lock_active <= hmastlock_s;
                    lock_owner  <= cur_grant;

                    // Update Fixed-Length Burst beat counter
                    if (htrans_s == HTRANS_NONSEQ) begin
                        burst_cnt   <= next_burst_load;
                        burst_owner <= cur_grant;
                    end else if (htrans_s == HTRANS_SEQ) begin
                        if (burst_cnt != 4'd0) begin
                            burst_cnt <= burst_cnt - 4'd1;
                        end
                    end
                end else if (!owner_is_busy) begin
                    // Owner went IDLE or moved to another Slave -> release locks
                    burst_cnt   <= 4'd0;
                    lock_active <= 1'b0;
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // 4. Data-Phase Write Data Multiplexer (Registered Selection)
    //--------------------------------------------------------------------------
    assign hwdata_s = data_master_sel ? hwdata_m1 : hwdata_m0;

endmodule
