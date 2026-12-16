//==============================================================================
// Class   : sysctrl_scoreboard
// Project : SPARK-X1000 Mini SoC (100% Reused in UT & SoC ST)
// Desc    : Golden Reference Model + Comparator with HARD/SOFT Reset Sync
//==============================================================================
class sysctrl_scoreboard extends uvm_scoreboard;

    `uvm_component_utils(sysctrl_scoreboard)

    // TLM Analysis FIFOs (Green circle exports at Scoreboard boundary)
    uvm_tlm_analysis_fifo #(ahb_seq_item)      ahb_fifo;
    uvm_tlm_analysis_fifo #(sysctrl_misc_item) misc_fifo;

    // Optional RAL handle (keeps RAL mirror synced on POR / Soft Reset)
    sysctrl_reg_block reg_model;

    //--------------------------------------------------------------------------
    // Golden Reference Model State
    //--------------------------------------------------------------------------
    bit        exp_reg_lock;
    bit [11:0] exp_clk_en;
    bit [11:0] exp_sw_periph_rst;
    bit [2:0]  exp_rst_cause;      // Sticky (POR only)
    bit        exp_boot_remap;
    bit [1:0]  exp_arb_mode;
    bit        exp_clk_mon_en;
    bit [15:0] exp_clk_mon_thresh;
    bit [1:0]  exp_irq_en;
    bit [1:0]  exp_irq_status;     // [0]=LSI_FAIL (volatile HW), [1]=LOCK_VIOL (exact)
    bit [31:0] exp_scratch0;
    bit [31:0] exp_scratch1;       // Sticky (POR only)

    // Counters for final report
    int unsigned num_ahb_checked;
    int unsigned num_err_checked;
    int unsigned num_misc_checked;
    int unsigned num_mismatches;

    function new(string name = "sysctrl_scoreboard", uvm_component parent = null);
        super.new(name, parent);
        ahb_fifo  = new("ahb_fifo",  this);
        misc_fifo = new("misc_fifo", this);
    endfunction

    //--------------------------------------------------------------------------
    // Reset Model Helpers (Idempotent)
    //--------------------------------------------------------------------------
    function void reset_hard();
        exp_reg_lock       = 1'b1;
        exp_clk_en         = 12'hD97;
        exp_sw_periph_rst  = 12'h000;
        exp_rst_cause      = 3'b001; // POR_FLAG set
        exp_boot_remap     = 1'b0;
        exp_arb_mode       = 2'b00;
        exp_clk_mon_en     = 1'b0;
        exp_clk_mon_thresh = 16'h0FA0;
        exp_irq_en         = 2'b00;
        exp_irq_status     = 2'b00;
        exp_scratch0       = 32'h0;
        exp_scratch1       = 32'h0;
        if (reg_model != null) reg_model.reset("HARD");
    endfunction

    function void reset_soft();
        exp_reg_lock       = 1'b1;
        exp_clk_en         = 12'hD97;
        exp_sw_periph_rst  = 12'h000;
        // exp_rst_cause & exp_scratch1 are STICKY -> NOT cleared here!
        exp_boot_remap     = 1'b0;
        exp_arb_mode       = 2'b00;
        exp_clk_mon_en     = 1'b0;
        exp_clk_mon_thresh = 16'h0FA0;
        exp_irq_en         = 2'b00;
        exp_irq_status     = 2'b00;
        exp_scratch0       = 32'h0;
        if (reg_model != null) begin
            reg_model.reset("SOFT");
            void'(reg_model.RST_CAUSE.predict(exp_rst_cause));
        end
    endfunction

    //--------------------------------------------------------------------------
    // Run Phase: Dual-FIFO Processing Threads
    //--------------------------------------------------------------------------
    task run_phase(uvm_phase phase);
        reset_hard();
        fork
            process_ahb_thread();
            process_misc_thread();
        join
    endtask

    //--------------------------------------------------------------------------
    // Thread 1: AHB Transaction Golden Predictor & Checker
    //--------------------------------------------------------------------------
    protected task process_ahb_thread();
        ahb_seq_item tr;
        forever begin
            ahb_fifo.get(tr);
            check_ahb_transaction(tr);
        end
    endtask

    protected function void check_ahb_transaction(ahb_seq_item tr);
        bit [11:0] offset     = tr.addr[11:0];
        bit        is_illegal = (tr.size != AHB_SIZE_32) || (offset[1:0] != 2'b00) || (offset > 12'h034);

        if (is_illegal) begin
            num_err_checked++;
            if (tr.resp !== 1'b1 || tr.err_cycles !== 2) begin
                num_mismatches++;
                `uvm_error("SCB_AHB_ERR", $sformatf(
                    "Illegal AHB transfer expected 2-cycle ERROR, got resp=%0b err_cycles=%0d (%s)",
                    tr.resp, tr.err_cycles, tr.convert2string()))
            end
            return;
        end

        // Legal access must return OKAY
        num_ahb_checked++;
        if (tr.resp !== 1'b0) begin
            num_mismatches++;
            `uvm_error("SCB_UNEXP_ERR", $sformatf("Legal AHB transfer returned ERROR: %s", tr.convert2string()))
            return;
        end

        if (tr.write) begin
            predict_write(offset, tr.wdata);
        end else begin
            check_read(offset, tr.rdata);
        end
    endfunction

    protected function void predict_write(bit [11:0] offset, bit [31:0] wdata);
        case (offset)
            12'h004: exp_reg_lock = (wdata == 32'h5A5A_A5A5) ? 1'b0 : 1'b1;

            12'h008: if (!exp_reg_lock) exp_clk_en = wdata[11:0];
                     else               exp_irq_status[1] = 1'b1;

            12'h010: if (!exp_reg_lock) exp_sw_periph_rst = wdata[11:0];
                     else               exp_irq_status[1] = 1'b1;

            12'h014: begin
                if (exp_reg_lock) begin
                    exp_irq_status[1] = 1'b1;
                end else if (wdata == 32'hDEAD_BEEF) begin
                    exp_rst_cause[2] = 1'b1;
                    reset_soft();
                end
            end

            12'h018: exp_rst_cause &= ~wdata[2:0]; // W1C

            12'h01C: if (!exp_reg_lock) exp_boot_remap = wdata[0];
                     else               exp_irq_status[1] = 1'b1;

            12'h020: if (!exp_reg_lock) exp_arb_mode = wdata[1:0];
                     else               exp_irq_status[1] = 1'b1;

            12'h024: begin
                exp_clk_mon_en     = wdata[0];
                exp_clk_mon_thresh = wdata[31:16];
            end

            12'h028: exp_irq_en = wdata[1:0];

            12'h02C: exp_irq_status &= ~wdata[1:0]; // W1C

            12'h030: exp_scratch0 = wdata;
            12'h034: exp_scratch1 = wdata;
            default: ; // RO regs (0x000, 0x00C) silently ignore writes
        endcase
    endfunction

    protected function void check_read(bit [11:0] offset, bit [31:0] actual);
        bit [31:0] expected;
        bit        exact_cmp = 1'b1;

        case (offset)
            12'h000: expected = 32'h5350_1000;
            12'h004: expected = {31'd0, exp_reg_lock};
            12'h008: expected = {20'd0, exp_clk_en};
            12'h00C: begin
                // Volatile: check reserved bits [31:12] == 0 and AHB bits [3:0] match directly
                exact_cmp = 1'b0;
                if (actual[31:12] !== 20'd0 || actual[3:0] !== exp_clk_en[3:0]) begin
                    num_mismatches++;
                    `uvm_error("SCB_RD_MIS", $sformatf(
                        "CLK_STATUS mismatch: act=0x%08h exp_ahb[3:0]=0x%01h", actual, exp_clk_en[3:0]))
                end
            end
            12'h010: expected = {20'd0, exp_sw_periph_rst};
            12'h014: expected = 32'h0000_0000; // WO reads 0
            12'h018: expected = {29'd0, exp_rst_cause};
            12'h01C: expected = {31'd0, exp_boot_remap};
            12'h020: expected = {30'd0, exp_arb_mode};
            12'h024: expected = {exp_clk_mon_thresh, 15'd0, exp_clk_mon_en};
            12'h028: expected = {30'd0, exp_irq_en};
            12'h02C: begin
                // bit[1] (LOCK_VIOL) is deterministic; bit[0] (LSI_FAIL) is async HW-set
                exact_cmp = 1'b0;
                if (actual[31:2] !== 30'd0 || actual[1] !== exp_irq_status[1]) begin
                    num_mismatches++;
                    `uvm_error("SCB_RD_MIS", $sformatf(
                        "IRQ_STATUS mismatch: act=0x%08h exp_lock_viol=%0b", actual, exp_irq_status[1]))
                end
                exp_irq_status[0] = actual[0]; // Sync volatile LSI_FAIL bit into ref model
            end
            12'h030: expected = exp_scratch0;
            12'h034: expected = exp_scratch1;
            default: expected = 32'h0;
        endcase

        if (exact_cmp && actual !== expected) begin
            num_mismatches++;
            `uvm_error("SCB_RD_MIS", $sformatf(
                "CSR Read mismatch @0x%03h: expected=0x%08h actual=0x%08h", offset, expected, actual))
        end
    endfunction

    //--------------------------------------------------------------------------
    // Thread 2: Sideband Event Processor (Reset, Config Pins, IRQ)
    //--------------------------------------------------------------------------
    protected task process_misc_thread();
        sysctrl_misc_item ev;
        forever begin
            misc_fifo.get(ev);
            num_misc_checked++;

            case (ev.evt)
                MISC_EVT_POR_ASSERT: begin
                    reset_hard();
                end

                MISC_EVT_IWDG_REQ_RISE: begin
                    exp_rst_cause[1] = 1'b1;
                    if (reg_model != null) void'(reg_model.RST_CAUSE.predict(exp_rst_cause));
                end

                MISC_EVT_HRESET_ASSERT: begin
                    if (ev.por_rst_n === 1'b1) begin
                        reset_soft();
                    end
                end

                MISC_EVT_HRESET_DEASSERT: begin
                    if (ev.por_rst_n === 1'b1 && ev.hreset_low_cycles < 8) begin
                        num_mismatches++;
                        `uvm_error("SCB_RST_LEN", $sformatf(
                            "Soft/IWDG hreset_n low only %0d hclk cycles (< 8)!", ev.hreset_low_cycles))
                    end
                end

                MISC_EVT_SYS_CFG_CHG: begin
                    if (ev.hreset_n === 1'b1) begin
                        if (ev.boot_remap !== exp_boot_remap || ev.arb_mode !== exp_arb_mode) begin
                            num_mismatches++;
                            `uvm_error("SCB_CFG_PIN", $sformatf(
                                "Config pin mismatch: act(remap=%0b,arb=%02b) exp(remap=%0b,arb=%02b)",
                                ev.boot_remap, ev.arb_mode, exp_boot_remap, exp_arb_mode))
                        end
                    end
                end

                default: ;
            endcase
        end
    endtask

   function void report_phase(uvm_phase phase);
        super.report_phase(phase);
        `uvm_info("SCB_SUMMARY", $sformatf({
            "\n=========================================================\n",
            " SYSCTRL SCOREBOARD SUMMARY\n",
            "   Legal AHB Checked  : %0d\n",
            "   AHB Error Checked  : %0d\n",
            "   Misc Events Checked: %0d\n",
            "   Total Mismatches   : %0d\n",
            "========================================================="},
            num_ahb_checked, num_err_checked, num_misc_checked, num_mismatches), UVM_LOW)
    endfunction 
endclass : sysctrl_scoreboard
