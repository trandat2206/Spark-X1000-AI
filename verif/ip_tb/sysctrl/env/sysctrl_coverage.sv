//==============================================================================
// Class   : sysctrl_coverage
// Project : SPARK-X1000 Mini SoC (100% Reused in UT & SoC ST)
// Desc    : Functional Coverage Collector (COV_001 .. COV_008)
//==============================================================================
`uvm_analysis_imp_decl(_ahb)
`uvm_analysis_imp_decl(_misc)

class sysctrl_coverage extends uvm_component;

    `uvm_component_utils(sysctrl_coverage)

    uvm_analysis_imp_ahb  #(ahb_seq_item,      sysctrl_coverage) ahb_imp;
    uvm_analysis_imp_misc #(sysctrl_misc_item, sysctrl_coverage) misc_imp;

    virtual sysctrl_misc_if misc_vif; // Passive probe for div_cnt_obs

    // Track shadow state for crosses
    bit        shadow_locked    = 1'b1;
    bit [11:0] shadow_clk_en    = 12'hD97;
    bit [11:0] shadow_prst      = 12'h000;
    bit        shadow_mon_en    = 1'b0;
    bit [15:0] shadow_mon_thr   = 16'h0FA0;
    bit [1:0]  shadow_irq_en    = 2'b00;
    bit [2:0]  shadow_rst_cause = 3'b001;

    //--------------------------------------------------------------------------
    // COV_001, COV_002, COV_003: AHB CSR, Error Types, Lock x Protected Reg
    //--------------------------------------------------------------------------
    covergroup cg_ahb_csr with function sample(
        bit [11:0] offset, bit write, ahb_size_e size, bit resp, bit locked
    );
        option.per_instance = 1;

        cp_offset: coverpoint offset iff (!resp) {
            bins CHIP_ID       = {12'h000};
            bins REG_LOCK      = {12'h004};
            bins CLK_EN        = {12'h008};
            bins CLK_STATUS    = {12'h00C};
            bins SW_PERIPH_RST = {12'h010};
            bins SW_SYS_RST    = {12'h014};
            bins RST_CAUSE     = {12'h018};
            bins BOOT_REMAP    = {12'h01C};
            bins ARB_CFG       = {12'h020};
            bins CLK_MON_CTRL  = {12'h024};
            bins IRQ_EN        = {12'h028};
            bins IRQ_STATUS    = {12'h02C};
            bins SCRATCH0      = {12'h030};
            bins SCRATCH1      = {12'h034};
        }
        cp_rw: coverpoint write iff (!resp) {
            bins RD = {0};
            bins WR = {1};
        }
        // COV_001: 14 CSRs x {RD, WR}
        cx_reg_access: cross cp_offset, cp_rw;

        // COV_002: All Illegal AHB Access Causes
        cp_err_hsize: coverpoint size iff (resp && size != AHB_SIZE_32) {
            bins byte_8b  = {AHB_SIZE_8};
            bins half_16b = {AHB_SIZE_16};
            bins wide_64b = {AHB_SIZE_64};
        }
        cp_err_unaligned: coverpoint offset[1:0] iff (resp && size == AHB_SIZE_32 && offset[1:0] != 2'b00) {
            bins off_1 = {2'b01};
            bins off_2 = {2'b10};
            bins off_3 = {2'b11};
        }
        cp_err_oor: coverpoint offset iff (resp && size == AHB_SIZE_32 && offset[1:0] == 2'b00 && offset > 12'h034) {
            bins oor_near = {[12'h038:12'h0FC]};
            bins oor_far  = {[12'h100:12'hFFC]};
        }

        // COV_003: Lock State x 5 Protected Registers on Write
        cp_prot_reg: coverpoint offset iff (!resp && write &&
                     (offset inside {12'h008, 12'h010, 12'h014, 12'h01C, 12'h020})) {
            bins CLK_EN        = {12'h008};
            bins SW_PERIPH_RST = {12'h010};
            bins SW_SYS_RST    = {12'h014};
            bins BOOT_REMAP    = {12'h01C};
            bins ARB_CFG       = {12'h020};
        }
        cp_lock_state: coverpoint locked {
            bins UNLOCKED = {0};
            bins LOCKED   = {1};
        }
        cx_lock_x_prot: cross cp_lock_state, cp_prot_reg;
    endgroup

    //--------------------------------------------------------------------------
    // COV_004: Clock Gating Domain x Direction (ON/OFF) x 4 Phases (div_cnt)
    //--------------------------------------------------------------------------
    covergroup cg_clk_gate with function sample(int domain_id, bit gate_on, bit [1:0] div_cnt);
        option.per_instance = 1;
        cp_domain: coverpoint domain_id {
            bins AHB  = {0};
            bins APB1 = {1};
            bins APB2 = {2};
        }
        cp_dir: coverpoint gate_on {
            bins GATE_OFF = {0};
            bins GATE_ON  = {1};
        }
        cp_phase: coverpoint div_cnt {
            bins ph0 = {2'd0};
            bins ph1 = {2'd1};
            bins ph2 = {2'd2};
            bins ph3 = {2'd3};
        }
        cx_clken_x_phase: cross cp_domain, cp_dir, cp_phase;
    endgroup

    //--------------------------------------------------------------------------
    // COV_005 & COV_006: Reset Sources & All 12 Peripheral Resets
    //--------------------------------------------------------------------------
    covergroup cg_reset with function sample(int rst_type, int periph_idx, bit prst_while_gated);
        option.per_instance = 1;
        cp_rst_src: coverpoint rst_type iff (rst_type >= 0) {
            bins por_rst    = {0};
            bins sw_sys_rst = {1};
            bins iwdg_rst   = {2};
            bins multi_bit  = {3};
            bins w1c_clr    = {4};
        }
        cp_periph_rst_12: coverpoint periph_idx iff (periph_idx >= 0) {
            bins ch[] = {[0:11]};
        }
        cp_prst_gated: coverpoint prst_while_gated iff (periph_idx >= 0) {
            bins while_clk_on  = {0};
            bins while_clk_off = {1};
        }
    endgroup

    //--------------------------------------------------------------------------
    // COV_007 & COV_008: Clock Monitor Events & System Config (Remap x Arb)
    //--------------------------------------------------------------------------
    covergroup cg_clk_mon with function sample(int mon_evt);
        option.per_instance = 1;
        cp_mon_events: coverpoint mon_evt {
            bins thresh_zero   = {0};
            bins irq_asserted  = {1};
            bins irq_masked    = {2};
            bins irq_w1c_clr   = {3};
            bins disable_mon   = {4};
        }
    endgroup

    covergroup cg_sys_cfg with function sample(bit remap, bit [1:0] arb);
        option.per_instance = 1;
        cp_remap: coverpoint remap { bins flash = {0}; bins sram = {1}; }
        cp_arb:   coverpoint arb   { bins cpu_hi = {2'b00}; bins dma_hi = {2'b01}; bins rr = {2'b10}; bins resv = {2'b11}; }
        cx_remap_arb: cross cp_remap, cp_arb;
    endgroup

    //--------------------------------------------------------------------------
    // Constructor & Build
    //--------------------------------------------------------------------------
    function new(string name = "sysctrl_coverage", uvm_component parent = null);
        super.new(name, parent);
        ahb_imp     = new("ahb_imp",  this);
        misc_imp    = new("misc_imp", this);
        cg_ahb_csr  = new();
        cg_clk_gate = new();
        cg_reset    = new();
        cg_clk_mon  = new();
        cg_sys_cfg  = new();
    endfunction

    function void build_phase(uvm_phase phase);
        sysctrl_misc_config mcfg;
        super.build_phase(phase);
        if (uvm_config_db#(sysctrl_misc_config)::get(this, "", "misc_cfg", mcfg))
            misc_vif = mcfg.vif;
    endfunction

    //--------------------------------------------------------------------------
    // Analysis Imp Callbacks (0-time sampling)
    //--------------------------------------------------------------------------
    function void write_ahb(ahb_seq_item tr);
        bit [11:0] offset  = tr.addr[11:0];
        bit [1:0]  cur_div = (misc_vif != null) ? misc_vif.div_cnt_obs : 2'd0;

        cg_ahb_csr.sample(offset, tr.write, tr.size, tr.resp, shadow_locked);

        if (!tr.resp && tr.write) begin
            case (offset)
                12'h004: shadow_locked = (tr.wdata == 32'h5A5A_A5A5) ? 1'b0 : 1'b1;

                12'h008: if (!shadow_locked) begin
                    bit [11:0] diff = tr.wdata[11:0] ^ shadow_clk_en;
                    for (int i = 0; i < 12; i++) begin
                        if (diff[i]) begin
                            int dom = (i < 4) ? 0 : ((i < 7) ? 1 : 2);
                            cg_clk_gate.sample(dom, tr.wdata[i], cur_div);
                        end
                    end
                    shadow_clk_en = tr.wdata[11:0];
                end

                12'h010: if (!shadow_locked) begin
                    bit [11:0] newly_asserted = tr.wdata[11:0] & (~shadow_prst);
                    for (int i = 0; i < 12; i++) begin
                        if (newly_asserted[i])
                            cg_reset.sample(-1, i, ~shadow_clk_en[i]);
                    end
                    shadow_prst = tr.wdata[11:0];
                end

                12'h014: if (!shadow_locked && tr.wdata == 32'hDEAD_BEEF) begin
                    shadow_rst_cause[2] = 1'b1;
                    cg_reset.sample(1, -1, 1'b0);
                    if ($countones(shadow_rst_cause) >= 2) cg_reset.sample(3, -1, 1'b0);
                end

                12'h018: if (tr.wdata[2:0] != 3'b0) begin
                    shadow_rst_cause &= ~tr.wdata[2:0];
                    cg_reset.sample(4, -1, 1'b0);
                end

                12'h024: begin
                    if (tr.wdata[0] && tr.wdata[31:16] == 16'd0) cg_clk_mon.sample(0);
                    if (shadow_mon_en && !tr.wdata[0])           cg_clk_mon.sample(4);
                    shadow_mon_en  = tr.wdata[0];
                    shadow_mon_thr = tr.wdata[31:16];
                end

                12'h028: begin
                    if (shadow_irq_en != 2'b0 && tr.wdata[1:0] == 2'b0) cg_clk_mon.sample(2);
                    shadow_irq_en = tr.wdata[1:0];
                end

                12'h02C: if (tr.wdata[1:0] != 2'b0) cg_clk_mon.sample(3);

                default: ;
            endcase
        end
    endfunction

    function void write_misc(sysctrl_misc_item ev);
        case (ev.evt)
            MISC_EVT_POR_ASSERT: begin
                shadow_locked    = 1'b1;
                shadow_clk_en    = 12'hD97;
                shadow_prst      = 12'h000;
                shadow_rst_cause = 3'b001;
                cg_reset.sample(0, -1, 1'b0);
            end
            MISC_EVT_IWDG_REQ_RISE: begin
                shadow_rst_cause[1] = 1'b1;
                cg_reset.sample(2, -1, 1'b0);
                if ($countones(shadow_rst_cause) >= 2) cg_reset.sample(3, -1, 1'b0);
            end
            MISC_EVT_HRESET_ASSERT: begin
                if (ev.por_rst_n) begin
                    shadow_locked = 1'b1;
                    shadow_clk_en = 12'hD97;
                    shadow_prst   = 12'h000;
                end
            end
            MISC_EVT_SYS_CFG_CHG: begin
                if (ev.hreset_n) cg_sys_cfg.sample(ev.boot_remap, ev.arb_mode);
            end
            MISC_EVT_IRQ_CHG: begin
                if (ev.hreset_n && ev.sysctrl_irq) cg_clk_mon.sample(1);
            end
            default: ;
        endcase
    endfunction

    function void report_phase(uvm_phase phase);
        super.report_phase(phase);
        `uvm_info("COV_SUMMARY", $sformatf({
            "\n=========================================================\n",
            " SYSCTRL FUNCTIONAL COVERAGE REPORT\n",
            "   cg_ahb_csr  : %6.2f%%\n",
            "   cg_clk_gate : %6.2f%%\n",
            "   cg_reset    : %6.2f%%\n",
            "   cg_clk_mon  : %6.2f%%\n",
            "   cg_sys_cfg  : %6.2f%%\n",
            "========================================================="},
            cg_ahb_csr.get_inst_coverage(),
            cg_clk_gate.get_inst_coverage(),
            cg_reset.get_inst_coverage(),
            cg_clk_mon.get_inst_coverage(),
            cg_sys_cfg.get_inst_coverage()), UVM_LOW)
    endfunction

endclass : sysctrl_coverage
