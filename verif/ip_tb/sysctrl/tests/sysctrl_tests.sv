//==============================================================================
// File    : sysctrl_tests.sv
// Project : SPARK-X1000 Mini SoC
// Desc    : sysctrl_base_test + All 26 UVM Testcases (TC_SYS_001 .. TC_SYS_026)
//           Names match 1-to-1 with spark_x1000_sysctrl_testplan_v1.1.xlsx
//==============================================================================
class sysctrl_base_test extends uvm_test;
    `uvm_component_utils(sysctrl_base_test)

    sysctrl_env     env;
    sysctrl_env_cfg cfg;

    function new(string name = "sysctrl_base_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        cfg = sysctrl_env_cfg::type_id::create("cfg");

        if (!uvm_config_db#(virtual ahb_if)::get(this, "", "ahb_vif", cfg.ahb_cfg.vif))
            `uvm_fatal("NO_VIF", "ahb_vif not found in config_db")
        if (!uvm_config_db#(virtual sysctrl_misc_if)::get(this, "", "misc_vif", cfg.misc_cfg.vif))
            `uvm_fatal("NO_VIF", "misc_vif not found in config_db")

        // UT defaults: both agents ACTIVE, full RAL + Scoreboard + Coverage
        cfg.ahb_cfg.is_active  = UVM_ACTIVE;
        cfg.misc_cfg.is_active = UVM_ACTIVE;
        cfg.has_ral            = 1'b1;
        cfg.has_scoreboard     = 1'b1;
        cfg.has_coverage       = 1'b1;

        uvm_config_db#(sysctrl_env_cfg)::set(this, "env", "cfg", cfg);
        env = sysctrl_env::type_id::create("env", this);
    endfunction

    function void end_of_elaboration_phase(uvm_phase phase);
        super.end_of_elaboration_phase(phase);
        uvm_top.print_topology();
    endfunction

    // Helper for concise single-test execution
    protected task start_base_por(output sysctrl_base_vseq vseq);
        vseq = sysctrl_base_vseq::type_id::create("vseq");
        vseq.set_sequencer(env.vseqr);
        vseq.do_por_reset(60);
    endtask
endclass : sysctrl_base_test

//------------------------------------------------------------------------------
// TC_SYS_001: Hardware Reset Values (UVM RAL Built-in)
//------------------------------------------------------------------------------
class sysctrl_reg_hw_reset_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_reg_hw_reset_test)
    function new(string name="sysctrl_reg_hw_reset_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_reg_hw_reset_seq rst_seq = uvm_reg_hw_reset_seq::type_id::create("rst_seq");
        phase.raise_objection(this);
        start_base_por(vseq);
        rst_seq.model = env.reg_model;
        rst_seq.start(env.ahb_agt.sqr);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_002: Register Bit-Bash (Unlocked)
//------------------------------------------------------------------------------
class sysctrl_reg_bit_bash_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_reg_bit_bash_test)
    function new(string name="sysctrl_reg_bit_bash_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_reg_bit_bash_seq bash_seq = uvm_reg_bit_bash_seq::type_id::create("bash_seq");
        phase.raise_objection(this);
        start_base_por(vseq);
        vseq.ral_unlock();
        bash_seq.model = env.reg_model;
        bash_seq.start(env.ahb_agt.sqr);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_003: RO / WO / W1C Access Policy
//------------------------------------------------------------------------------
class sysctrl_reg_access_policy_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_reg_access_policy_test)
    function new(string name="sysctrl_reg_access_policy_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        phase.raise_objection(this);
        start_base_por(vseq);
        // RO ignore write
        env.reg_model.CHIP_ID.write(st, 32'hFFFF_FFFF);
        env.reg_model.CHIP_ID.read(st, rd);
        env.reg_model.CLK_STATUS.write(st, 32'h0000_0000);
        env.reg_model.CLK_STATUS.read(st, rd);
        // WO reads 0
        env.reg_model.SW_SYS_RST.read(st, rd);
        // W1C: write 0 preserves POR flag, write 1 clears it
        env.reg_model.RST_CAUSE.write(st, 32'h0);
        env.reg_model.RST_CAUSE.read(st, rd);
        env.reg_model.RST_CAUSE.write(st, 32'h1);
        env.reg_model.RST_CAUSE.read(st, rd);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_004: 64 / 32 / 16 MHz Clock Ratio & Phase Enable
//------------------------------------------------------------------------------
class sysctrl_clk_div_ratio_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_clk_div_ratio_test)
    function new(string name="sysctrl_clk_div_ratio_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        phase.raise_objection(this);
        start_base_por(vseq);
        repeat (200) @(posedge cfg.misc_cfg.vif.hclk); // SVA_001..003 check every cycle
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_005: Divided Clocks Alive Across Soft / IWDG Reset
//------------------------------------------------------------------------------
class sysctrl_clk_alive_sw_rst_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_clk_alive_sw_rst_test)
    function new(string name="sysctrl_clk_alive_sw_rst_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        phase.raise_objection(this);
        start_base_por(vseq);
        vseq.do_sw_sys_reset();
        repeat (40) @(posedge cfg.misc_cfg.vif.hclk);
        vseq.do_iwdg_reset(4);
        repeat (40) @(posedge cfg.misc_cfg.vif.hclk);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_006: All 12 Gated Clock Channels On/Off & CLK_STATUS Polling
//------------------------------------------------------------------------------
class sysctrl_clk_gating_all12_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_clk_gating_all12_test)
    function new(string name="sysctrl_clk_gating_all12_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        phase.raise_objection(this);
        start_base_por(vseq);
        vseq.ral_unlock();
        env.reg_model.CLK_EN.write(st, 32'h000);
        repeat (8) @(posedge cfg.misc_cfg.vif.hclk);
        env.reg_model.CLK_STATUS.read(st, rd);
        for (int i = 0; i < 12; i++) begin
            env.reg_model.CLK_EN.write(st, (32'h1 << i));
            repeat (8) @(posedge cfg.misc_cfg.vif.hclk);
            env.reg_model.CLK_STATUS.read(st, rd);
            if (rd[11:0] !== (12'h1 << i))
                `uvm_error("CLK_STAT", $sformatf("Ch %0d expected 0x%03h got 0x%03h", i, (12'h1<<i), rd[11:0]))
            env.reg_model.CLK_EN.write(st, 32'h000);
            repeat (8) @(posedge cfg.misc_cfg.vif.hclk);
        end
        env.reg_model.CLK_EN.write(st, 32'hFFF);
        repeat (8) @(posedge cfg.misc_cfg.vif.hclk);
        env.reg_model.CLK_STATUS.read(st, rd);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_007: 4-Phase Corner (div_cnt = 0, 1, 2, 3) Clock Gating Glitch Test
//------------------------------------------------------------------------------
class sysctrl_clk_gating_4phase_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_clk_gating_4phase_test)
    function new(string name="sysctrl_clk_gating_4phase_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st;
        phase.raise_objection(this);
        start_base_por(vseq);
        vseq.ral_unlock();
        for (int ph = 0; ph < 4; ph++) begin
            // Align Data Phase of CLK_EN write to exact div_cnt == ph
            wait (cfg.misc_cfg.vif.div_cnt_obs == ph[1:0]);
            @(posedge cfg.misc_cfg.vif.hclk);
            env.reg_model.CLK_EN.write(st, 32'h000);
            repeat (12) @(posedge cfg.misc_cfg.vif.hclk);

            wait (cfg.misc_cfg.vif.div_cnt_obs == ph[1:0]);
            @(posedge cfg.misc_cfg.vif.hclk);
            env.reg_model.CLK_EN.write(st, 32'hFFF);
            repeat (12) @(posedge cfg.misc_cfg.vif.hclk);
        end
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_008: Default Clock Gating Restore After Soft Reset
//------------------------------------------------------------------------------
class sysctrl_clk_gating_rst_restore_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_clk_gating_rst_restore_test)
    function new(string name="sysctrl_clk_gating_rst_restore_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        phase.raise_objection(this);
        start_base_por(vseq);
        vseq.ral_unlock();
        env.reg_model.CLK_EN.write(st, 32'h000);
        repeat (8) @(posedge cfg.misc_cfg.vif.hclk);
        vseq.do_sw_sys_reset();
        repeat (8) @(posedge cfg.misc_cfg.vif.hclk);
        env.reg_model.CLK_EN.read(st, rd);
        env.reg_model.CLK_STATUS.read(st, rd);
        if (rd[11:0] !== 12'hD97) `uvm_error("RST_CLK", $sformatf("Expected 0x0D97 got 0x%03h", rd[11:0]))
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_009: POR Async-Assert / Sync-Deassert Across All Domains
//------------------------------------------------------------------------------
class sysctrl_por_reset_sync_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_por_reset_sync_test)
    function new(string name="sysctrl_por_reset_sync_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        phase.raise_objection(this);
        start_base_por(vseq);
        env.reg_model.SCRATCH0.write(st, 32'h1234_5678);
        env.reg_model.SCRATCH1.write(st, 32'hCAFE_BABE);
        // Trigger async POR at non-aligned delays
        for (int d = 1; d <= 13; d += 4) begin
            vseq.do_por_reset(55, d);
            env.reg_model.RST_CAUSE.read(st, rd);
            env.reg_model.SCRATCH0.read(st, rd);
            env.reg_model.SCRATCH1.read(st, rd);
        end
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_010: SW System Reset, 8-Cycle Stretch & Sticky SCRATCH1
//------------------------------------------------------------------------------
class sysctrl_sw_sys_rst_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_sw_sys_rst_test)
    function new(string name="sysctrl_sw_sys_rst_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        phase.raise_objection(this);
        start_base_por(vseq);
        env.reg_model.RST_CAUSE.write(st, 32'h1); // Clear POR flag
        env.reg_model.SCRATCH0.write(st, 32'hABCD_1234);
        env.reg_model.SCRATCH1.write(st, 32'hCAFE_5678);
        vseq.do_sw_sys_reset();
        env.reg_model.RST_CAUSE.read(st, rd);
        env.reg_model.SCRATCH0.read(st, rd);
        env.reg_model.SCRATCH1.read(st, rd);
        env.reg_model.REG_LOCK.read(st, rd);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_011: SW Reset Negative (Locked Valid Key & Unlocked Wrong Keys)
//------------------------------------------------------------------------------
class sysctrl_sw_sys_rst_neg_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_sw_sys_rst_neg_test)
    function new(string name="sysctrl_sw_sys_rst_neg_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        phase.raise_objection(this);
        start_base_por(vseq);
        env.reg_model.SCRATCH0.write(st, 32'h55AA_55AA);
        // Locked + valid key -> no reset, sets LOCK_VIOL
        env.reg_model.SW_SYS_RST.write(st, 32'hDEAD_BEEF);
        repeat (5) @(posedge cfg.misc_cfg.vif.hclk);
        env.reg_model.IRQ_STATUS.read(st, rd);
        env.reg_model.SCRATCH0.read(st, rd);
        // Unlocked + wrong keys -> no reset
        vseq.ral_unlock();
        env.reg_model.SW_SYS_RST.write(st, 32'hDEAD_BEEE);
        env.reg_model.SW_SYS_RST.write(st, 32'h0000_0000);
        env.reg_model.SW_SYS_RST.write(st, 32'hFFFF_FFFF);
        repeat (5) @(posedge cfg.misc_cfg.vif.hclk);
        env.reg_model.RST_CAUSE.read(st, rd);
        env.reg_model.SCRATCH0.read(st, rd);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_012: IWDG Async Reset CDC Across 5 Random LSI Ratios/Phases
//------------------------------------------------------------------------------
class sysctrl_iwdg_rst_cdc_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_iwdg_rst_cdc_test)
    function new(string name="sysctrl_iwdg_rst_cdc_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        int unsigned half_pers[5] = '{110_000, 156_250, 233_000, 317_500, 480_000};
        phase.raise_objection(this);
        start_base_por(vseq);
        env.reg_model.SCRATCH1.write(st, 32'h99AA_BBCC);
        for (int k = 0; k < 5; k++) begin
            env.reg_model.SCRATCH0.write(st, 32'h1122_3344 + k);
            vseq.do_lsi_ctrl(0, half_pers[k]);
            vseq.do_iwdg_reset(k * 3);
            env.reg_model.RST_CAUSE.read(st, rd);
            env.reg_model.SCRATCH0.read(st, rd);
            env.reg_model.SCRATCH1.read(st, rd);
        end
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_013: Simultaneous IWDG + SW System Reset Collision
//------------------------------------------------------------------------------
class sysctrl_rst_collision_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_rst_collision_test)
    function new(string name="sysctrl_rst_collision_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        phase.raise_objection(this);
        start_base_por(vseq);
        env.reg_model.RST_CAUSE.write(st, 32'h1);
        vseq.ral_unlock();
        fork
            env.reg_model.SW_SYS_RST.write(st, 32'hDEAD_BEEF);
            vseq.do_iwdg_reset(0);
        join
        env.reg_model.RST_CAUSE.read(st, rd);
        if (rd[2:1] !== 2'b11)
            `uvm_error("COLLISION", $sformatf("Expected both SW & IWDG flags set, got 0x%0h", rd[2:0]))
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_014: All 12 Peripheral Soft Resets
//------------------------------------------------------------------------------
class sysctrl_periph_sw_rst_all12_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_periph_sw_rst_all12_test)
    function new(string name="sysctrl_periph_sw_rst_all12_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st;
        phase.raise_objection(this);
        start_base_por(vseq);
        vseq.ral_unlock();
        for (int i = 0; i < 12; i++) begin
            env.reg_model.SW_PERIPH_RST.write(st, (32'h1 << i));
            repeat (4) @(posedge cfg.misc_cfg.vif.hclk);
            if (cfg.misc_cfg.vif.periph_rst_n[i] !== 1'b0)
                `uvm_error("PRST", $sformatf("periph_rst_n[%0d] failed to assert!", i))
            env.reg_model.SW_PERIPH_RST.write(st, 32'h000);
            repeat (12) @(posedge cfg.misc_cfg.vif.hclk);
            if (cfg.misc_cfg.vif.periph_rst_n[i] !== 1'b1)
                `uvm_error("PRST", $sformatf("periph_rst_n[%0d] failed to release!", i))
        end
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_015: Peripheral Soft Reset While IP Clock is Gated OFF
//------------------------------------------------------------------------------
class sysctrl_periph_rst_while_gated_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_periph_rst_while_gated_test)
    function new(string name="sysctrl_periph_rst_while_gated_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st;
        phase.raise_objection(this);
        start_base_por(vseq);
        vseq.ral_unlock();
        // Gate OFF SPI (bit 6) and UART (bit 11)
        env.reg_model.CLK_EN.write(st, 32'h000);
        repeat (8) @(posedge cfg.misc_cfg.vif.hclk);
        // Assert & deassert soft reset while gated OFF -> must release via ungated pclk1/2!
        env.reg_model.SW_PERIPH_RST.write(st, (32'h1 << 6) | (32'h1 << 11));
        repeat (10) @(posedge cfg.misc_cfg.vif.hclk);
        env.reg_model.SW_PERIPH_RST.write(st, 32'h000);
        repeat (16) @(posedge cfg.misc_cfg.vif.hclk);
        if (cfg.misc_cfg.vif.periph_rst_n[6] !== 1'b1 || cfg.misc_cfg.vif.periph_rst_n[11] !== 1'b1)
            `uvm_error("PRST_GATED", "periph_rst_n stuck LOW while IP clock gated OFF!")
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_016: REG_LOCK Protect All 5 Registers & LOCK_VIOL IRQ
//------------------------------------------------------------------------------
class sysctrl_reg_lock_protect_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_reg_lock_protect_test)
    function new(string name="sysctrl_reg_lock_protect_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        phase.raise_objection(this);
        start_base_por(vseq);
        env.reg_model.IRQ_EN.write(st, 32'h2); // Enable LOCK_VIOL IRQ
        // Locked writes to all 5 protected registers
        env.reg_model.CLK_EN.write(st, 32'hFFF);
        env.reg_model.SW_PERIPH_RST.write(st, 32'hFFF);
        env.reg_model.SW_SYS_RST.write(st, 32'hDEAD_BEEF);
        env.reg_model.BOOT_REMAP.write(st, 32'h1);
        env.reg_model.ARB_CFG.write(st, 32'h2);
        env.reg_model.IRQ_STATUS.read(st, rd);
        if (!cfg.misc_cfg.vif.sysctrl_irq) `uvm_error("LOCK_IRQ", "sysctrl_irq not asserted on LOCK_VIOL!")
        // Clear W1C, unlock, modify, re-lock
        env.reg_model.IRQ_STATUS.write(st, 32'h2);
        vseq.ral_unlock();
        env.reg_model.BOOT_REMAP.write(st, 32'h1);
        env.reg_model.ARB_CFG.write(st, 32'h2);
        vseq.ral_lock(32'h1234_5678);
        env.reg_model.REG_LOCK.read(st, rd);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_017: Zero-Bubble Back-to-Back Unlock -> Write -> Lock -> Blocked Write
//------------------------------------------------------------------------------
class sysctrl_lock_back2back_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_lock_back2back_test)
    function new(string name="sysctrl_lock_back2back_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        bit [31:0] rd; bit resp; uvm_status_e st; uvm_reg_data_t rdata;
        phase.raise_objection(this);
        start_base_por(vseq);
        // Zero-bubble AHB pipeline sequence (is_pipelined = 1 for first 3 items)
        vseq.ahb_raw_access(32'h004, 1'b1, 32'h5A5A_A5A5, rd, resp, AHB_SIZE_32, 1'b1); // T1: Unlock
        vseq.ahb_raw_access(32'h01C, 1'b1, 32'h0000_0001, rd, resp, AHB_SIZE_32, 1'b1); // T2: Write BOOT_REMAP=1 (MUST PASS)
        vseq.ahb_raw_access(32'h004, 1'b1, 32'h0000_0000, rd, resp, AHB_SIZE_32, 1'b1); // T3: Re-lock
        vseq.ahb_raw_access(32'h01C, 1'b1, 32'h0000_0000, rd, resp, AHB_SIZE_32, 1'b0); // T4: Write BOOT_REMAP=0 (MUST BLOCK)
        env.reg_model.BOOT_REMAP.read(st, rdata);
        env.reg_model.IRQ_STATUS.read(st, rdata);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_018: AHB 2-Cycle Error (HSIZE, Unaligned, Out-of-Range)
//------------------------------------------------------------------------------
class sysctrl_ahb_err_2cyc_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_ahb_err_2cyc_test)
    function new(string name="sysctrl_ahb_err_2cyc_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        bit [31:0] rd; bit resp;
        phase.raise_objection(this);
        start_base_por(vseq);
        // Illegal HSIZE
        vseq.ahb_raw_access(32'h030, 1'b1, 32'hAAAA_BBBB, rd, resp, AHB_SIZE_8);
        vseq.ahb_raw_access(32'h030, 1'b0, 32'h0,         rd, resp, AHB_SIZE_16);
        vseq.ahb_raw_access(32'h030, 1'b1, 32'h1234_5678, rd, resp, AHB_SIZE_64);
        // Unaligned HADDR
        vseq.ahb_raw_access(32'h031, 1'b1, 32'h1, rd, resp, AHB_SIZE_32);
        vseq.ahb_raw_access(32'h032, 1'b0, 32'h0, rd, resp, AHB_SIZE_32);
        vseq.ahb_raw_access(32'h033, 1'b1, 32'h3, rd, resp, AHB_SIZE_32);
        // Out-of-range offsets
        vseq.ahb_raw_access(32'h038, 1'b0, 32'h0, rd, resp, AHB_SIZE_32);
        vseq.ahb_raw_access(32'h100, 1'b1, 32'h5, rd, resp, AHB_SIZE_32);
        vseq.ahb_raw_access(32'hFFC, 1'b0, 32'h0, rd, resp, AHB_SIZE_32);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_019: AHB Error Recovery (IDLE Abort vs Back-to-Back Valid/Illegal)
//------------------------------------------------------------------------------
class sysctrl_ahb_err_recovery_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_ahb_err_recovery_test)
    function new(string name="sysctrl_ahb_err_recovery_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        bit [31:0] rd; bit resp;
        phase.raise_objection(this);
        start_base_por(vseq);
        // 1. Illegal followed by IDLE abort
        vseq.ahb_raw_access(32'h038, 1'b1, 32'hDEAD_0001, rd, resp, AHB_SIZE_32, 1'b0, 0, 0, 1'b1);
        // 2. Illegal pipelined directly into valid write & read (abort_on_err=0)
        vseq.ahb_raw_access(32'h038, 1'b0, 32'h0,         rd, resp, AHB_SIZE_32, 1'b1, 0, 0, 1'b0);
        vseq.ahb_raw_access(32'h030, 1'b1, 32'hABCD_EF01, rd, resp, AHB_SIZE_32, 1'b0, 0, 0, 1'b0);
        vseq.ahb_raw_access(32'h030, 1'b0, 32'h0,         rd, resp, AHB_SIZE_32, 1'b0);
        // 3. Back-to-back illegal accesses
        vseq.ahb_raw_access(32'h03C, 1'b0, 32'h0, rd, resp, AHB_SIZE_32, 1'b1, 0, 0, 1'b0);
        vseq.ahb_raw_access(32'h040, 1'b1, 32'h0, rd, resp, AHB_SIZE_32, 1'b0, 0, 0, 1'b0);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_020: AHB BUSY & External hready_in=0 Stall Handling
//------------------------------------------------------------------------------
class sysctrl_ahb_busy_hready_stall_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_ahb_busy_hready_stall_test)
    function new(string name="sysctrl_ahb_busy_hready_stall_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        bit [31:0] rd; bit resp;
        phase.raise_objection(this);
        start_base_por(vseq);
        vseq.ahb_raw_access(32'h030, 1'b1, 32'h1357_2468, rd, resp, AHB_SIZE_32, 1'b0, 3, 2);
        vseq.ahb_raw_access(32'h030, 1'b0, 32'h0,         rd, resp, AHB_SIZE_32, 1'b0, 2, 3);
        vseq.ahb_raw_access(32'h034, 1'b1, 32'h2468_1357, rd, resp, AHB_SIZE_32, 1'b0, 1, 4);
        vseq.ahb_raw_access(32'h034, 1'b0, 32'h0,         rd, resp, AHB_SIZE_32, 1'b0, 0, 2);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_021: Clock Monitor Normal LSI Operation (Zero False Alarm)
//------------------------------------------------------------------------------
class sysctrl_clk_mon_normal_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_clk_mon_normal_test)
    function new(string name="sysctrl_clk_mon_normal_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        phase.raise_objection(this);
        start_base_por(vseq);
        vseq.do_lsi_ctrl(0, 156_250); // 1 full LSI period = 20 hclk cycles
        env.reg_model.CLK_MON_CTRL.write(st, {16'd40, 15'd0, 1'b1});
        env.reg_model.IRQ_EN.write(st, 32'h1);
        repeat (400) @(posedge cfg.misc_cfg.vif.hclk); // 20 LSI periods
        env.reg_model.IRQ_STATUS.read(st, rd);
        if (rd[0] !== 1'b0 || cfg.misc_cfg.vif.sysctrl_irq !== 1'b0)
            `uvm_error("MON_FALSE", "False LSI_FAIL alarm during normal LSI clock!")
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_022: LSI Stuck-0 & Stuck-1 Fault Detection + IRQ Masking + W1C
//------------------------------------------------------------------------------
class sysctrl_clk_mon_fault_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_clk_mon_fault_test)
    function new(string name="sysctrl_clk_mon_fault_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        phase.raise_objection(this);
        start_base_por(vseq);
        env.reg_model.CLK_MON_CTRL.write(st, {16'd20, 15'd0, 1'b1});
        env.reg_model.IRQ_EN.write(st, 32'h1);
        // 1. Freeze LSI at 0
        vseq.do_lsi_ctrl(1);
        repeat (28) @(posedge cfg.misc_cfg.vif.hclk);
        if (!cfg.misc_cfg.vif.sysctrl_irq) `uvm_error("MON_S0", "IRQ failed to fire on LSI stuck-0!")
        vseq.do_lsi_ctrl(0);
        env.reg_model.IRQ_STATUS.write(st, 32'h1);
        // 2. Freeze LSI at 1 + test IRQ_EN masking
        vseq.do_lsi_ctrl(2);
        repeat (28) @(posedge cfg.misc_cfg.vif.hclk);
        if (!cfg.misc_cfg.vif.sysctrl_irq) `uvm_error("MON_S1", "IRQ failed to fire on LSI stuck-1!")
        env.reg_model.IRQ_EN.write(st, 32'h0); // Mask IRQ
        @(posedge cfg.misc_cfg.vif.hclk);
        if (cfg.misc_cfg.vif.sysctrl_irq) `uvm_error("MON_MASK", "IRQ did not drop when masked!")
        env.reg_model.IRQ_STATUS.read(st, rd);
        if (rd[0] !== 1'b1) `uvm_error("MON_MASK", "IRQ_STATUS[0] cleared prematurely on mask!")
        vseq.do_lsi_ctrl(0);
        env.reg_model.IRQ_STATUS.write(st, 32'h1);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_023: Clock Monitor Boundary Thresholds (0, 1) & Mid-Count Disable
//------------------------------------------------------------------------------
class sysctrl_clk_mon_corner_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_clk_mon_corner_test)
    function new(string name="sysctrl_clk_mon_corner_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        phase.raise_objection(this);
        start_base_por(vseq);
        vseq.do_lsi_ctrl(1);
        // Mid-count disable (THRESH=30, disable after 10 cycles) -> must NOT fault
        env.reg_model.CLK_MON_CTRL.write(st, {16'd30, 15'd0, 1'b1});
        repeat (10) @(posedge cfg.misc_cfg.vif.hclk);
        env.reg_model.CLK_MON_CTRL.write(st, {16'd30, 15'd0, 1'b0});
        env.reg_model.IRQ_STATUS.read(st, rd);
        if (rd[0] !== 1'b0) `uvm_error("MON_MID", "Fault fired despite mid-count disable!")
        // Boundary THRESH = 0 -> triggers safely without underflow
        env.reg_model.CLK_MON_CTRL.write(st, {16'd0, 15'd0, 1'b1});
        repeat (3) @(posedge cfg.misc_cfg.vif.hclk);
        env.reg_model.CLK_MON_CTRL.write(st, {16'd0, 15'd0, 1'b0}); // Disable post-fault
        env.reg_model.IRQ_STATUS.read(st, rd);
        if (rd[0] !== 1'b1) `uvm_error("MON_T0", "THRESH=0 failed to latch sticky IRQ_STATUS[0]!")
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_024: HW Set vs SW W1C Same-Cycle Race (HW Set Must Win)
//------------------------------------------------------------------------------
class sysctrl_w1c_hw_race_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_w1c_hw_race_test)
    function new(string name="sysctrl_w1c_hw_race_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        phase.raise_objection(this);
        start_base_por(vseq);
        // Freeze LSI, enable THRESH=10, and issue back-to-back W1C writes across timeout window
        vseq.do_lsi_ctrl(1);
        env.reg_model.CLK_MON_CTRL.write(st, {16'd10, 15'd0, 1'b1});
        for (int k = 0; k < 6; k++) begin
            env.reg_model.IRQ_STATUS.write(st, 32'h1);
        end
        env.reg_model.IRQ_STATUS.read(st, rd);
        vseq.do_lsi_ctrl(0);
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_025: BOOT_REMAP & ARB_CFG Full Cross Matrix
//------------------------------------------------------------------------------
class sysctrl_boot_remap_arb_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_boot_remap_arb_test)
    function new(string name="sysctrl_boot_remap_arb_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_base_vseq vseq;
        uvm_status_e st; uvm_reg_data_t rd;
        phase.raise_objection(this);
        start_base_por(vseq);
        vseq.ral_unlock();
        for (int r = 0; r < 2; r++) begin
            env.reg_model.BOOT_REMAP.write(st, r);
            for (int a = 0; a < 4; a++) begin
                env.reg_model.ARB_CFG.write(st, a);
                @(posedge cfg.misc_cfg.vif.hclk);
                env.reg_model.BOOT_REMAP.read(st, rd);
                env.reg_model.ARB_CFG.read(st, rd);
            end
        end
        phase.drop_objection(this);
    endtask
endclass

//------------------------------------------------------------------------------
// TC_SYS_026: Full Constrained Random Stress & On-the-Fly Resets
//------------------------------------------------------------------------------
class sysctrl_random_stress_test extends sysctrl_base_test;
    `uvm_component_utils(sysctrl_random_stress_test)
    function new(string name="sysctrl_random_stress_test", uvm_component parent=null);
        super.new(name, parent);
    endfunction
    task run_phase(uvm_phase phase);
        sysctrl_random_stress_vseq vseq = sysctrl_random_stress_vseq::type_id::create("stress_vseq");
        phase.raise_objection(this);
        vseq.num_ops = 500;
        vseq.start(env.vseqr);
        phase.drop_objection(this);
    endtask
endclass
