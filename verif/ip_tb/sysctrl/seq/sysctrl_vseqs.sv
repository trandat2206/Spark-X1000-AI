//==============================================================================
// File    : sysctrl_vseqs.sv
// Project : SPARK-X1000 Mini SoC
// Desc    : Base Virtual Sequence + Helper Tasks + Random Stress VSeq
//==============================================================================
class sysctrl_base_vseq extends uvm_sequence;
    `uvm_object_utils(sysctrl_base_vseq)
    `uvm_declare_p_sequencer(sysctrl_vseqr)

    function new(string name = "sysctrl_base_vseq");
        super.new(name);
    endfunction

    //--------------------------------------------------------------------------
    // Helper 1: Trigger Power-On Reset Pulse
    //--------------------------------------------------------------------------
    task do_por_reset(int unsigned dur_ns = 60, int unsigned delay_ns = 0);
        sysctrl_misc_item req = sysctrl_misc_item::type_id::create("por_cmd");
        start_item(req, -1, p_sequencer.misc_sqr);
        assert(req.randomize() with {
            cmd             == MISC_CMD_POR_PULSE;
            por_duration_ns == dur_ns;
            async_delay_ns  == delay_ns;
        });
        finish_item(req);
    endtask

    //--------------------------------------------------------------------------
    // Helper 2: Trigger Async IWDG Reset Request from 32 kHz Domain
    //--------------------------------------------------------------------------
    task do_iwdg_reset(int unsigned delay_ns = 3);
        sysctrl_misc_item req = sysctrl_misc_item::type_id::create("iwdg_cmd");
        start_item(req, -1, p_sequencer.misc_sqr);
        assert(req.randomize() with {
            cmd            == MISC_CMD_IWDG_RST_REQ;
            async_delay_ns == delay_ns;
        });
        finish_item(req);
    endtask

    //--------------------------------------------------------------------------
    // Helper 3: Control LSI 32 kHz Generator (0=RUN, 1=STUCK_0, 2=STUCK_1)
    //--------------------------------------------------------------------------
    task do_lsi_ctrl(bit [1:0] mode, int unsigned half_per_ps = 156_250);
        sysctrl_misc_item req = sysctrl_misc_item::type_id::create("lsi_cmd");
        start_item(req, -1, p_sequencer.misc_sqr);
        assert(req.randomize() with {
            cmd             == MISC_CMD_LSI_CTRL;
            lsi_mode        == mode;
            lsi_half_per_ps == half_per_ps;
        });
        finish_item(req);
    endtask

    //--------------------------------------------------------------------------
    // Helper 4: Wait for hreset_n + preset2_n to Assert & Release
    //--------------------------------------------------------------------------
    task wait_hreset_cycle();
        sysctrl_misc_item req = sysctrl_misc_item::type_id::create("wait_rst");
        start_item(req, -1, p_sequencer.misc_sqr);
        assert(req.randomize() with { cmd == MISC_CMD_WAIT_HRESET; });
        finish_item(req);
    endtask

    //--------------------------------------------------------------------------
    // Helper 5: RAL Unlock / Lock & Software System Reset
    //--------------------------------------------------------------------------
    task ral_unlock();
        uvm_status_e st;
        p_sequencer.reg_model.REG_LOCK.write(st, 32'h5A5A_A5A5);
    endtask

    task ral_lock(bit [31:0] non_key = 32'h0000_0000);
        uvm_status_e st;
        p_sequencer.reg_model.REG_LOCK.write(st, non_key);
    endtask

    task do_sw_sys_reset();
        uvm_status_e st;
        ral_unlock();
        fork
            p_sequencer.reg_model.SW_SYS_RST.write(st, 32'hDEAD_BEEF);
            wait_hreset_cycle();
        join
    endtask

    //--------------------------------------------------------------------------
    // Helper 6: Raw AHB Transaction (for Error, Pipeline B2B, BUSY/Stall)
    //--------------------------------------------------------------------------
    task ahb_raw_access(
        input  bit [31:0]  addr_i,
        input  bit         wr_i,
        input  bit [31:0]  wdata_i,
        output bit [31:0]  rdata_o,
        output bit         resp_o,
        input  ahb_size_e  size_i       = AHB_SIZE_32,
        input  bit         pipelined_i  = 1'b0,
        input  int         busy_i       = 0,
        input  int         stall_i      = 0,
        input  bit         abort_err_i  = 1'b1
    );
        ahb_seq_item req = ahb_seq_item::type_id::create("raw_ahb");
        start_item(req, -1, p_sequencer.ahb_sqr);
        assert(req.randomize() with {
            addr         == addr_i;
            write        == wr_i;
            wdata        == wdata_i;
            size         == size_i;
            trans        == AHB_NONSEQ;
            is_pipelined == pipelined_i;
            busy_cycles  == busy_i;
            stall_cycles == stall_i;
            abort_on_err == abort_err_i;
        });
        finish_item(req);
        rdata_o = req.rdata;
        resp_o  = req.resp;
    endtask

endclass : sysctrl_base_vseq

//==============================================================================
// Constrained Random Stress Virtual Sequence (TC_SYS_026)
//==============================================================================
class sysctrl_random_stress_vseq extends sysctrl_base_vseq;
    `uvm_object_utils(sysctrl_random_stress_vseq)

    int unsigned num_ops = 500;

    function new(string name = "sysctrl_random_stress_vseq");
        super.new(name);
    endfunction

    task body();
        uvm_status_e   st;
        uvm_reg_data_t rd;
        bit [31:0]     raw_rd;
        bit            raw_resp;

        do_por_reset(60);

        for (int i = 0; i < num_ops; i++) begin
            int op;
            void'(std::randomize(op) with {
                op dist {
                    0 := 15, // Unlock / Lock toggle
                    1 := 20, // Random valid CSR read/write (safe regs)
                    2 := 15, // Random CLK_EN gating
                    3 := 10, // Random periph soft reset
                    4 := 10, // Random illegal AHB error access
                    5 := 10, // Random BOOT_REMAP / ARB_CFG
                    6 := 10, // LSI clock stop/resume + W1C IRQ
                    7 := 5,  // SW System Reset
                    8 := 3,  // IWDG Async Reset
                    9 := 2   // Mid-run POR Reset
                };
            });

            case (op)
                0: begin
                    if ($urandom_range(0,1)) ral_unlock();
                    else                     ral_lock($urandom());
                end
                1: begin
                    bit [31:0] val = $urandom();
                    p_sequencer.reg_model.SCRATCH0.write(st, val);
                    p_sequencer.reg_model.SCRATCH1.write(st, ~val);
                    p_sequencer.reg_model.SCRATCH0.read(st, rd);
                    p_sequencer.reg_model.SCRATCH1.read(st, rd);
                    p_sequencer.reg_model.CHIP_ID.read(st, rd);
                    p_sequencer.reg_model.CLK_STATUS.read(st, rd);
                end
                2: begin
                    p_sequencer.reg_model.CLK_EN.write(st, $urandom_range(0, 12'hFFF));
                    repeat (4) @(posedge p_sequencer.misc_vif.hclk);
                end
                3: begin
                    bit [11:0] mask = 12'h1 << $urandom_range(0, 11);
                    p_sequencer.reg_model.SW_PERIPH_RST.write(st, mask);
                    repeat (3) @(posedge p_sequencer.misc_vif.hclk);
                    p_sequencer.reg_model.SW_PERIPH_RST.write(st, 12'h000);
                end
                4: begin
                    int err_kind = $urandom_range(0, 2);
                    if (err_kind == 0)
                        ahb_raw_access(32'h030, $urandom_range(0,1), $urandom(), raw_rd, raw_resp, AHB_SIZE_16);
                    else if (err_kind == 1)
                        ahb_raw_access(32'h031, $urandom_range(0,1), $urandom(), raw_rd, raw_resp, AHB_SIZE_32);
                    else
                        ahb_raw_access(32'h040, $urandom_range(0,1), $urandom(), raw_rd, raw_resp, AHB_SIZE_32);
                end
                5: begin
                    p_sequencer.reg_model.BOOT_REMAP.write(st, $urandom_range(0, 1));
                    p_sequencer.reg_model.ARB_CFG.write(st, $urandom_range(0, 3));
                end
                6: begin
                    p_sequencer.reg_model.CLK_MON_CTRL.write(st, {16'd16, 15'd0, 1'b1});
                    p_sequencer.reg_model.IRQ_EN.write(st, 32'h3);
                    do_lsi_ctrl($urandom_range(1, 2));
                    repeat (24) @(posedge p_sequencer.misc_vif.hclk);
                    do_lsi_ctrl(0);
                    p_sequencer.reg_model.IRQ_STATUS.write(st, 32'h3);
                end
                7: begin
                    do_sw_sys_reset();
                    p_sequencer.reg_model.RST_CAUSE.read(st, rd);
                    p_sequencer.reg_model.SCRATCH1.read(st, rd);
                end
                8: begin
                    do_lsi_ctrl(0);
                    do_iwdg_reset($urandom_range(0, 12));
                    p_sequencer.reg_model.RST_CAUSE.read(st, rd);
                    p_sequencer.reg_model.SCRATCH1.read(st, rd);
                end
                9: begin
                    do_por_reset($urandom_range(40, 100), $urandom_range(0, 14));
                end
            endcase
        end
    endtask

endclass : sysctrl_random_stress_vseq
