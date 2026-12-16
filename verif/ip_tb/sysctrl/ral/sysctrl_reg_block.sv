//==============================================================================
// File    : sysctrl_reg_block.sv
// Project : SPARK-X1000 Mini SoC
// Desc    : Complete UVM 1.2 RAL Model for SYSCTRL (14 Registers, 0x000-0x034)
//           Supports HARD (POR) vs SOFT (hreset_n) reset domains & ST submap
//==============================================================================

// Custom callback for REG_LOCK magic-key decode behavior
class sysctrl_reg_lock_cbs extends uvm_reg_cbs;
    `uvm_object_utils(sysctrl_reg_lock_cbs)

    function new(string name = "sysctrl_reg_lock_cbs");
        super.new(name);
    endfunction

    virtual function void post_predict(
        input uvm_reg_field  fld,
        input uvm_reg_data_t previous,
        inout uvm_reg_data_t value,
        input uvm_predict_e  kind,
        input uvm_path_e     path,
        input uvm_reg_map    map
    );
        if (kind == UVM_PREDICT_WRITE) begin
            // Only 0x5A5A_A5A5 unlocks (0); any other write locks (1)
            value = (value == 32'h5A5A_A5A5) ? 32'h0 : 32'h1;
        end
    endfunction
endclass : sysctrl_reg_lock_cbs

//------------------------------------------------------------------------------
// 0x000 : CHIP_ID (RO, 0x5350_1000)
//------------------------------------------------------------------------------
class sysctrl_reg_chip_id extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_chip_id)
    uvm_reg_field chip_id;

    function new(string name = "CHIP_ID");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        chip_id = uvm_reg_field::type_id::create("chip_id");
        chip_id.configure(this, 32, 0, "RO", 0, 32'h5350_1000, 1, 0, 1);
        chip_id.set_reset(32'h5350_1000, "SOFT");
    endfunction
endclass

//------------------------------------------------------------------------------
// 0x004 : REG_LOCK (RW key-decoded, reset = 1)
//------------------------------------------------------------------------------
class sysctrl_reg_lock extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_lock)
    rand uvm_reg_field lock_val;

    function new(string name = "REG_LOCK");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        sysctrl_reg_lock_cbs cbs;
        lock_val = uvm_reg_field::type_id::create("lock_val");
        lock_val.configure(this, 32, 0, "RW", 0, 32'h0000_0001, 1, 1, 1);
        lock_val.set_reset(32'h0000_0001, "SOFT");

        cbs = sysctrl_reg_lock_cbs::type_id::create("reg_lock_cbs");
        uvm_reg_field_cb::add(lock_val, cbs);
    endfunction
endclass

//------------------------------------------------------------------------------
// 0x008 : CLK_EN (RW, Protected, reset = 0x0D97)
//------------------------------------------------------------------------------
class sysctrl_reg_clk_en extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_clk_en)
    rand uvm_reg_field clk_en;

    function new(string name = "CLK_EN");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        clk_en = uvm_reg_field::type_id::create("clk_en");
        clk_en.configure(this, 12, 0, "RW", 0, 12'hD97, 1, 1, 1);
        clk_en.set_reset(12'hD97, "SOFT");
    endfunction
endclass

//------------------------------------------------------------------------------
// 0x00C : CLK_STATUS (RO, Volatile, reset = 0x0D97)
//------------------------------------------------------------------------------
class sysctrl_reg_clk_status extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_clk_status)
    uvm_reg_field clk_status;

    function new(string name = "CLK_STATUS");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        clk_status = uvm_reg_field::type_id::create("clk_status");
        clk_status.configure(this, 12, 0, "RO", 1, 12'hD97, 1, 0, 1);
        clk_status.set_reset(12'hD97, "SOFT");
    endfunction
endclass

//------------------------------------------------------------------------------
// 0x010 : SW_PERIPH_RST (RW, Protected, reset = 0x000)
//------------------------------------------------------------------------------
class sysctrl_reg_sw_periph_rst extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_sw_periph_rst)
    rand uvm_reg_field sw_rst;

    function new(string name = "SW_PERIPH_RST");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        sw_rst = uvm_reg_field::type_id::create("sw_rst");
        sw_rst.configure(this, 12, 0, "RW", 0, 12'h000, 1, 1, 1);
        sw_rst.set_reset(12'h000, "SOFT");
    endfunction
endclass

//------------------------------------------------------------------------------
// 0x014 : SW_SYS_RST (WO, Protected, magic key 0xDEAD_BEEF)
//------------------------------------------------------------------------------
class sysctrl_reg_sw_sys_rst extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_sw_sys_rst)
    rand uvm_reg_field key;

    function new(string name = "SW_SYS_RST");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        key = uvm_reg_field::type_id::create("key");
        key.configure(this, 32, 0, "WO", 0, 32'h0, 1, 1, 1);
        key.set_reset(32'h0, "SOFT");
    endfunction
endclass

//------------------------------------------------------------------------------
// 0x018 : RST_CAUSE (W1C, Sticky POR-only reset = 3'b001)
//------------------------------------------------------------------------------
class sysctrl_reg_rst_cause extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_rst_cause)
    rand uvm_reg_field por_flag;
    rand uvm_reg_field iwdg_flag;
    rand uvm_reg_field sw_flag;

    function new(string name = "RST_CAUSE");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        // NOTE: Only HARD reset configured -> survives reg_model.reset("SOFT")!
        por_flag  = uvm_reg_field::type_id::create("por_flag");
        iwdg_flag = uvm_reg_field::type_id::create("iwdg_flag");
        sw_flag   = uvm_reg_field::type_id::create("sw_flag");

        por_flag.configure(this,  1, 0, "W1C", 1, 1'b1, 1, 1, 0);
        iwdg_flag.configure(this, 1, 1, "W1C", 1, 1'b0, 1, 1, 0);
        sw_flag.configure(this,   1, 2, "W1C", 1, 1'b0, 1, 1, 0);
    endfunction
endclass

//------------------------------------------------------------------------------
// 0x01C : BOOT_REMAP (RW, Protected, reset = 0)
//------------------------------------------------------------------------------
class sysctrl_reg_boot_remap extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_boot_remap)
    rand uvm_reg_field remap;

    function new(string name = "BOOT_REMAP");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        remap = uvm_reg_field::type_id::create("remap");
        remap.configure(this, 1, 0, "RW", 0, 1'b0, 1, 1, 1);
        remap.set_reset(1'b0, "SOFT");
    endfunction
endclass

//------------------------------------------------------------------------------
// 0x020 : ARB_CFG (RW, Protected, reset = 2'b00)
//------------------------------------------------------------------------------
class sysctrl_reg_arb_cfg extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_arb_cfg)
    rand uvm_reg_field arb_mode;

    function new(string name = "ARB_CFG");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        arb_mode = uvm_reg_field::type_id::create("arb_mode");
        arb_mode.configure(this, 2, 0, "RW", 0, 2'b00, 1, 1, 1);
        arb_mode.set_reset(2'b00, "SOFT");
    endfunction
endclass

//------------------------------------------------------------------------------
// 0x024 : CLK_MON_CTRL (RW, reset = 0x0FA0_0000)
//------------------------------------------------------------------------------
class sysctrl_reg_clk_mon_ctrl extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_clk_mon_ctrl)
    rand uvm_reg_field mon_en;
    rand uvm_reg_field timeout_thresh;

    function new(string name = "CLK_MON_CTRL");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        mon_en         = uvm_reg_field::type_id::create("mon_en");
        timeout_thresh = uvm_reg_field::type_id::create("timeout_thresh");

        mon_en.configure(this,         1,  0,  "RW", 0, 1'b0,    1, 1, 0);
        timeout_thresh.configure(this, 16, 16, "RW", 0, 16'h0FA0, 1, 1, 0);

        mon_en.set_reset(1'b0, "SOFT");
        timeout_thresh.set_reset(16'h0FA0, "SOFT");
    endfunction
endclass

//------------------------------------------------------------------------------
// 0x028 : IRQ_EN (RW, reset = 2'b00)
//------------------------------------------------------------------------------
class sysctrl_reg_irq_en extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_irq_en)
    rand uvm_reg_field lsi_fail_en;
    rand uvm_reg_field lock_viol_en;

    function new(string name = "IRQ_EN");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        lsi_fail_en  = uvm_reg_field::type_id::create("lsi_fail_en");
        lock_viol_en = uvm_reg_field::type_id::create("lock_viol_en");

        lsi_fail_en.configure(this,  1, 0, "RW", 0, 1'b0, 1, 1, 0);
        lock_viol_en.configure(this, 1, 1, "RW", 0, 1'b0, 1, 1, 0);

        lsi_fail_en.set_reset(1'b0, "SOFT");
        lock_viol_en.set_reset(1'b0, "SOFT");
    endfunction
endclass

//------------------------------------------------------------------------------
// 0x02C : IRQ_STATUS (W1C, Volatile, reset = 2'b00)
//------------------------------------------------------------------------------
class sysctrl_reg_irq_status extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_irq_status)
    rand uvm_reg_field lsi_fail;
    rand uvm_reg_field lock_viol;

    function new(string name = "IRQ_STATUS");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        lsi_fail  = uvm_reg_field::type_id::create("lsi_fail");
        lock_viol = uvm_reg_field::type_id::create("lock_viol");

        lsi_fail.configure(this,  1, 0, "W1C", 1, 1'b0, 1, 1, 0);
        lock_viol.configure(this, 1, 1, "W1C", 1, 1'b0, 1, 1, 0);

        lsi_fail.set_reset(1'b0, "SOFT");
        lock_viol.set_reset(1'b0, "SOFT");
    endfunction
endclass

//------------------------------------------------------------------------------
// 0x030 : SCRATCH0 (RW, hreset_n domain, reset = 0)
//------------------------------------------------------------------------------
class sysctrl_reg_scratch0 extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_scratch0)
    rand uvm_reg_field data;

    function new(string name = "SCRATCH0");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        data = uvm_reg_field::type_id::create("data");
        data.configure(this, 32, 0, "RW", 0, 32'h0, 1, 1, 1);
        data.set_reset(32'h0, "SOFT");
    endfunction
endclass

//------------------------------------------------------------------------------
// 0x034 : SCRATCH1 (RW, Sticky POR-only domain, reset = 0)
//------------------------------------------------------------------------------
class sysctrl_reg_scratch1 extends uvm_reg;
    `uvm_object_utils(sysctrl_reg_scratch1)
    rand uvm_reg_field data;

    function new(string name = "SCRATCH1");
        super.new(name, 32, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        // NOTE: Only HARD reset configured -> survives reg_model.reset("SOFT")!
        data = uvm_reg_field::type_id::create("data");
        data.configure(this, 32, 0, "RW", 0, 32'h0, 1, 1, 1);
    endfunction
endclass

//==============================================================================
// Top Register Block : sysctrl_reg_block (Reusable in soc_reg_block @ 0x4002_0000)
//==============================================================================
class sysctrl_reg_block extends uvm_reg_block;
    `uvm_object_utils(sysctrl_reg_block)

    sysctrl_reg_chip_id       CHIP_ID;
    rand sysctrl_reg_lock          REG_LOCK;
    rand sysctrl_reg_clk_en        CLK_EN;
    sysctrl_reg_clk_status    CLK_STATUS;
    rand sysctrl_reg_sw_periph_rst SW_PERIPH_RST;
    rand sysctrl_reg_sw_sys_rst    SW_SYS_RST;
    rand sysctrl_reg_rst_cause     RST_CAUSE;
    rand sysctrl_reg_boot_remap    BOOT_REMAP;
    rand sysctrl_reg_arb_cfg       ARB_CFG;
    rand sysctrl_reg_clk_mon_ctrl  CLK_MON_CTRL;
    rand sysctrl_reg_irq_en        IRQ_EN;
    rand sysctrl_reg_irq_status    IRQ_STATUS;
    rand sysctrl_reg_scratch0      SCRATCH0;
    rand sysctrl_reg_scratch1      SCRATCH1;

    uvm_reg_map ahb_map;

    function new(string name = "sysctrl_reg_block");
        super.new(name, UVM_NO_COVERAGE);
    endfunction

    virtual function void build();
        // Create & configure all 14 registers
        CHIP_ID       = sysctrl_reg_chip_id::type_id::create("CHIP_ID");
        REG_LOCK      = sysctrl_reg_lock::type_id::create("REG_LOCK");
        CLK_EN        = sysctrl_reg_clk_en::type_id::create("CLK_EN");
        CLK_STATUS    = sysctrl_reg_clk_status::type_id::create("CLK_STATUS");
        SW_PERIPH_RST = sysctrl_reg_sw_periph_rst::type_id::create("SW_PERIPH_RST");
        SW_SYS_RST    = sysctrl_reg_sw_sys_rst::type_id::create("SW_SYS_RST");
        RST_CAUSE     = sysctrl_reg_rst_cause::type_id::create("RST_CAUSE");
        BOOT_REMAP    = sysctrl_reg_boot_remap::type_id::create("BOOT_REMAP");
        ARB_CFG       = sysctrl_reg_arb_cfg::type_id::create("ARB_CFG");
        CLK_MON_CTRL  = sysctrl_reg_clk_mon_ctrl::type_id::create("CLK_MON_CTRL");
        IRQ_EN        = sysctrl_reg_irq_en::type_id::create("IRQ_EN");
        IRQ_STATUS    = sysctrl_reg_irq_status::type_id::create("IRQ_STATUS");
        SCRATCH0      = sysctrl_reg_scratch0::type_id::create("SCRATCH0");
        SCRATCH1      = sysctrl_reg_scratch1::type_id::create("SCRATCH1");

        CHIP_ID.configure(this);       CHIP_ID.build();
        REG_LOCK.configure(this);      REG_LOCK.build();
        CLK_EN.configure(this);        CLK_EN.build();
        CLK_STATUS.configure(this);    CLK_STATUS.build();
        SW_PERIPH_RST.configure(this); SW_PERIPH_RST.build();
        SW_SYS_RST.configure(this);    SW_SYS_RST.build();
        RST_CAUSE.configure(this);     RST_CAUSE.build();
        BOOT_REMAP.configure(this);    BOOT_REMAP.build();
        ARB_CFG.configure(this);       ARB_CFG.build();
        CLK_MON_CTRL.configure(this);  CLK_MON_CTRL.build();
        IRQ_EN.configure(this);        IRQ_EN.build();
        IRQ_STATUS.configure(this);    IRQ_STATUS.build();
        SCRATCH0.configure(this);      SCRATCH0.build();
        SCRATCH1.configure(this);      SCRATCH1.build();

        // Create 32-bit Little-Endian AHB Register Map (offset 0x0000 for UT/Submap)
        ahb_map = create_map("ahb_map", 32'h0000_0000, 4, UVM_LITTLE_ENDIAN, 1);

        ahb_map.add_reg(CHIP_ID,       32'h000, "RO");
        ahb_map.add_reg(REG_LOCK,      32'h004, "RW");
        ahb_map.add_reg(CLK_EN,        32'h008, "RW");
        ahb_map.add_reg(CLK_STATUS,    32'h00C, "RO");
        ahb_map.add_reg(SW_PERIPH_RST, 32'h010, "RW");
        ahb_map.add_reg(SW_SYS_RST,    32'h014, "WO");
        ahb_map.add_reg(RST_CAUSE,     32'h018, "RW");
        ahb_map.add_reg(BOOT_REMAP,    32'h01C, "RW");
        ahb_map.add_reg(ARB_CFG,       32'h020, "RW");
        ahb_map.add_reg(CLK_MON_CTRL,  32'h024, "RW");
        ahb_map.add_reg(IRQ_EN,        32'h028, "RW");
        ahb_map.add_reg(IRQ_STATUS,    32'h02C, "RW");
        ahb_map.add_reg(SCRATCH0,      32'h030, "RW");
        ahb_map.add_reg(SCRATCH1,      32'h034, "RW");

        // Exclude side-effect / key-decoded regs from blind built-in bit-bash
        uvm_resource_db#(bit)::set({"REG::", REG_LOCK.get_full_name()},      "NO_REG_BIT_BASH_TEST", 1, this);
        uvm_resource_db#(bit)::set({"REG::", SW_PERIPH_RST.get_full_name()}, "NO_REG_BIT_BASH_TEST", 1, this);
        uvm_resource_db#(bit)::set({"REG::", SW_SYS_RST.get_full_name()},    "NO_REG_BIT_BASH_TEST", 1, this);
        uvm_resource_db#(bit)::set({"REG::", RST_CAUSE.get_full_name()},     "NO_REG_BIT_BASH_TEST", 1, this);
        uvm_resource_db#(bit)::set({"REG::", IRQ_STATUS.get_full_name()},    "NO_REG_BIT_BASH_TEST", 1, this);

        lock_model();
    endfunction

endclass : sysctrl_reg_block
