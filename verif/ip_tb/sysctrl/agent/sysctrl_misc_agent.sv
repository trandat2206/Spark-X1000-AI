//------------------------------------------------------------------------------
// Misc Agent (UVM_ACTIVE in UT / UVM_PASSIVE in ST)
//------------------------------------------------------------------------------
class sysctrl_misc_agent extends uvm_agent;
    `uvm_component_utils(sysctrl_misc_agent)

    sysctrl_misc_config                   cfg;
    sysctrl_misc_sequencer                sqr;
    sysctrl_misc_driver                   drv;
    sysctrl_misc_monitor                  mon;
    uvm_analysis_port #(sysctrl_misc_item) ap;

    function new(string name = "sysctrl_misc_agent", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db#(sysctrl_misc_config)::get(this, "", "cfg", cfg))
            `uvm_fatal("NO_CFG", "sysctrl_misc_config not set")

        uvm_config_db#(sysctrl_misc_config)::set(this, "mon", "cfg", cfg);
        mon = sysctrl_misc_monitor::type_id::create("mon", this);

        if (cfg.is_active == UVM_ACTIVE) begin
            uvm_config_db#(sysctrl_misc_config)::set(this, "drv", "cfg", cfg);
            sqr = sysctrl_misc_sequencer::type_id::create("sqr", this);
            drv = sysctrl_misc_driver::type_id::create("drv", this);
        end
    endfunction

    function void connect_phase(uvm_phase phase);
        super.connect_phase(phase);
        ap = mon.ap;
        if (cfg.is_active == UVM_ACTIVE)
            drv.seq_item_port.connect(sqr.seq_item_export);
    endfunction
endclass : sysctrl_misc_agent
