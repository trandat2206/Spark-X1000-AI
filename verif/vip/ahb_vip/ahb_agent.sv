//==============================================================================
// Class   : ahb_agent
// Project : SPARK-X1000 Mini SoC
// Desc    : Configurable AHB-Lite Agent (UVM_ACTIVE in UT / UVM_PASSIVE in ST)
//==============================================================================
class ahb_agent extends uvm_agent;

    `uvm_component_utils(ahb_agent)

    ahb_config                       cfg;
    ahb_sequencer                    sqr;
    ahb_driver                       drv;
    ahb_monitor                      mon;
    uvm_analysis_port #(ahb_seq_item) ap;

    function new(string name = "ahb_agent", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db#(ahb_config)::get(this, "", "cfg", cfg)) begin
            `uvm_fatal("NO_CFG", "ahb_config must be set for ahb_agent")
        end

        // Monitor is ALWAYS built (both ACTIVE & PASSIVE)
        uvm_config_db#(ahb_config)::set(this, "mon", "cfg", cfg);
        mon = ahb_monitor::type_id::create("mon", this);

        // Driver & Sequencer built ONLY when UVM_ACTIVE
        if (cfg.is_active == UVM_ACTIVE) begin
            uvm_config_db#(ahb_config)::set(this, "drv", "cfg", cfg);
            sqr = ahb_sequencer::type_id::create("sqr", this);
            drv = ahb_driver::type_id::create("drv", this);
        end
    endfunction

    function void connect_phase(uvm_phase phase);
        super.connect_phase(phase);
        ap = mon.ap; // Promote monitor analysis port to agent boundary
        if (cfg.is_active == UVM_ACTIVE) begin
            drv.seq_item_port.connect(sqr.seq_item_export);
        end
    endfunction

endclass : ahb_agent
