//==============================================================================
// Class   : ahb_monitor
// Project : SPARK-X1000 Mini SoC (UT & ST Reusable Passive Monitor)
// Desc    : Cycle-Accurate AMBA 3 AHB-Lite Bus Monitor
//==============================================================================
class ahb_monitor extends uvm_monitor;

    `uvm_component_utils(ahb_monitor)

    virtual ahb_if                  vif;
    ahb_config                      cfg;
    uvm_analysis_port #(ahb_seq_item) ap;

    function new(string name = "ahb_monitor", uvm_component parent = null);
        super.new(name, parent);
        ap = new("ap", this);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db#(ahb_config)::get(this, "", "cfg", cfg)) begin
            `uvm_fatal("NO_CFG", "ahb_config not found in config_db")
        end
        vif = cfg.vif;
    endfunction

    task run_phase(uvm_phase phase);
        ahb_seq_item active_tr = null;
        int          err_cnt   = 0;

        forever begin
            @(vif.cb_mon);

            // Reset flushes any half-completed pipelined transfer
            if (!vif.hreset_n) begin
                active_tr = null;
                err_cnt   = 0;
                continue;
            end

            // Step 1: Resolve active Data Phase
            if (active_tr != null) begin
                if (vif.cb_mon.hresp) begin
                    err_cnt++;
                end
                if (vif.cb_mon.hready_in) begin
                    active_tr.wdata      = vif.cb_mon.hwdata;
                    active_tr.rdata      = vif.cb_mon.hrdata;
                    active_tr.resp       = vif.cb_mon.hresp;
                    active_tr.err_cycles = err_cnt;

                    `uvm_info("AHB_MON", $sformatf("Observed: %s", active_tr.convert2string()), UVM_HIGH)
                    ap.write(active_tr);

                    active_tr = null;
                    err_cnt   = 0;
                end
            end

            // Step 2: Sample new Address Phase ONLY when hready_in == 1
            if (vif.cb_mon.hready_in) begin
                if (vif.cb_mon.hsel &&
                   (vif.cb_mon.htrans == AHB_NONSEQ || vif.cb_mon.htrans == AHB_SEQ)) begin
                    active_tr       = ahb_seq_item::type_id::create("mon_tr");
                    active_tr.addr  = vif.cb_mon.haddr;
                    active_tr.write = vif.cb_mon.hwrite;
                    active_tr.size  = ahb_size_e'(vif.cb_mon.hsize);
                    active_tr.trans = ahb_trans_e'(vif.cb_mon.htrans);
                    active_tr.burst = vif.cb_mon.hburst;
                    err_cnt         = 0;
                end
            end
        end
    endtask

endclass : ahb_monitor
