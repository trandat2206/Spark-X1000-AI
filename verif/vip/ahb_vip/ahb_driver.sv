//==============================================================================
// Class   : ahb_driver
// Project : SPARK-X1000 Mini SoC
// Desc    : True Pipelined AMBA 3 AHB-Lite Master Driver with On-the-Fly Reset
//==============================================================================
class ahb_driver extends uvm_driver #(ahb_seq_item);

    `uvm_component_utils(ahb_driver)

    virtual ahb_if         vif;
    ahb_config             cfg;
    mailbox #(ahb_seq_item) data_mbx;
    bit                    item_in_flight; // Prevents double/missing item_done on reset

    function new(string name = "ahb_driver", uvm_component parent = null);
        super.new(name, parent);
        data_mbx = new();
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db#(ahb_config)::get(this, "", "cfg", cfg)) begin
            `uvm_fatal("NO_CFG", "ahb_config not found in config_db")
        end
        vif = cfg.vif;
    endfunction

    task run_phase(uvm_phase phase);
        vif.drive_idle();
        item_in_flight = 1'b0;

        forever begin
            // 1. Wait until system exits reset
            if (!vif.hreset_n) begin
                vif.drive_idle();
                @(posedge vif.hreset_n);
            end
            @(vif.cb_mst);

            // 2. Run pipelined Address & Data threads until reset asserts
            fork
                addr_phase_loop();
                data_phase_loop();
                begin
                    @(negedge vif.hreset_n);
                    `uvm_info("AHB_DRV", "On-the-fly hreset_n detected -> flushing pipeline", UVM_MEDIUM)
                end
            join_any
            disable fork;

            // 3. Clean up state on reset so sequencer never deadlocks
            cleanup_on_reset();
        end
    endtask

    //--------------------------------------------------------------------------
    // Clean up mailbox and any active sequencer handshake when reset occurs
    //--------------------------------------------------------------------------
    protected task cleanup_on_reset();
        ahb_seq_item dummy;
        vif.drive_idle();
        while (data_mbx.try_get(dummy)) begin
            -> dummy.data_done_ev;
        end
        if (item_in_flight) begin
            seq_item_port.item_done();
            item_in_flight = 1'b0;
        end
    endtask

    //--------------------------------------------------------------------------
    // Thread 1: Address Phase Controller
    //--------------------------------------------------------------------------
    protected task addr_phase_loop();
        ahb_seq_item req;
        forever begin
            seq_item_port.get_next_item(req);
            item_in_flight = 1'b1;

            // Optional IDLE cycles before transfer
            repeat (req.idle_cycles) begin
                vif.cb_mst.hsel   <= 1'b0;
                vif.cb_mst.htrans <= AHB_IDLE;
                @(vif.cb_mst);
                while (!vif.cb_mst.hready_in) @(vif.cb_mst);
            end

            // Optional BUSY cycles (TC_SYS_020)
            repeat (req.busy_cycles) begin
                vif.cb_mst.hsel   <= 1'b1;
                vif.cb_mst.haddr  <= req.addr;
                vif.cb_mst.htrans <= AHB_BUSY;
                vif.cb_mst.hwrite <= req.write;
                vif.cb_mst.hsize  <= req.size;
                @(vif.cb_mst);
                while (!vif.cb_mst.hready_in) @(vif.cb_mst);
            end

            // Optional external hready_in=0 stall injection (TC_SYS_020)
            if (req.stall_cycles > 0) begin
                fork
                    begin
                        vif.cb_mst.ext_hready_stall <= 1'b1;
                        repeat (req.stall_cycles) @(vif.cb_mst);
                        vif.cb_mst.ext_hready_stall <= 1'b0;
                    end
                join_none
            end

            // Drive actual Address Phase
            vif.cb_mst.hsel   <= 1'b1;
            vif.cb_mst.haddr  <= req.addr;
            vif.cb_mst.htrans <= req.trans;
            vif.cb_mst.hwrite <= req.write;
            vif.cb_mst.hsize  <= req.size;
            vif.cb_mst.hburst <= req.burst;

            // Advance to next rising edge and wait until Slave accepts Address Phase
            @(vif.cb_mst);
            while (!vif.cb_mst.hready_in) begin
                // AMBA 3 rule: if Error Cycle 1 hits during pending Addr Phase & abort_on_err=1
                if (vif.cb_mst.hresp && req.abort_on_err) begin
                    vif.cb_mst.htrans <= AHB_IDLE;
                    vif.cb_mst.hsel   <= 1'b0;
                end
                @(vif.cb_mst);
            end

            // Hand off transaction to Data Phase thread
            data_mbx.put(req);

            if (req.is_pipelined) begin
                // Zero-bubble mode: immediately unlock sequencer for next Address Phase!
                seq_item_port.item_done();
                item_in_flight = 1'b0;
            end else begin
                // Normal/RAL mode: put bus in IDLE during Data Phase & wait for completion
                vif.cb_mst.hsel   <= 1'b0;
                vif.cb_mst.htrans <= AHB_IDLE;
                @(req.data_done_ev);
                seq_item_port.item_done();
                item_in_flight = 1'b0;
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // Thread 2: Data Phase Controller
    //--------------------------------------------------------------------------
    protected task data_phase_loop();
        ahb_seq_item tr;
        forever begin
            data_mbx.get(tr);

            // Drive write data immediately for Data Phase (Cycle T+1)
            if (tr.write) begin
                vif.cb_mst.hwdata <= tr.wdata;
            end

            // Wait for Data Phase completion (automatically spans 2 cycles on AHB ERROR)
            tr.err_cycles = 0;
            @(vif.cb_mst);
            while (!vif.cb_mst.hready_in) begin
                if (vif.cb_mst.hresp) tr.err_cycles++;
                @(vif.cb_mst);
            end
            if (vif.cb_mst.hresp) tr.err_cycles++;

            // Capture response & read data
            tr.resp  = vif.cb_mst.hresp;
            tr.rdata = vif.cb_mst.hrdata;

            `uvm_info("AHB_DRV", $sformatf("Completed: %s", tr.convert2string()), UVM_HIGH)
            -> tr.data_done_ev;
        end
    endtask

endclass : ahb_driver
