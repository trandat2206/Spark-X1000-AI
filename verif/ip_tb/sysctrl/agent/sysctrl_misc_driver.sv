//------------------------------------------------------------------------------
// Misc Driver (Built ONLY in UT Active Mode)
//------------------------------------------------------------------------------
class sysctrl_misc_driver extends uvm_driver #(sysctrl_misc_item);
    `uvm_component_utils(sysctrl_misc_driver)

    virtual sysctrl_misc_if vif;
    sysctrl_misc_config     cfg;

    function new(string name = "sysctrl_misc_driver", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db#(sysctrl_misc_config)::get(this, "", "cfg", cfg))
            `uvm_fatal("NO_CFG", "sysctrl_misc_config not found")
        vif = cfg.vif;
    endfunction

    task run_phase(uvm_phase phase);
        sysctrl_misc_item req;

        // Safe initial power-on state
        vif.ut_mode      = 1'b1;
        vif.por_rst_n    = 1'b0;
        vif.iwdg_rst_req = 1'b0;
        vif.lsi_mode     = 2'd0;

        forever begin
            seq_item_port.get_next_item(req);
            case (req.cmd)
                MISC_CMD_POR_PULSE: begin
                    #(req.async_delay_ns * 1ns);
                    vif.por_rst_n    = 1'b0;
                    vif.iwdg_rst_req = 1'b0;
                    #(req.por_duration_ns * 1ns);
                    vif.por_rst_n    = 1'b1;
                    // Wait until slowest domain (preset2_n) finishes sync release
                    wait (vif.hreset_n === 1'b1 && vif.preset2_n === 1'b1);
                    @(posedge vif.hclk);
                end

                MISC_CMD_IWDG_RST_REQ: begin
                    // Drive asynchronously from lsi_clk_in domain just like real IWDG
                    @(posedge vif.lsi_clk_in);
                    #(req.async_delay_ns * 1ns);
                    vif.iwdg_rst_req = 1'b1;
                    // Real IWDG clears iwdg_rst_req asynchronously when lsi_rst_n asserts
                    fork
                        begin
                            @(negedge vif.lsi_rst_n);
                            #1ns;
                            vif.iwdg_rst_req = 1'b0;
                        end
                    join_none
                    // Wait for system reset release before finishing command
                    @(negedge vif.hreset_n);
                    wait (vif.hreset_n === 1'b1 && vif.preset2_n === 1'b1);
                    @(posedge vif.hclk);
                end

                MISC_CMD_LSI_CTRL: begin
                    vif.lsi_half_per_ns = real'(req.lsi_half_per_ps) / 1000.0;
                    vif.lsi_mode        = req.lsi_mode;
                end

                MISC_CMD_WAIT_HRESET: begin
                    if (vif.hreset_n === 1'b1) @(negedge vif.hreset_n);
                    wait (vif.hreset_n === 1'b1 && vif.preset2_n === 1'b1);
                    @(posedge vif.hclk);
                end

                default: ;
            endcase
            seq_item_port.item_done();
        end
    endtask
endclass : sysctrl_misc_driver
