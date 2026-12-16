//------------------------------------------------------------------------------
// Misc Monitor (Always Built -> 100% Reused in UT & ST)
//------------------------------------------------------------------------------
class sysctrl_misc_monitor extends uvm_monitor;
    `uvm_component_utils(sysctrl_misc_monitor)

    virtual sysctrl_misc_if               vif;
    sysctrl_misc_config                   cfg;
    uvm_analysis_port #(sysctrl_misc_item) ap;

    function new(string name = "sysctrl_misc_monitor", uvm_component parent = null);
        super.new(name, parent);
        ap = new("ap", this);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db#(sysctrl_misc_config)::get(this, "", "cfg", cfg))
            `uvm_fatal("NO_CFG", "sysctrl_misc_config not found")
        vif = cfg.vif;
    endfunction

    protected function void send_evt(misc_evt_e e, int unsigned low_cycs = 0);
        sysctrl_misc_item item = sysctrl_misc_item::type_id::create("misc_evt");
        item.evt               = e;
        item.por_rst_n         = vif.por_rst_n;
        item.hreset_n          = vif.hreset_n;
        item.preset1_n         = vif.preset1_n;
        item.preset2_n         = vif.preset2_n;
        item.lsi_rst_n         = vif.lsi_rst_n;
        item.periph_rst_n      = vif.periph_rst_n;
        item.boot_remap        = vif.boot_remap;
        item.arb_mode          = vif.arb_mode;
        item.sysctrl_irq       = vif.sysctrl_irq;
        item.div_cnt_obs       = vif.div_cnt_obs;
        item.hreset_low_cycles = low_cycs;
        ap.write(item);
    endfunction

    task run_phase(uvm_phase phase);
        fork
            // 1. Monitor POR transitions
            forever begin
                @(vif.por_rst_n);
                if (vif.por_rst_n === 1'b0)      send_evt(MISC_EVT_POR_ASSERT);
                else if (vif.por_rst_n === 1'b1) send_evt(MISC_EVT_POR_DEASSERT);
            end

            // 2. Monitor hreset_n transitions & measure duration
            forever begin
                int unsigned cyc_cnt = 0;
                @(negedge vif.hreset_n);
                send_evt(MISC_EVT_HRESET_ASSERT);
                while (vif.hreset_n === 1'b0) begin
                    @(posedge vif.clk_64m_in);
                    if (vif.hreset_n === 1'b0) cyc_cnt++;
                end
                send_evt(MISC_EVT_HRESET_DEASSERT, cyc_cnt);
            end

            // 3. Monitor IWDG Reset Request rising edge
            forever begin
                @(posedge vif.iwdg_rst_req);
                send_evt(MISC_EVT_IWDG_REQ_RISE);
            end

            // 4. Synchronous sampling of Pin Outputs (periph_rst_n, sys_cfg, irq)
            begin
                bit [11:0] prev_prst = 12'h000;
                bit        prev_rmp  = 1'b0;
                bit [1:0]  prev_arb  = 2'b00;
                bit        prev_irq  = 1'b0;

                forever begin
                    @(posedge vif.clk_64m_in);
                    #1ps; // Sample settled FF outputs after posedge
                    if (vif.periph_rst_n !== prev_prst) begin
                        prev_prst = vif.periph_rst_n;
                        send_evt(MISC_EVT_PERIPH_RST_CHG);
                    end
                    if (vif.boot_remap !== prev_rmp || vif.arb_mode !== prev_arb) begin
                        prev_rmp = vif.boot_remap;
                        prev_arb = vif.arb_mode;
                        send_evt(MISC_EVT_SYS_CFG_CHG);
                    end
                    if (vif.sysctrl_irq !== prev_irq) begin
                        prev_irq = vif.sysctrl_irq;
                        send_evt(MISC_EVT_IRQ_CHG);
                    end
                end
            end
        join
    endtask
endclass : sysctrl_misc_monitor

