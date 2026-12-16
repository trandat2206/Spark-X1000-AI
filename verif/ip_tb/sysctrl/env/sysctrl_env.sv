//==============================================================================
// Class   : sysctrl_env
// Project : SPARK-X1000 Mini SoC (UT Top Env -> Reused as Sub-Env in SoC ST)
//==============================================================================
class sysctrl_env extends uvm_env;
    `uvm_component_utils(sysctrl_env)

    sysctrl_env_cfg                         cfg;
    ahb_agent                               ahb_agt;
    sysctrl_misc_agent                      misc_agt;
    sysctrl_scoreboard                      scb;
    sysctrl_coverage                        cov;
    sysctrl_vseqr                           vseqr;

    // UVM RAL components (active in UT; owned by soc_env in ST)
    sysctrl_reg_block                       reg_model;
    ahb_reg_adapter                         reg_adapter;
    uvm_reg_predictor #(ahb_seq_item)       reg_predictor;

    function new(string name = "sysctrl_env", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db#(sysctrl_env_cfg)::get(this, "", "cfg", cfg))
            `uvm_fatal("NO_CFG", "sysctrl_env_cfg not found in config_db")

        // 1. Agents (Active in UT, Passive in ST via cfg.*.is_active)
        uvm_config_db#(ahb_config)::set(this, "ahb_agt", "cfg", cfg.ahb_cfg);
        ahb_agt = ahb_agent::type_id::create("ahb_agt", this);

        uvm_config_db#(sysctrl_misc_config)::set(this, "misc_agt", "cfg", cfg.misc_cfg);
        misc_agt = sysctrl_misc_agent::type_id::create("misc_agt", this);

        // 2. Scoreboard & Coverage (100% Reused in UT & ST)
        if (cfg.has_scoreboard)
            scb = sysctrl_scoreboard::type_id::create("scb", this);

        if (cfg.has_coverage) begin
            uvm_config_db#(sysctrl_misc_config)::set(this, "cov", "misc_cfg", cfg.misc_cfg);
            cov = sysctrl_coverage::type_id::create("cov", this);
        end

        // 3. Virtual Sequencer (only needed when driving in UT)
        if (cfg.ahb_cfg.is_active == UVM_ACTIVE || cfg.misc_cfg.is_active == UVM_ACTIVE)
            vseqr = sysctrl_vseqr::type_id::create("vseqr", this);

        // 4. UVM RAL Block + Adapter + Explicit Predictor (UT mode)
        if (cfg.has_ral) begin
            reg_model = sysctrl_reg_block::type_id::create("reg_model");
            reg_model.build();
            reg_adapter   = ahb_reg_adapter::type_id::create("reg_adapter");
            reg_predictor = uvm_reg_predictor#(ahb_seq_item)::type_id::create("reg_predictor", this);
        end
    endfunction

    function void connect_phase(uvm_phase phase);
        super.connect_phase(phase);

        // Broadcast AHB & Misc monitors -> Scoreboard & Coverage
        if (cfg.has_scoreboard) begin
            ahb_agt.ap.connect(scb.ahb_fifo.analysis_export);
            misc_agt.ap.connect(scb.misc_fifo.analysis_export);
            scb.reg_model = reg_model;
        end

        if (cfg.has_coverage) begin
            ahb_agt.ap.connect(cov.ahb_imp);
            misc_agt.ap.connect(cov.misc_imp);
        end

        // Connect RAL Map -> AHB Sequencer & Explicit Predictor
        if (cfg.has_ral) begin
            if (cfg.ahb_cfg.is_active == UVM_ACTIVE) begin
                reg_model.ahb_map.set_sequencer(ahb_agt.sqr, reg_adapter);
                reg_model.ahb_map.set_auto_predict(0); // Explicit prediction via ahb_mon.ap
            end
            reg_predictor.map     = reg_model.ahb_map;
            reg_predictor.adapter = reg_adapter;
            ahb_agt.ap.connect(reg_predictor.bus_in);
        end

        // Wire Virtual Sequencer handles
        if (vseqr != null) begin
            vseqr.ahb_sqr   = ahb_agt.sqr;
            vseqr.misc_sqr  = misc_agt.sqr;
            vseqr.reg_model = reg_model;
            vseqr.misc_vif  = cfg.misc_cfg.vif;
        end
    endfunction

endclass : sysctrl_env
