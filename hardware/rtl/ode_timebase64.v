// SPDX-License-Identifier: MIT
`timescale 1ns / 1ps
/*
 * Ocean Drive E — Unified 64-Bit PL Timebase, 3x BRAM Latency Histograms,
 *                 PWM Safety Watchdog & Cortex-R5F Real-Time Control Bridge
 *
 * Single PL Clock Domain (ARC-02, ARC-05):
 *   clk = clk_pl_0 @ 142.857143 MHz (7.000 ns period, 64-bit rollover ~4,090 years).
 *
 * Dual Independent 32-Bit AXI4-Lite Slave Interfaces:
 *   - s_axi_fpd_* (ODE_FPD_TIMEBASE_BASE = 0xA0010000, Cortex-A53 UIO "ode_timebase"):
 *       Atomic per-port 64-bit timebase, safety/watchdog status & timeout config,
 *       and readback + atomic clear + deadline config for all 3 BRAM histograms.
 *   - s_axi_lpd_* (ODE_LPD_R5F_CTRL_BASE = 0x80000000, Cortex-R5F direct LPD port):
 *       Independent atomic 64-bit timebase, PWM IRQ timestamp capture & ack,
 *       coherently snapshotted 12-bit ADC/encoder + NN thermal registers,
 *       double-buffered PWM duties + commit + watchdog feed, hardware gate
 *       interlock, and ISR latency/exec histogram writers.
 *
 * Built-In 64-Bin BRAM Histograms (ode_hist_bram, VAL-06, NFR-01, NFR-02, CTL-11):
 *   - hist_hil_step (id 0, 0x0100/0x0200): HIL plant step duration
 *   - hist_isr_lat  (id 1, 0x0300/0x0400): PWM IRQ -> R5F ISR entry latency
 *   - hist_isr_exec (id 2, 0x0500/0x0600): R5F FOC ISR execution duration
 *
 * Hardware Safety Watchdog (CTL-12):
 *   Default timeout = 21,429 PL cycles (3 x 7,143 cycles = 3 PWM periods @ 20 kHz / 142.857 MHz).
 *   Trips wdog_trip_out and immediately forces pwm_gate_en_out = 0 if R5F fails to feed.
 *
 * Register definitions match hardware/common/ode_regs.h bit-for-bit.
 */
module ode_timebase64 #(
    parameter [31:0] PL_CLK_HZ             = 32'd142857143,
    parameter [31:0] WDOG_DEFAULT_TIMEOUT  = 32'd21429,
    parameter [31:0] HIL_DEFAULT_DEADLINE  = 32'd143,
    parameter [31:0] LAT_DEFAULT_DEADLINE  = 32'd714,
    parameter [31:0] EXEC_DEFAULT_DEADLINE = 32'd7143
) (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi_fpd:s_axi_lpd, ASSOCIATED_RESET rst_n" *)
    input  wire        clk,

    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        rst_n,

    // ------------------------------------------------------------------------
    // Direct 64-Bit PL Timebase Output (for ode_hil_plant, ode_nn_temp)
    // ------------------------------------------------------------------------
    output wire [63:0] time64_out,

    // ------------------------------------------------------------------------
    // 1-Cycle PL Histogram Strobe Inputs
    // ------------------------------------------------------------------------
    input  wire        hil_step_valid,
    input  wire [31:0] hil_step_cycles,
    input  wire        ext_isr_lat_valid,
    input  wire [31:0] ext_isr_lat_cycles,
    input  wire        ext_isr_exec_valid,
    input  wire [31:0] ext_isr_exec_cycles,

    // ------------------------------------------------------------------------
    // HIL Plant Sensor, PWM Sync & Safety Inputs
    // ------------------------------------------------------------------------
    input  wire        pwm_irq_in,
    input  wire        pwm_reload_in,
    input  wire        ocp_trip_in,
    input  wire        hil_miss_in,
    input  wire        hil_running_in,
    input  wire [11:0] adc_ia_in,
    input  wire [11:0] adc_ib_in,
    input  wire [11:0] adc_ic_in,
    input  wire [11:0] adc_vdc_in,
    input  wire [11:0] enc_theta_m_in,
    input  wire [11:0] enc_theta_e_in,
    input  wire        enc_index_in,
    input  wire [31:0] enc_omega_in,
    input  wire [15:0] pwm_carrier_in,
    input  wire [15:0] pwm_period_in,

    // ------------------------------------------------------------------------
    // Thermal NN Inputs (from ode_nn_temp)
    // ------------------------------------------------------------------------
    input  wire [15:0] nn_t_mag_in,
    input  wire [15:0] nn_t_wnd_in,
    input  wire [15:0] nn_derate_scale_in,
    input  wire [15:0] nn_derate_status_in,

    // ------------------------------------------------------------------------
    // Real-Time PWM, Safety & R5F IRQ Outputs
    // ------------------------------------------------------------------------
    output reg  [15:0] pwm_duty_a_out,
    output reg  [15:0] pwm_duty_b_out,
    output reg  [15:0] pwm_duty_c_out,
    output wire        pwm_gate_en_out,
    output reg  [31:0] pwm_commit_seq_out,
    output wire        wdog_trip_out,
    output wire        r5f_pwm_irq_out,

    // ------------------------------------------------------------------------
    // AXI4-Lite Slave Port 0: Cortex-A53 FPD (ODE_FPD_TIMEBASE_BASE 0xA0010000)
    // ------------------------------------------------------------------------
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd AWADDR" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4LITE, DATA_WIDTH 32, ADDR_WIDTH 16" *)
    input  wire [15:0] s_axi_fpd_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd AWPROT" *)
    input  wire [2:0]  s_axi_fpd_awprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd AWVALID" *)
    input  wire        s_axi_fpd_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd AWREADY" *)
    output wire        s_axi_fpd_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd WDATA" *)
    input  wire [31:0] s_axi_fpd_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd WSTRB" *)
    input  wire [3:0]  s_axi_fpd_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd WVALID" *)
    input  wire        s_axi_fpd_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd WREADY" *)
    output wire        s_axi_fpd_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd BRESP" *)
    output wire [1:0]  s_axi_fpd_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd BVALID" *)
    output reg         s_axi_fpd_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd BREADY" *)
    input  wire        s_axi_fpd_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd ARADDR" *)
    input  wire [15:0] s_axi_fpd_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd ARPROT" *)
    input  wire [2:0]  s_axi_fpd_arprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd ARVALID" *)
    input  wire        s_axi_fpd_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd ARREADY" *)
    output wire        s_axi_fpd_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd RDATA" *)
    output reg  [31:0] s_axi_fpd_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd RRESP" *)
    output wire [1:0]  s_axi_fpd_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd RVALID" *)
    output reg         s_axi_fpd_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_fpd RREADY" *)
    input  wire        s_axi_fpd_rready,

    // ------------------------------------------------------------------------
    // AXI4-Lite Slave Port 1: Cortex-R5F LPD (ODE_LPD_R5F_CTRL_BASE 0x80000000)
    // ------------------------------------------------------------------------
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd AWADDR" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4LITE, DATA_WIDTH 32, ADDR_WIDTH 16" *)
    input  wire [15:0] s_axi_lpd_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd AWPROT" *)
    input  wire [2:0]  s_axi_lpd_awprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd AWVALID" *)
    input  wire        s_axi_lpd_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd AWREADY" *)
    output wire        s_axi_lpd_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd WDATA" *)
    input  wire [31:0] s_axi_lpd_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd WSTRB" *)
    input  wire [3:0]  s_axi_lpd_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd WVALID" *)
    input  wire        s_axi_lpd_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd WREADY" *)
    output wire        s_axi_lpd_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd BRESP" *)
    output wire [1:0]  s_axi_lpd_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd BVALID" *)
    output reg         s_axi_lpd_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd BREADY" *)
    input  wire        s_axi_lpd_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd ARADDR" *)
    input  wire [15:0] s_axi_lpd_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd ARPROT" *)
    input  wire [2:0]  s_axi_lpd_arprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd ARVALID" *)
    input  wire        s_axi_lpd_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd ARREADY" *)
    output wire        s_axi_lpd_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd RDATA" *)
    output reg  [31:0] s_axi_lpd_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd RRESP" *)
    output wire [1:0]  s_axi_lpd_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd RVALID" *)
    output reg         s_axi_lpd_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_lpd RREADY" *)
    input  wire        s_axi_lpd_rready
);

    // ------------------------------------------------------------------------
    // Constants (matching hardware/common/ode_regs.h)
    // ------------------------------------------------------------------------
    localparam [31:0] TB_MAGIC_VAL    = 32'h4F444554; // "ODET"
    localparam [31:0] R5F_MAGIC_VAL   = 32'h4F444552; // "ODER"
    localparam [31:0] VERSION_VAL     = 32'h00010000; // v1.0.0
    localparam [31:0] CAP_VAL         = {8'd0, 8'd3, 8'd64, 8'h0F};

    localparam [1:0] FPD_RD_IDLE      = 2'd0;
    localparam [1:0] FPD_RD_HIST_REQ  = 2'd1;
    localparam [1:0] FPD_RD_HIST_WAIT = 2'd2;
    localparam [1:0] FPD_RD_RESP      = 2'd3;

    // Helper for AXI4-Lite byte write strobes
    function [31:0] apply_wstrb;
        input [31:0] old_val;
        input [31:0] new_val;
        input [3:0]  strb;
        begin
            apply_wstrb[7:0]   = strb[0] ? new_val[7:0]   : old_val[7:0];
            apply_wstrb[15:8]  = strb[1] ? new_val[15:8]  : old_val[15:8];
            apply_wstrb[23:16] = strb[2] ? new_val[23:16] : old_val[23:16];
            apply_wstrb[31:24] = strb[3] ? new_val[31:24] : old_val[31:24];
        end
    endfunction

    assign s_axi_fpd_bresp = 2'b00;
    assign s_axi_fpd_rresp = 2'b00;
    assign s_axi_lpd_bresp = 2'b00;
    assign s_axi_lpd_rresp = 2'b00;

    // ------------------------------------------------------------------------
    // Free-Running 64-Bit Cycle Counter (Single PL Clock Domain)
    // ------------------------------------------------------------------------
    reg [63:0] cnt_64;
    assign time64_out = cnt_64;

    always @(posedge clk) begin
        if (!rst_n) begin
            cnt_64 <= 64'd0;
        end else begin
            cnt_64 <= cnt_64 + 64'd1;
        end
    end

    // Per-port atomic TIME_HI shadow latches
    reg [31:0] fpd_time_hi_shadow;
    reg [31:0] lpd_time_hi_shadow;

    // ------------------------------------------------------------------------
    // AXI4-Lite Write Channel Handshakes (Order-Independent AW/W)
    // ------------------------------------------------------------------------
    reg        fpd_aw_latched;
    reg [15:0] fpd_awaddr_q;
    reg        fpd_w_latched;
    reg [31:0] fpd_wdata_q;
    reg [3:0]  fpd_wstrb_q;

    assign s_axi_fpd_awready = !fpd_aw_latched && !s_axi_fpd_bvalid;
    assign s_axi_fpd_wready  = !fpd_w_latched  && !s_axi_fpd_bvalid;

    wire        fpd_aw_hs   = s_axi_fpd_awvalid && s_axi_fpd_awready;
    wire        fpd_w_hs    = s_axi_fpd_wvalid  && s_axi_fpd_wready;
    wire        fpd_wr_fire = (fpd_aw_latched || fpd_aw_hs) && (fpd_w_latched || fpd_w_hs) && !s_axi_fpd_bvalid;
    wire [15:0] fpd_wr_addr = fpd_aw_latched ? fpd_awaddr_q : s_axi_fpd_awaddr;
    wire [31:0] fpd_wr_data = fpd_w_latched  ? fpd_wdata_q  : s_axi_fpd_wdata;
    wire [3:0]  fpd_wr_strb = fpd_w_latched  ? fpd_wstrb_q  : s_axi_fpd_wstrb;

    reg        lpd_aw_latched;
    reg [15:0] lpd_awaddr_q;
    reg        lpd_w_latched;
    reg [31:0] lpd_wdata_q;
    reg [3:0]  lpd_wstrb_q;

    assign s_axi_lpd_awready = !lpd_aw_latched && !s_axi_lpd_bvalid;
    assign s_axi_lpd_wready  = !lpd_w_latched  && !s_axi_lpd_bvalid;

    wire        lpd_aw_hs   = s_axi_lpd_awvalid && s_axi_lpd_awready;
    wire        lpd_w_hs    = s_axi_lpd_wvalid  && s_axi_lpd_wready;
    wire        lpd_wr_fire = (lpd_aw_latched || lpd_aw_hs) && (lpd_w_latched || lpd_w_hs) && !s_axi_lpd_bvalid;
    wire [15:0] lpd_wr_addr = lpd_aw_latched ? lpd_awaddr_q : s_axi_lpd_awaddr;
    wire [31:0] lpd_wr_data = lpd_w_latched  ? lpd_wdata_q  : s_axi_lpd_wdata;
    wire [3:0]  lpd_wr_strb = lpd_w_latched  ? lpd_wstrb_q  : s_axi_lpd_wstrb;

    always @(posedge clk) begin
        if (!rst_n) begin
            fpd_aw_latched   <= 1'b0;
            fpd_awaddr_q     <= 16'd0;
            fpd_w_latched    <= 1'b0;
            fpd_wdata_q      <= 32'd0;
            fpd_wstrb_q      <= 4'd0;
            s_axi_fpd_bvalid <= 1'b0;

            lpd_aw_latched   <= 1'b0;
            lpd_awaddr_q     <= 16'd0;
            lpd_w_latched    <= 1'b0;
            lpd_wdata_q      <= 32'd0;
            lpd_wstrb_q      <= 4'd0;
            s_axi_lpd_bvalid <= 1'b0;
        end else begin
            // FPD write handshake
            if (s_axi_fpd_bvalid && s_axi_fpd_bready) begin
                s_axi_fpd_bvalid <= 1'b0;
            end
            if (fpd_wr_fire) begin
                fpd_aw_latched   <= 1'b0;
                fpd_w_latched    <= 1'b0;
                s_axi_fpd_bvalid <= 1'b1;
            end else begin
                if (fpd_aw_hs) begin
                    fpd_aw_latched <= 1'b1;
                    fpd_awaddr_q   <= s_axi_fpd_awaddr;
                end
                if (fpd_w_hs) begin
                    fpd_w_latched <= 1'b1;
                    fpd_wdata_q   <= s_axi_fpd_wdata;
                    fpd_wstrb_q   <= s_axi_fpd_wstrb;
                end
            end

            // LPD write handshake
            if (s_axi_lpd_bvalid && s_axi_lpd_bready) begin
                s_axi_lpd_bvalid <= 1'b0;
            end
            if (lpd_wr_fire) begin
                lpd_aw_latched   <= 1'b0;
                lpd_w_latched    <= 1'b0;
                s_axi_lpd_bvalid <= 1'b1;
            end else begin
                if (lpd_aw_hs) begin
                    lpd_aw_latched <= 1'b1;
                    lpd_awaddr_q   <= s_axi_lpd_awaddr;
                end
                if (lpd_w_hs) begin
                    lpd_w_latched <= 1'b1;
                    lpd_wdata_q   <= s_axi_lpd_wdata;
                    lpd_wstrb_q   <= s_axi_lpd_wstrb;
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // PWM IRQ Edge Capture, Timestamp & Coherent Sensor Snapshot
    // ------------------------------------------------------------------------
    reg        pwm_irq_d1;
    wire       pwm_irq_rise = pwm_irq_in && !pwm_irq_d1;

    reg        pwm_irq_pending;
    reg [63:0] irq_ts_64;
    reg        sensor_snap_valid;
    reg [31:0] sensor_seq_cnt;
    reg [11:0] snap_adc_ia;
    reg [11:0] snap_adc_ib;
    reg [11:0] snap_adc_ic;
    reg [11:0] snap_adc_vdc;
    reg [11:0] snap_enc_theta_m;
    reg [11:0] snap_enc_theta_e;
    reg        snap_enc_index;
    reg [31:0] snap_enc_omega;

    assign r5f_pwm_irq_out = pwm_irq_pending;

    // ------------------------------------------------------------------------
    // Double-Buffered PWM Control, Hardware Gate Interlock & Watchdog (CTL-12)
    // ------------------------------------------------------------------------
    reg [15:0] pwm_duty_a_shadow;
    reg [15:0] pwm_duty_b_shadow;
    reg [15:0] pwm_duty_c_shadow;
    reg        pwm_ctrl_gate_en;
    reg        pwm_ctrl_immediate;
    reg        pwm_ctrl_wdog_arm;
    reg        pwm_ctrl_snap_live;

    reg [15:0] pwm_duty_a_staged;
    reg [15:0] pwm_duty_b_staged;
    reg [15:0] pwm_duty_c_staged;
    reg        pwm_gate_staged;
    reg        pwm_staged_valid;
    reg        pwm_gate_active;

    reg [31:0] wdog_timeout;
    reg [31:0] wdog_cnt;
    reg        wdog_armed;
    reg        wdog_trip;
    reg [31:0] wdog_trip_cnt;
    reg [31:0] wdog_feed_cnt;

    reg        ocp_latched;
    reg        hil_miss_latched;
    reg        foc_miss_latched;

    assign wdog_trip_out   = wdog_trip;
    // Fail-safe combinational + registered gate interlock: drops within 1 cycle on trip
    assign pwm_gate_en_out = pwm_gate_active && !wdog_trip && !ocp_latched && !ocp_trip_in;

    // Decode write strobes from FPD & LPD
    wire fpd_clr_wr   = fpd_wr_fire && (fpd_wr_addr[11:0] == 12'h024);
    wire lpd_clr_wr   = lpd_wr_fire && (lpd_wr_addr[11:0] == 12'h05C);
    wire clr_ocp_req  = (fpd_clr_wr && fpd_wr_data[0]) || (lpd_clr_wr && lpd_wr_data[0]);
    wire clr_wdog_req = (fpd_clr_wr && fpd_wr_data[1]) || (lpd_clr_wr && lpd_wr_data[1]);
    wire clr_hil_req  = (fpd_clr_wr && fpd_wr_data[2]);
    wire clr_foc_req  = (fpd_clr_wr && fpd_wr_data[3]) || (lpd_clr_wr && lpd_wr_data[3]);

    wire lpd_pwm_commit_apply = lpd_wr_fire && (lpd_wr_addr[11:0] == 12'h050) && lpd_wr_data[0];
    wire lpd_pwm_commit_feed  = lpd_wr_fire && (lpd_wr_addr[11:0] == 12'h050) && (lpd_wr_data[0] || lpd_wr_data[1]);
    wire lpd_wdog_feed_wr     = lpd_wr_fire && (lpd_wr_addr[11:0] == 12'h054) && (lpd_wr_data != 32'd0);
    wire wdog_feed_pulse      = lpd_pwm_commit_feed || lpd_wdog_feed_wr;
    wire lpd_irq_ack_pulse    = lpd_wr_fire && (lpd_wr_addr[11:0] == 12'h01C) && lpd_wr_data[0];

    // ------------------------------------------------------------------------
    // Built-In 3x 64-Bin BRAM Latency Histograms (VAL-06)
    // ------------------------------------------------------------------------
    reg [31:0] hist0_deadline;
    reg [31:0] hist1_deadline;
    reg [31:0] hist2_deadline;

    reg [31:0] isr_enter_ts;
    reg [31:0] last_isr_lat;
    reg [31:0] last_isr_exec;

    // 1-cycle atomic clear strobes from FPD (HIST_CTRL or per-histogram OFF_CTRL)
    wire hist0_clear = fpd_wr_fire && (
        ((fpd_wr_addr[11:0] == 12'h03C) && fpd_wr_data[0]) ||
        ((fpd_wr_addr[11:0] == 12'h118) && fpd_wr_data[0])
    );
    wire hist1_clear = fpd_wr_fire && (
        ((fpd_wr_addr[11:0] == 12'h03C) && fpd_wr_data[1]) ||
        ((fpd_wr_addr[11:0] == 12'h318) && fpd_wr_data[0])
    );
    wire hist2_clear = fpd_wr_fire && (
        ((fpd_wr_addr[11:0] == 12'h03C) && fpd_wr_data[2]) ||
        ((fpd_wr_addr[11:0] == 12'h518) && fpd_wr_data[0])
    );

    // 1-cycle sample strobes for hist_isr_lat and hist_isr_exec
    wire        lpd_lat_direct  = lpd_wr_fire && (lpd_wr_addr[11:0] == 12'h060);
    wire        lpd_exec_direct = lpd_wr_fire && (lpd_wr_addr[11:0] == 12'h064);
    wire        lpd_mark_enter  = lpd_wr_fire && (lpd_wr_addr[11:0] == 12'h068) && lpd_wr_data[0];
    wire        lpd_mark_exit   = lpd_wr_fire && (lpd_wr_addr[11:0] == 12'h068) && lpd_wr_data[1];

    wire [31:0] auto_isr_lat_val  = cnt_64[31:0] - irq_ts_64[31:0];
    wire [31:0] auto_isr_exec_val = cnt_64[31:0] - isr_enter_ts;

    wire        hist1_sample_valid = lpd_lat_direct || lpd_mark_enter || ext_isr_lat_valid;
    wire [31:0] hist1_sample_val   = lpd_lat_direct ? lpd_wr_data :
                                     lpd_mark_enter ? auto_isr_lat_val : ext_isr_lat_cycles;

    wire        hist2_sample_valid = lpd_exec_direct || lpd_mark_exit || ext_isr_exec_valid;
    wire [31:0] hist2_sample_val   = lpd_exec_direct ? lpd_wr_data :
                                     lpd_mark_exit   ? auto_isr_exec_val : ext_isr_exec_cycles;

    // FPD histogram readback mux signals
    reg  [1:0]  fpd_rd_state;
    reg  [1:0]  fpd_rd_hist_sel;
    reg  [5:0]  fpd_rd_bin_addr;

    wire        hist0_rd_req = (fpd_rd_state == FPD_RD_HIST_REQ) && (fpd_rd_hist_sel == 2'd0);
    wire        hist1_rd_req = (fpd_rd_state == FPD_RD_HIST_REQ) && (fpd_rd_hist_sel == 2'd1);
    wire        hist2_rd_req = (fpd_rd_state == FPD_RD_HIST_REQ) && (fpd_rd_hist_sel == 2'd2);

    wire        hist0_rd_ack,   hist1_rd_ack,   hist2_rd_ack;
    wire        hist0_rd_valid, hist1_rd_valid, hist2_rd_valid;
    wire [31:0] hist0_rd_data,  hist1_rd_data,  hist2_rd_data;

    wire [31:0] hist0_total, hist0_min, hist0_max, hist0_ovf, hist0_miss;
    wire [31:0] hist1_total, hist1_min, hist1_max, hist1_ovf, hist1_miss;
    wire [31:0] hist2_total, hist2_min, hist2_max, hist2_ovf, hist2_miss;
    wire        hist0_miss_pulse, hist1_miss_pulse, hist2_miss_pulse;

    ode_hist_bram u_hist_hil_step (
        .clk                 (clk),
        .rst_n               (rst_n),
        .clear_req           (hist0_clear),
        .deadline_cycles     (hist0_deadline),
        .sample_valid        (hil_step_valid),
        .sample_val          (hil_step_cycles),
        .rd_req              (hist0_rd_req),
        .rd_addr             (fpd_rd_bin_addr),
        .rd_ack              (hist0_rd_ack),
        .rd_valid            (hist0_rd_valid),
        .rd_data             (hist0_rd_data),
        .stat_total_cnt      (hist0_total),
        .stat_min_val        (hist0_min),
        .stat_max_val        (hist0_max),
        .stat_overflow_cnt   (hist0_ovf),
        .stat_miss_cnt       (hist0_miss),
        .deadline_miss_pulse (hist0_miss_pulse)
    );

    ode_hist_bram u_hist_isr_lat (
        .clk                 (clk),
        .rst_n               (rst_n),
        .clear_req           (hist1_clear),
        .deadline_cycles     (hist1_deadline),
        .sample_valid        (hist1_sample_valid),
        .sample_val          (hist1_sample_val),
        .rd_req              (hist1_rd_req),
        .rd_addr             (fpd_rd_bin_addr),
        .rd_ack              (hist1_rd_ack),
        .rd_valid            (hist1_rd_valid),
        .rd_data             (hist1_rd_data),
        .stat_total_cnt      (hist1_total),
        .stat_min_val        (hist1_min),
        .stat_max_val        (hist1_max),
        .stat_overflow_cnt   (hist1_ovf),
        .stat_miss_cnt       (hist1_miss),
        .deadline_miss_pulse (hist1_miss_pulse)
    );

    ode_hist_bram u_hist_isr_exec (
        .clk                 (clk),
        .rst_n               (rst_n),
        .clear_req           (hist2_clear),
        .deadline_cycles     (hist2_deadline),
        .sample_valid        (hist2_sample_valid),
        .sample_val          (hist2_sample_val),
        .rd_req              (hist2_rd_req),
        .rd_addr             (fpd_rd_bin_addr),
        .rd_ack              (hist2_rd_ack),
        .rd_valid            (hist2_rd_valid),
        .rd_data             (hist2_rd_data),
        .stat_total_cnt      (hist2_total),
        .stat_min_val        (hist2_min),
        .stat_max_val        (hist2_max),
        .stat_overflow_cnt   (hist2_ovf),
        .stat_miss_cnt       (hist2_miss),
        .deadline_miss_pulse (hist2_miss_pulse)
    );

    // ------------------------------------------------------------------------
    // Sequential Control, Watchdog, PWM Double-Buffering & Sensor Snapshot
    // ------------------------------------------------------------------------
    wire [31:0] wdog_timeout_next = apply_wstrb(wdog_timeout, fpd_wr_data, fpd_wr_strb);

    always @(posedge clk) begin
        if (!rst_n) begin
            pwm_irq_d1         <= 1'b0;
            pwm_irq_pending    <= 1'b0;
            irq_ts_64          <= 64'd0;
            sensor_snap_valid  <= 1'b0;
            sensor_seq_cnt     <= 32'd0;
            snap_adc_ia        <= 12'd2048;
            snap_adc_ib        <= 12'd2048;
            snap_adc_ic        <= 12'd2048;
            snap_adc_vdc       <= 12'd0;
            snap_enc_theta_m   <= 12'd0;
            snap_enc_theta_e   <= 12'd0;
            snap_enc_index     <= 1'b0;
            snap_enc_omega     <= 32'd0;

            pwm_duty_a_shadow  <= 16'h8000;
            pwm_duty_b_shadow  <= 16'h8000;
            pwm_duty_c_shadow  <= 16'h8000;
            pwm_ctrl_gate_en   <= 1'b0;
            pwm_ctrl_immediate <= 1'b0;
            pwm_ctrl_wdog_arm  <= 1'b0;
            pwm_ctrl_snap_live <= 1'b0;

            pwm_duty_a_staged  <= 16'h8000;
            pwm_duty_b_staged  <= 16'h8000;
            pwm_duty_c_staged  <= 16'h8000;
            pwm_gate_staged    <= 1'b0;
            pwm_staged_valid   <= 1'b0;

            pwm_duty_a_out     <= 16'h8000;
            pwm_duty_b_out     <= 16'h8000;
            pwm_duty_c_out     <= 16'h8000;
            pwm_gate_active    <= 1'b0;
            pwm_commit_seq_out <= 32'd0;

            wdog_timeout       <= WDOG_DEFAULT_TIMEOUT;
            wdog_cnt           <= 32'd0;
            wdog_armed         <= 1'b0;
            wdog_trip          <= 1'b0;
            wdog_trip_cnt      <= 32'd0;
            wdog_feed_cnt      <= 32'd0;

            ocp_latched        <= 1'b0;
            hil_miss_latched   <= 1'b0;
            foc_miss_latched   <= 1'b0;

            hist0_deadline     <= HIL_DEFAULT_DEADLINE;
            hist1_deadline     <= LAT_DEFAULT_DEADLINE;
            hist2_deadline     <= EXEC_DEFAULT_DEADLINE;

            isr_enter_ts       <= 32'd0;
            last_isr_lat       <= 32'd0;
            last_isr_exec      <= 32'd0;
        end else begin
            // Track pwm_irq_in rising edge: capture timestamp & coherent sensor snapshot
            pwm_irq_d1 <= pwm_irq_in;
            if (pwm_irq_rise) begin
                pwm_irq_pending   <= 1'b1;
                irq_ts_64         <= cnt_64;
                sensor_snap_valid <= 1'b1;
                sensor_seq_cnt    <= sensor_seq_cnt + 32'd1;
                snap_adc_ia       <= adc_ia_in;
                snap_adc_ib       <= adc_ib_in;
                snap_adc_ic       <= adc_ic_in;
                snap_adc_vdc      <= adc_vdc_in;
                snap_enc_theta_m  <= enc_theta_m_in;
                snap_enc_theta_e  <= enc_theta_e_in;
                snap_enc_index    <= enc_index_in;
                snap_enc_omega    <= enc_omega_in;
            end else if (lpd_irq_ack_pulse) begin
                pwm_irq_pending   <= 1'b0;
            end

            // FPD configuration writes
            if (fpd_wr_fire) begin
                case (fpd_wr_addr[11:0])
                    12'h028: begin
                        if (wdog_timeout_next != 32'd0) begin
                            wdog_timeout <= wdog_timeout_next;
                        end
                    end
                    12'h114: hist0_deadline <= apply_wstrb(hist0_deadline, fpd_wr_data, fpd_wr_strb);
                    12'h314: hist1_deadline <= apply_wstrb(hist1_deadline, fpd_wr_data, fpd_wr_strb);
                    12'h514: hist2_deadline <= apply_wstrb(hist2_deadline, fpd_wr_data, fpd_wr_strb);
                    default: ;
                endcase
            end

            // LPD shadow PWM & ISR mark writes
            if (lpd_wr_fire) begin
                case (lpd_wr_addr[11:0])
                    12'h040: begin
                        if (lpd_wr_strb[0]) pwm_duty_a_shadow[7:0]  <= lpd_wr_data[7:0];
                        if (lpd_wr_strb[1]) pwm_duty_a_shadow[15:8] <= lpd_wr_data[15:8];
                    end
                    12'h044: begin
                        if (lpd_wr_strb[0]) pwm_duty_b_shadow[7:0]  <= lpd_wr_data[7:0];
                        if (lpd_wr_strb[1]) pwm_duty_b_shadow[15:8] <= lpd_wr_data[15:8];
                    end
                    12'h048: begin
                        if (lpd_wr_strb[0]) pwm_duty_c_shadow[7:0]  <= lpd_wr_data[7:0];
                        if (lpd_wr_strb[1]) pwm_duty_c_shadow[15:8] <= lpd_wr_data[15:8];
                    end
                    12'h04C: begin
                        if (lpd_wr_strb[0]) begin
                            pwm_ctrl_gate_en   <= lpd_wr_data[0];
                            pwm_ctrl_immediate <= lpd_wr_data[1];
                            pwm_ctrl_wdog_arm  <= lpd_wr_data[2];
                            pwm_ctrl_snap_live <= lpd_wr_data[3];
                        end
                    end
                    default: ;
                endcase
            end

            // Track last ISR latency/exec values & ISR enter timestamp
            if (lpd_mark_enter) begin
                isr_enter_ts <= cnt_64[31:0];
            end
            if (hist1_sample_valid) begin
                last_isr_lat <= hist1_sample_val;
            end
            if (hist2_sample_valid) begin
                last_isr_exec <= hist2_sample_val;
            end

            // Double-buffered PWM staging & promotion
            if (lpd_pwm_commit_apply) begin
                pwm_commit_seq_out <= pwm_commit_seq_out + 32'd1;
                if (pwm_ctrl_immediate) begin
                    pwm_duty_a_out   <= pwm_duty_a_shadow;
                    pwm_duty_b_out   <= pwm_duty_b_shadow;
                    pwm_duty_c_out   <= pwm_duty_c_shadow;
                    pwm_gate_active  <= pwm_ctrl_gate_en && !wdog_trip && !ocp_latched && !ocp_trip_in;
                    pwm_staged_valid <= 1'b0;
                end else begin
                    pwm_duty_a_staged <= pwm_duty_a_shadow;
                    pwm_duty_b_staged <= pwm_duty_b_shadow;
                    pwm_duty_c_staged <= pwm_duty_c_shadow;
                    pwm_gate_staged   <= pwm_ctrl_gate_en;
                    pwm_staged_valid  <= 1'b1;
                end
            end else if (pwm_reload_in && pwm_staged_valid) begin
                pwm_duty_a_out   <= pwm_duty_a_staged;
                pwm_duty_b_out   <= pwm_duty_b_staged;
                pwm_duty_c_out   <= pwm_duty_c_staged;
                pwm_gate_active  <= pwm_gate_staged && !wdog_trip && !ocp_latched && !ocp_trip_in;
                pwm_staged_valid <= 1'b0;
            end

            // Safety status latches
            if (ocp_trip_in) begin
                ocp_latched     <= 1'b1;
                pwm_gate_active <= 1'b0;
            end else if (clr_ocp_req) begin
                ocp_latched     <= 1'b0;
            end

            if (hil_miss_in || hist0_miss_pulse) begin
                hil_miss_latched <= 1'b1;
            end else if (clr_hil_req) begin
                hil_miss_latched <= 1'b0;
            end

            if (hist1_miss_pulse || hist2_miss_pulse) begin
                foc_miss_latched <= 1'b1;
            end else if (clr_foc_req) begin
                foc_miss_latched <= 1'b0;
            end

            // Watchdog arming, feeding & timeout monitor (CTL-12)
            // Safety invariant: watchdog is forced armed whenever gates are enabled/requested
            if (clr_wdog_req && wdog_trip) begin
                wdog_trip       <= 1'b0;
                wdog_cnt        <= 32'd0;
                wdog_armed      <= pwm_ctrl_wdog_arm || pwm_ctrl_gate_en;
                pwm_gate_active <= 1'b0;
            end

            if (wdog_feed_pulse) begin
                wdog_armed    <= 1'b1;
                wdog_cnt      <= 32'd0;
                wdog_feed_cnt <= wdog_feed_cnt + 32'd1;
            end else if (!(clr_wdog_req && wdog_trip)) begin
                if (pwm_ctrl_wdog_arm || pwm_ctrl_gate_en || pwm_gate_active) begin
                    wdog_armed <= 1'b1;
                end else if (!wdog_trip) begin
                    // Allow disarm only when gates are off and PWM_CTRL.WDOG_ARM == 0
                    if (lpd_wr_fire && (lpd_wr_addr[11:0] == 12'h04C) && lpd_wr_strb[0] &&
                        !lpd_wr_data[0] && !lpd_wr_data[2]) begin
                        wdog_armed <= 1'b0;
                        wdog_cnt   <= 32'd0;
                    end
                end

                if (wdog_armed && !wdog_trip) begin
                    if ((wdog_cnt + 32'd1) >= wdog_timeout) begin
                        wdog_trip       <= 1'b1;
                        wdog_cnt        <= wdog_timeout;
                        pwm_gate_active <= 1'b0;
                        if (wdog_trip_cnt != 32'hFFFF_FFFF) begin
                            wdog_trip_cnt <= wdog_trip_cnt + 32'd1;
                        end
                    end else begin
                        wdog_cnt <= wdog_cnt + 32'd1;
                    end
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // Shared Status Word & Selected Sensor Readback Wires
    // ------------------------------------------------------------------------
    wire nn_derate_active = nn_derate_status_in[5]; // ODE_NN_STAT_DERATING
    wire [31:0] status_word = {
        21'd0,
        pwm_irq_pending,
        hil_running_in,
        ocp_trip_in,
        nn_derate_active,
        pwm_staged_valid,
        wdog_armed,
        pwm_gate_en_out,
        foc_miss_latched,
        hil_miss_latched,
        wdog_trip,
        ocp_latched
    };

    wire [11:0] cur_adc_ia      = pwm_ctrl_snap_live ? adc_ia_in      : snap_adc_ia;
    wire [11:0] cur_adc_ib      = pwm_ctrl_snap_live ? adc_ib_in      : snap_adc_ib;
    wire [11:0] cur_adc_ic      = pwm_ctrl_snap_live ? adc_ic_in      : snap_adc_ic;
    wire [11:0] cur_adc_vdc     = pwm_ctrl_snap_live ? adc_vdc_in     : snap_adc_vdc;
    wire [11:0] cur_enc_theta_m = pwm_ctrl_snap_live ? enc_theta_m_in : snap_enc_theta_m;
    wire [11:0] cur_enc_theta_e = pwm_ctrl_snap_live ? enc_theta_e_in : snap_enc_theta_e;
    wire        cur_enc_index   = pwm_ctrl_snap_live ? enc_index_in   : snap_enc_index;
    wire [31:0] cur_enc_omega   = pwm_ctrl_snap_live ? enc_omega_in   : snap_enc_omega;
    wire        cur_sens_valid  = pwm_ctrl_snap_live ? 1'b1           : sensor_snap_valid;

    // ------------------------------------------------------------------------
    // AXI4-Lite Read Channel: Port 0 (s_axi_fpd — Registers + 3x BRAM Histograms)
    // ------------------------------------------------------------------------
    assign s_axi_fpd_arready = (fpd_rd_state == FPD_RD_IDLE);

    wire sel_hist_ack   = (fpd_rd_hist_sel == 2'd0) ? hist0_rd_ack   :
                          (fpd_rd_hist_sel == 2'd1) ? hist1_rd_ack   : hist2_rd_ack;
    wire sel_hist_valid = (fpd_rd_hist_sel == 2'd0) ? hist0_rd_valid :
                          (fpd_rd_hist_sel == 2'd1) ? hist1_rd_valid : hist2_rd_valid;
    wire [31:0] sel_hist_data = (fpd_rd_hist_sel == 2'd0) ? hist0_rd_data :
                                (fpd_rd_hist_sel == 2'd1) ? hist1_rd_data : hist2_rd_data;

    always @(posedge clk) begin
        if (!rst_n) begin
            fpd_rd_state       <= FPD_RD_IDLE;
            fpd_rd_hist_sel    <= 2'd0;
            fpd_rd_bin_addr    <= 6'd0;
            fpd_time_hi_shadow <= 32'd0;
            s_axi_fpd_rdata    <= 32'd0;
            s_axi_fpd_rvalid   <= 1'b0;
        end else begin
            case (fpd_rd_state)
                FPD_RD_IDLE: begin
                    if (s_axi_fpd_arvalid) begin
                        if ((s_axi_fpd_araddr[11:8] == 4'h2) ||
                            (s_axi_fpd_araddr[11:8] == 4'h4) ||
                            (s_axi_fpd_araddr[11:8] == 4'h6)) begin
                            fpd_rd_hist_sel <= (s_axi_fpd_araddr[11:8] == 4'h2) ? 2'd0 :
                                               (s_axi_fpd_araddr[11:8] == 4'h4) ? 2'd1 : 2'd2;
                            fpd_rd_bin_addr <= s_axi_fpd_araddr[7:2];
                            fpd_rd_state    <= FPD_RD_HIST_REQ;
                        end else begin
                            case (s_axi_fpd_araddr[11:0])
                                12'h000: s_axi_fpd_rdata <= TB_MAGIC_VAL;
                                12'h004: s_axi_fpd_rdata <= VERSION_VAL;
                                12'h008: s_axi_fpd_rdata <= PL_CLK_HZ;
                                12'h00C: s_axi_fpd_rdata <= CAP_VAL;
                                12'h010: begin
                                    s_axi_fpd_rdata    <= cnt_64[31:0];
                                    fpd_time_hi_shadow <= cnt_64[63:32];
                                end
                                12'h014: s_axi_fpd_rdata <= fpd_time_hi_shadow;
                                12'h018: s_axi_fpd_rdata <= cnt_64[63:32];
                                12'h020: s_axi_fpd_rdata <= status_word;
                                12'h028: s_axi_fpd_rdata <= wdog_timeout;
                                12'h02C: s_axi_fpd_rdata <= wdog_cnt;
                                12'h030: s_axi_fpd_rdata <= wdog_trip_cnt;
                                12'h034: s_axi_fpd_rdata <= wdog_feed_cnt;
                                12'h038: s_axi_fpd_rdata <= pwm_commit_seq_out;

                                // Histogram 0: hist_hil_step stats
                                12'h100: s_axi_fpd_rdata <= hist0_total;
                                12'h104: s_axi_fpd_rdata <= hist0_min;
                                12'h108: s_axi_fpd_rdata <= hist0_max;
                                12'h10C: s_axi_fpd_rdata <= hist0_ovf;
                                12'h110: s_axi_fpd_rdata <= hist0_miss;
                                12'h114: s_axi_fpd_rdata <= hist0_deadline;

                                // Histogram 1: hist_isr_lat stats
                                12'h300: s_axi_fpd_rdata <= hist1_total;
                                12'h304: s_axi_fpd_rdata <= hist1_min;
                                12'h308: s_axi_fpd_rdata <= hist1_max;
                                12'h30C: s_axi_fpd_rdata <= hist1_ovf;
                                12'h310: s_axi_fpd_rdata <= hist1_miss;
                                12'h314: s_axi_fpd_rdata <= hist1_deadline;

                                // Histogram 2: hist_isr_exec stats
                                12'h500: s_axi_fpd_rdata <= hist2_total;
                                12'h504: s_axi_fpd_rdata <= hist2_min;
                                12'h508: s_axi_fpd_rdata <= hist2_max;
                                12'h50C: s_axi_fpd_rdata <= hist2_ovf;
                                12'h510: s_axi_fpd_rdata <= hist2_miss;
                                12'h514: s_axi_fpd_rdata <= hist2_deadline;

                                default: s_axi_fpd_rdata <= 32'd0;
                            endcase
                            s_axi_fpd_rvalid <= 1'b1;
                            fpd_rd_state     <= FPD_RD_RESP;
                        end
                    end
                end

                FPD_RD_HIST_REQ: begin
                    if (sel_hist_ack) begin
                        fpd_rd_state <= FPD_RD_HIST_WAIT;
                    end
                end

                FPD_RD_HIST_WAIT: begin
                    if (sel_hist_valid) begin
                        s_axi_fpd_rdata  <= sel_hist_data;
                        s_axi_fpd_rvalid <= 1'b1;
                        fpd_rd_state     <= FPD_RD_RESP;
                    end
                end

                FPD_RD_RESP: begin
                    if (s_axi_fpd_rready) begin
                        s_axi_fpd_rvalid <= 1'b0;
                        fpd_rd_state     <= FPD_RD_IDLE;
                    end
                end

                default: fpd_rd_state <= FPD_RD_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // AXI4-Lite Read Channel: Port 1 (s_axi_lpd — Low-Latency R5F Real-Time)
    // ------------------------------------------------------------------------
    assign s_axi_lpd_arready = !s_axi_lpd_rvalid;

    always @(posedge clk) begin
        if (!rst_n) begin
            lpd_time_hi_shadow <= 32'd0;
            s_axi_lpd_rdata    <= 32'd0;
            s_axi_lpd_rvalid   <= 1'b0;
        end else begin
            if (s_axi_lpd_rvalid && s_axi_lpd_rready) begin
                s_axi_lpd_rvalid <= 1'b0;
            end else if (s_axi_lpd_arvalid && s_axi_lpd_arready) begin
                case (s_axi_lpd_araddr[11:0])
                    12'h000: s_axi_lpd_rdata <= R5F_MAGIC_VAL;
                    12'h004: s_axi_lpd_rdata <= VERSION_VAL;
                    12'h008: begin
                        s_axi_lpd_rdata    <= cnt_64[31:0];
                        lpd_time_hi_shadow <= cnt_64[63:32];
                    end
                    12'h00C: s_axi_lpd_rdata <= lpd_time_hi_shadow;
                    12'h010: s_axi_lpd_rdata <= irq_ts_64[31:0];
                    12'h014: s_axi_lpd_rdata <= irq_ts_64[63:32];
                    12'h018: s_axi_lpd_rdata <= status_word;
                    12'h020: s_axi_lpd_rdata <= {cur_sens_valid, !pwm_ctrl_snap_live, 2'b00, cur_adc_ib, 4'b0000, cur_adc_ia};
                    12'h024: s_axi_lpd_rdata <= {4'b0000, cur_adc_vdc, 4'b0000, cur_adc_ic};
                    12'h028: s_axi_lpd_rdata <= {cur_sens_valid, cur_enc_index, 2'b00, cur_enc_theta_e, 4'b0000, cur_enc_theta_m};
                    12'h02C: s_axi_lpd_rdata <= cur_enc_omega;
                    12'h030: s_axi_lpd_rdata <= sensor_seq_cnt;
                    12'h034: s_axi_lpd_rdata <= {pwm_period_in, pwm_carrier_in};
                    12'h038: s_axi_lpd_rdata <= {nn_t_wnd_in, nn_t_mag_in};
                    12'h03C: s_axi_lpd_rdata <= {nn_derate_status_in, nn_derate_scale_in};
                    12'h040: s_axi_lpd_rdata <= {16'd0, pwm_duty_a_shadow};
                    12'h044: s_axi_lpd_rdata <= {16'd0, pwm_duty_b_shadow};
                    12'h048: s_axi_lpd_rdata <= {16'd0, pwm_duty_c_shadow};
                    12'h04C: s_axi_lpd_rdata <= {28'd0, pwm_ctrl_snap_live, pwm_ctrl_wdog_arm, pwm_ctrl_immediate, pwm_ctrl_gate_en};
                    12'h058: s_axi_lpd_rdata <= {pwm_duty_b_out, pwm_duty_a_out};
                    12'h06C: s_axi_lpd_rdata <= last_isr_lat;
                    12'h070: s_axi_lpd_rdata <= last_isr_exec;
                    12'h074: s_axi_lpd_rdata <= pwm_commit_seq_out;
                    12'h078: s_axi_lpd_rdata <= {15'd0, pwm_gate_en_out, pwm_duty_c_out};
                    default: s_axi_lpd_rdata <= 32'd0;
                endcase
                s_axi_lpd_rvalid <= 1'b1;
            end
        end
    end

endmodule
