// SPDX-License-Identifier: MIT
`timescale 1ns / 1ps
/*
 * Ocean Drive E — 64-Bin BRAM Hardware Latency Histogram (VAL-06, NFR-01, NFR-02, CTL-11)
 *
 * Features:
 *   - True Simple Dual-Port Block RAM storage ((* ram_style = "block" *), 64 x 32-bit -> 1x RAMB18E2)
 *   - Priority-encoded log2 + 3-bit linear sub-bin mapper (0 .. 16,383 PL cycles = 0 .. 114.681 us
 *     @ 142.857143 MHz; sub-us bin width 0.112 .. 0.896 us across 0 .. 14.329 us; >= 16,384 cycles
 *     clamped to bin 63 with dedicated overflow counter)
 *   - 32-bit saturating bin counters with II=1 write-forwarding bypass (handles back-to-back
 *     samples to the same bin on consecutive cycles with zero dropped counts)
 *   - 1-cycle synchronous atomic clear via 64-bit bin_valid epoch mask (zero BRAM scrub deadtime)
 *   - Live hardware min, max, total, overflow, and configurable deadline-miss trackers
 */
module ode_hist_bram (
    input  wire        clk,
    input  wire        rst_n,

    // 1-cycle synchronous atomic clear strobe
    input  wire        clear_req,

    // Deadline threshold in PL cycles (0 disables deadline miss counting)
    input  wire [31:0] deadline_cycles,

    // 1-cycle latency sample input strobe
    input  wire        sample_valid,
    input  wire [31:0] sample_val,

    // Synchronous bin readback port (1-cycle data latency after rd_ack)
    input  wire        rd_req,
    input  wire [5:0]  rd_addr,
    output wire        rd_ack,
    output reg         rd_valid,
    output wire [31:0] rd_data,

    // Hardware summary statistics (all synchronous registers)
    output reg  [31:0] stat_total_cnt,
    output reg  [31:0] stat_min_val,
    output reg  [31:0] stat_max_val,
    output reg  [31:0] stat_overflow_cnt,
    output reg  [31:0] stat_miss_cnt,
    output reg         deadline_miss_pulse
);

    // ------------------------------------------------------------------------
    // Stage 0: Priority-Encoded Log2 + 3-Bit Sub-Bin Mapper
    // ------------------------------------------------------------------------
    // Bin layout matches ode_hist_cycles_to_bin() in hardware/common/ode_regs.h:
    //   Band 0 (bins  0.. 7):     0 ..    127 cyc (width   16 cyc = 0.112 us)
    //   Band 1 (bins  8..15):   128 ..    255 cyc (width   16 cyc = 0.112 us)
    //   Band 2 (bins 16..23):   256 ..    511 cyc (width   32 cyc = 0.224 us)
    //   Band 3 (bins 24..31):   512 ..  1,023 cyc (width   64 cyc = 0.448 us)
    //   Band 4 (bins 32..39): 1,024 ..  2,047 cyc (width  128 cyc = 0.896 us)
    //   Band 5 (bins 40..47): 2,048 ..  4,095 cyc (width  256 cyc = 1.792 us)
    //   Band 6 (bins 48..55): 4,096 ..  8,191 cyc (width  512 cyc = 3.584 us)
    //   Band 7 (bins 56..63): 8,192 .. 16,383 cyc (width 1024 cyc = 7.168 us)
    //   Overflow (>= 16,384): clamped to bin 63 + increments stat_overflow_cnt
    reg  [5:0] s0_bin;
    reg        s0_overflow;

    always @(*) begin
        s0_overflow = 1'b0;
        if (|sample_val[31:14]) begin
            s0_bin      = 6'd63;
            s0_overflow = 1'b1;
        end else if (sample_val[13]) begin
            s0_bin      = {3'd7, sample_val[12:10]};
        end else if (sample_val[12]) begin
            s0_bin      = {3'd6, sample_val[11:9]};
        end else if (sample_val[11]) begin
            s0_bin      = {3'd5, sample_val[10:8]};
        end else if (sample_val[10]) begin
            s0_bin      = {3'd4, sample_val[9:7]};
        end else if (sample_val[9]) begin
            s0_bin      = {3'd3, sample_val[8:6]};
        end else if (sample_val[8]) begin
            s0_bin      = {3'd2, sample_val[7:5]};
        end else if (sample_val[7]) begin
            s0_bin      = {3'd1, sample_val[6:4]};
        end else begin
            s0_bin      = {3'd0, sample_val[6:4]};
        end
    end

    wire sample_fire = sample_valid && !clear_req;
    wire sample_miss = (deadline_cycles != 32'd0) && (sample_val > deadline_cycles);

    // ------------------------------------------------------------------------
    // Simple Dual-Port Block RAM (UG901 Inference Template)
    // ------------------------------------------------------------------------
    (* ram_style = "block" *) reg [31:0] mem [0:63];
    reg [31:0] bram_rdata;

    // 64-bit per-bin valid mask enables 1-cycle atomic clear without BRAM scrub
    reg [63:0] bin_valid;

    // Stage 1 update pipeline registers
    reg        s1_valid;
    reg [5:0]  s1_bin;
    reg        s1_bin_inited;
    reg        s1_fwd;
    reg [31:0] s1_fwd_val;

    // Stage 1 saturating increment
    wire [31:0] s1_cur_val  = s1_fwd ? s1_fwd_val : (s1_bin_inited ? bram_rdata : 32'd0);
    wire [31:0] s1_next_val = (s1_cur_val == 32'hFFFF_FFFF) ? 32'hFFFF_FFFF : (s1_cur_val + 32'd1);

    // Readback pipeline registers (mutually exclusive with sample_fire on Port A)
    assign rd_ack = rd_req && !sample_fire && !clear_req;

    reg        rd_d1_inited;
    reg        rd_d1_fwd;
    reg [31:0] rd_d1_fwd_val;

    assign rd_data = rd_d1_fwd ? rd_d1_fwd_val : (rd_d1_inited ? bram_rdata : 32'd0);

    // BRAM Port A (read) and Port B (write) signals
    wire [5:0] bram_raddr = sample_fire ? s0_bin : rd_addr;
    wire       bram_ren   = sample_fire || rd_ack;
    wire       bram_wen   = s1_valid && !clear_req;

    // No reset on BRAM array/output register to guarantee RAMB18E2 inference
    always @(posedge clk) begin
        if (bram_wen) begin
            mem[s1_bin] <= s1_next_val;
        end
        if (bram_ren) begin
            bram_rdata <= mem[bram_raddr];
        end
    end

    // ------------------------------------------------------------------------
    // Control, Forwarding, Atomic Clear & Summary Statistics
    // ------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            bin_valid           <= 64'd0;
            s1_valid            <= 1'b0;
            s1_bin              <= 6'd0;
            s1_bin_inited       <= 1'b0;
            s1_fwd              <= 1'b0;
            s1_fwd_val          <= 32'd0;
            rd_valid            <= 1'b0;
            rd_d1_inited        <= 1'b0;
            rd_d1_fwd           <= 1'b0;
            rd_d1_fwd_val       <= 32'd0;
            stat_total_cnt      <= 32'd0;
            stat_min_val        <= 32'hFFFF_FFFF;
            stat_max_val        <= 32'd0;
            stat_overflow_cnt   <= 32'd0;
            stat_miss_cnt       <= 32'd0;
            deadline_miss_pulse <= 1'b0;
        end else if (clear_req) begin
            // 1-cycle synchronous atomic clear
            bin_valid           <= 64'd0;
            s1_valid            <= 1'b0;
            s1_fwd              <= 1'b0;
            rd_valid            <= 1'b0;
            rd_d1_inited        <= 1'b0;
            rd_d1_fwd           <= 1'b0;
            stat_total_cnt      <= 32'd0;
            stat_min_val        <= 32'hFFFF_FFFF;
            stat_max_val        <= 32'd0;
            stat_overflow_cnt   <= 32'd0;
            stat_miss_cnt       <= 32'd0;
            deadline_miss_pulse <= 1'b0;
        end else begin
            // Commit Stage 1 valid bit when BRAM write occurs
            if (s1_valid) begin
                bin_valid[s1_bin] <= 1'b1;
            end

            // Advance Stage 0 -> Stage 1 (with same-bin write-forwarding bypass)
            if (sample_fire) begin
                s1_valid      <= 1'b1;
                s1_bin        <= s0_bin;
                s1_bin_inited <= bin_valid[s0_bin];
                if (s1_valid && (s1_bin == s0_bin)) begin
                    s1_fwd     <= 1'b1;
                    s1_fwd_val <= s1_next_val;
                end else begin
                    s1_fwd     <= 1'b0;
                    s1_fwd_val <= 32'd0;
                end
            end else begin
                s1_valid <= 1'b0;
                s1_fwd   <= 1'b0;
            end

            // Advance AXI readback pipeline (with same-bin write-forwarding bypass)
            rd_valid <= rd_ack;
            if (rd_ack) begin
                rd_d1_inited <= bin_valid[rd_addr];
                if (s1_valid && (s1_bin == rd_addr)) begin
                    rd_d1_fwd     <= 1'b1;
                    rd_d1_fwd_val <= s1_next_val;
                end else begin
                    rd_d1_fwd     <= 1'b0;
                    rd_d1_fwd_val <= 32'd0;
                end
            end

            // Update hardware summary trackers
            deadline_miss_pulse <= 1'b0;
            if (sample_fire) begin
                if (stat_total_cnt != 32'hFFFF_FFFF) begin
                    stat_total_cnt <= stat_total_cnt + 32'd1;
                end
                if ((stat_total_cnt == 32'd0) || (sample_val < stat_min_val)) begin
                    stat_min_val <= sample_val;
                end
                if ((stat_total_cnt == 32'd0) || (sample_val > stat_max_val)) begin
                    stat_max_val <= sample_val;
                end
                if (s0_overflow && (stat_overflow_cnt != 32'hFFFF_FFFF)) begin
                    stat_overflow_cnt <= stat_overflow_cnt + 32'd1;
                end
                if (sample_miss) begin
                    deadline_miss_pulse <= 1'b1;
                    if (stat_miss_cnt != 32'hFFFF_FFFF) begin
                        stat_miss_cnt <= stat_miss_cnt + 32'd1;
                    end
                end
            end
        end
    end

endmodule
