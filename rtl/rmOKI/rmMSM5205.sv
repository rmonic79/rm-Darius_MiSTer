// This file is part of rmOKI_MSM_ADPCM, the OKI MSM5205 / MSM5218 / MSM6258 / MSM6295 / MSM6585 ADPCM speech chips in SystemVerilog.
// Copyright (c) 2026 Umberto Parisi (rmonic79)
//
// rmOKI_MSM_ADPCM is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
// License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
// later version. It is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details: LICENSE in the root of the repository, or <https://www.gnu.org/licenses/>.
//
// A commercial license, for use without the obligations of the GPL (for example in closed-source products), is
// available from the author, who can also be contacted for other licensing needs.

// ---------------------------------------------------------------------------
// rtl/rmMSM5205.sv  -  MSM5205 shell: the port list is the pinout of the chip
// (docs/13 section 4.3.1, [READ] [94] p. 55) plus the host's clk/cen/rst, the output
// snd[11:0] (SPECIFICATION section 1.4: 12 bits, silence at 2048; the 10-bit DAC
// belongs to the host, which uses snd[11:2]) and the save state in words (docs/13
// section 4.10.1).
//
// Instantiates core + timing wrapper with P_VARIANT = V5205: mode from the 4B/3B pin
// (M_PIN, HIGH map), WRAP overflow ([READ] [87] p. 30), dividers 96/64/48 from {S1,S2},
// capture 6 T after the falling edge of VCK, output 2 T after.
// The ONLY unique case of the save state lives here, over {timing wrapper, core}.
// ---------------------------------------------------------------------------
module rmMSM5205
    import rmOKIADPCM_pkg::*;
#(
    parameter bit            P_SS           = 1'b1,
    parameter bit            P_VER_TAPS     = 1'b0,
    parameter tbl_src_e      P_TBL_SRC      = TBL_MEAS,
    parameter ovf_e          P_OVF          = dflt_ovf(V5205),          // WRAP [READ]
    parameter mode3_map_e    P_MODE3_MAP    = dflt_mode3_map(V5205),    // HIGH [READ]
    parameter int            P_MODE3_SHIFT  = -1,
    parameter bit            P_RST_FREEZE   = 1'b0,
    parameter out_rst_e      P_OUT_RST      = MIDSCALE,
    parameter logic [11:0]   P_RST_PRED     = P_RST_PRED_DFLT,
    parameter sel_hh_e       P_SEL_HH       = STOP,
    parameter cap_law_e      P5205_CAP_LAW  = FIXED,
    parameter int            P5205_CAP_T    = 6,
    parameter int            P5205_CAP_DEN  = 8,
    parameter cap_law_e      P5205_OUT_LAW  = FIXED,
    parameter int            P5205_OUT_T    = 2,
    parameter int            P5205_OUT_DEN  = 24,
    parameter int            P_CEN_MULT     = 1,
    // derived: never written by hand by the caller
    parameter  int    TW       = $clog2(96 * P_CEN_MULT),
    parameter  ss_w_t SS_W     = ss_build(V5205, 1, w_acc_of(M_PIN), TW, 1'b0, 1'b0, 1'b0),
    parameter  int    SS_WORDS = ss_nwords(SS_W),
    parameter  int    SS_AW    = ss_aw(SS_WORDS),
    parameter  int    SSW      = ss_nuseful(SS_W)
)(
    input  logic              clk,
    input  logic              cen,          // one pulse per period of fosc (384 kHz or 768 kHz)
    input  logic              rst,          // host reset
    input  logic [1:0]        sel,          // {S1, S2}
    input  logic              mode4b,       // 4B/3B: 1 = 4 bits
    input  logic [3:0]        din,          // D0..D3
    input  logic              res_pin,      // RESET, active high
    output logic              vck,
    output logic [11:0]       snd,
    output logic              snd_sample,
    // save state
    input  logic [SS_AW-1:0]  ss_addr,
    input  logic [31:0]       ss_wdata,
    input  logic              ss_we,
    output logic [31:0]       ss_rdata,
    // observation-only bundle (P_VER_TAPS = 1); at 0 it is tied to zero
    output logic [11:0]       tap_pred,
    output logic [5:0]        tap_idx,
    output logic [10:0]       tap_scur,
    output logic [3:0]        tap_nib,
    output logic              tap_stb
);
    localparam int F_CORE = 0;
    localparam int F_TICK = ssf_core_n(1);

    logic [SS_WORDS-1:0]    ss_wsel;
    logic [SS_WORDS*32-1:0] ss_core, ss_tick, ss_all;
    always_comb ss_wsel = (P_SS && ss_we) ? (SS_WORDS'(1) << ss_addr) : '0;

    logic ld_stb, out_stb, core_rst;
    logic [TW-1:0] t_unused, tend_unused; logic ana_unused, anao_unused;
    logic [11:0] pred_w; logic [10:0] scur_w; logic [5:0] idx_w;
    logic [11:0] pcm_ch_unused; logic busy_unused;

    rmOKIADPCM_tick #(
        .P_VARIANT(V5205), .P_CEN_MULT(P_CEN_MULT), .P_SEL_HH(P_SEL_HH),
        .P5205_CAP_LAW(P5205_CAP_LAW), .P5205_CAP_T(P5205_CAP_T), .P5205_CAP_DEN(P5205_CAP_DEN),
        .P5205_OUT_LAW(P5205_OUT_LAW), .P5205_OUT_T(P5205_OUT_T), .P5205_OUT_DEN(P5205_OUT_DEN),
        .P_SS(P_SS), .P_SS_W(SS_W), .P_SS_F0(F_TICK), .P_SS_NW(SS_WORDS)
    ) u_tick (
        .clk, .cen, .rst, .res_pin, .sel, .ana_syn(1'b0),
        .vck, .ld_stb, .out_stb, .core_rst, .ana_stb(ana_unused), .ana_out_stb(anao_unused),
        .t_o(t_unused), .t_end_o(tend_unused),
        .ss_do(ss_tick), .ss_di(ss_wdata), .ss_wsel
    );

    rmOKIADPCM_core #(
        .P_VARIANT(V5205), .P_MODE(M_PIN), .P_MODE3_MAP(P_MODE3_MAP), .P_MODE3_SHIFT(P_MODE3_SHIFT),
        .P_OVF(P_OVF), .P_NCH(1), .P_SS(P_SS), .P_CH_INIT(1'b0),
        .P_RST_PRED(P_RST_PRED), .P_RST_FREEZE(P_RST_FREEZE), .P_OUT_RST(P_OUT_RST), .P_TBL_SRC(P_TBL_SRC),
        .P_SS_W(SS_W), .P_SS_F0(F_CORE), .P_SS_NW(SS_WORDS)
    ) u_core (
        .clk, .rst, .core_rst, .ld_stb, .ln_i(din), .ch_i(1'b0), .mode3_i(~mode4b),
        .out_stb, .ch_init_stb(1'b0), .init_idx_i(6'd0),
        .pcm_o(snd), .pcm_ch_o(pcm_ch_unused), .busy_o(busy_unused),
        .pred_o(pred_w), .s_cur_o(scur_w), .idx_o(idx_w),
        .ss_do(ss_core), .ss_di(ss_wdata), .ss_wsel
    );
    assign snd_sample = out_stb;

    // the only read point of the save state: one word per address
    assign ss_all = ss_core | ss_tick;
    always_comb begin
        ss_rdata = '0;
        for (int i = 0; i < SS_WORDS; i++) if (ss_addr == SS_AW'(i)) ss_rdata = ss_all[i*32 +: 32];
    end

    generate
        if (P_VER_TAPS) begin : g_taps
            assign tap_pred = pred_w; assign tap_idx = idx_w; assign tap_scur = scur_w;
            assign tap_nib = din; assign tap_stb = ld_stb;
        end else begin : g_notaps
            assign tap_pred = '0; assign tap_idx = '0; assign tap_scur = '0; assign tap_nib = '0; assign tap_stb = 1'b0;
        end
    endgenerate
    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_ok = ana_unused ^ anao_unused ^ (^t_unused) ^ (^tend_unused) ^ (^pcm_ch_unused) ^ busy_unused ^ (^pred_w) ^ (^scur_w) ^ (^idx_w);
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
