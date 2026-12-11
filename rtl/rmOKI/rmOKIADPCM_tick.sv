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
// rtl/rmOKIADPCM_tick.sv  -  timing wrapper and reset of MSM5205, MSM5218, MSM6585
//
// Phase counter on cen, REGISTERED VCK (SPECIFICATION section 1.4, section 6.2 rule 13),
// capture and output instants, two-stage synchroniser of the reset pin, and THE THREE
// RESET MACHINES, written edge by edge in docs/11 sections 2.5, 3.4, 4.5: they are three
// distinct generate branches, not a parameter.
//
// Timing convention (docs/11 sections 0.3 and 1.2): t = counter on cen, 0..T_END.
// The pin RISES on the cen in which t goes to 0 (cen && t == T_END) and FALLS on the cen
// in which t goes to T_FALL. An event "at t == K" of the specification is the cen that
// BRINGS t to K, that is cen && t == K-1 (for K = 0: cen && t == T_END): so the capture at
// T_FALL+6 falls exactly 6 T after the falling edge of the pin, as [87] p. 30 prints
// (15.6 us = 6 T). vck <= (t_next < T_FALL): the same clk edge as the combinational form (C14).
//
// The constants decoded from the frequency pins (T_END, T_FALL, T_CAP, T_OUT) are
// REGISTERED (docs/11 section 1.3): the compares of t are against registers, never against
// the pins. They are the only exception to the save state: they rebuild themselves.
// ---------------------------------------------------------------------------
module rmOKIADPCM_tick
    import rmOKIADPCM_pkg::*;
#(
    parameter variant_e      P_VARIANT          = V5205,     // V5205 / V5218 / V6585
    parameter int            P_CEN_MULT         = 1,         // 1, 2 (road B of the 6585)
    parameter sel_hh_e       P_SEL_HH           = STOP,      // 5205 / 5218: S1 = S2 = H [UNKNOWN]
    parameter cap_law_e      P5205_CAP_LAW      = FIXED,     // [UNKNOWN] docs/11 section 2.4
    parameter int            P5205_CAP_T        = 6,         // [COMPUTED] 15.6 us = 6 T
    parameter int            P5205_CAP_DEN      = 8,
    parameter cap_law_e      P5205_OUT_LAW      = FIXED,
    parameter int            P5205_OUT_T        = 2,         // [COMPUTED] 5.2 us = 2 T
    parameter int            P5205_OUT_DEN      = 24,
    parameter int            P6585_CAP_DEN      = 8,         // [READ] tVCK/8
    parameter rnd_e          P6585_CAP_RND      = FLOOR,     // [ASSUMED] 2.5 -> 2 at 32 kHz
    parameter int            P6585_OUT_T        = -1,        // -1 = T_FALL (default of the specification)
    parameter int            P6585_DIS_DLY      = 2,         // [ASSUMED] the figure draws two residual captures
    parameter rst_reassert_e P5218_RST_REASSERT = LATCH_SYM, // [UNKNOWN]
    parameter int            P5218_CAP_T        = 19,        // [READ] 49.5 us = 19 T
    parameter int            P5218_OUT_T        = 5,         // [READ] 13 us = 5 T
    parameter int            P5218_LATCH_T      = 3,         // [READ] 7.8 us = 3 T
    parameter int            P5218_ANA_SYNTH_T  = 22,        // [READ] 57.3 us = 22 T
    parameter bit            P_SS               = 1'b1,
    parameter ss_w_t         P_SS_W             = '0,
    parameter int            P_SS_F0            = 0,
    parameter int            P_SS_NW            = 1,
    // width of the phase counter: $clog2 of the maximum divider of the variant
    parameter  int DIV_MAX = ((P_VARIANT == V6585) ? 160 : 96) * P_CEN_MULT,
    parameter  int TW      = $clog2(DIV_MAX)
)(
    input  logic                  clk,
    input  logic                  cen,        // one pulse per period of fosc (x P_CEN_MULT)
    input  logic                  rst,        // host reset
    input  logic                  res_pin,    // the RESET pin of the chip (active high, asynchronous)
    input  logic [1:0]            sel,        // {S1, S2}
    input  logic                  ana_syn,    // 5218: level (already registered by the shell); elsewhere 0
    output logic                  vck,        // VCK pin, registered
    output logic                  ld_stb,     // capture of the nibble
    output logic                  out_stb,    // update of the output register
    output logic                  core_rst,   // internal reset (level) towards the core
    output logic                  ana_stb,    // 5218: start of the quantiser (1 T before ANA_SYNTH_T)
    output logic                  ana_out_stb,// 5218: the produced code goes to D0-D3 (at ANA_SYNTH_T)
    output logic [TW-1:0]         t_o,        // current phase (for the serial module)
    output logic [TW-1:0]         t_end_o,    // registered T_END (for the event at t == 0)
    output logic [P_SS_NW*32-1:0] ss_do,
    input  logic [31:0]           ss_di,
    input  logic [P_SS_NW-1:0]    ss_wsel
);
    // ------------------------------------------------------------------ guards
    generate
        if (P_VARIANT != V5205 && P_VARIANT != V5218 && P_VARIANT != V6585) begin : g_err_var
            // GUARD: rmOKIADPCM_tick: V5205, V5218, V6585 only
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P_CEN_MULT != 1 && P_CEN_MULT != 2) begin : g_err_mult
            // GUARD: rmOKIADPCM_tick: P_CEN_MULT admits 1 or 2
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P_VARIANT == V5205 && P5205_OUT_LAW == PROP && (64 % P5205_OUT_DEN) != 0) begin : g_err_prop
            // docs/11 section 2.4: with PROP and the divider 64 the value is not an integer (64/24): refused
            // GUARD: rmOKIADPCM_tick: P5205_OUT_LAW = PROP is not an integer on the divider 64
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P_VARIANT == V6585 && P6585_DIS_DLY != 1 && P6585_DIS_DLY != 2) begin : g_err_dis
            // GUARD: rmOKIADPCM_tick: P6585_DIS_DLY admits 1 or 2
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
    endgenerate

    // ------------------------------------------------------------------ synchroniser of the pin (docs/11 section 1.1)
    logic res_q1, res_q2;
    wire  res_pin_s = res_q2;

    // ------------------------------------------------------------------ REGISTERED decoding of the pins
    // The functions give the divider in periods T (0 = counter stopped, STOP).
    function automatic int div_of(input logic [1:0] s);
        case (P_VARIANT)
            V6585:   return div_6585(s) * P_CEN_MULT;
            default: return div_5205(s, P_SEL_HH) * P_CEN_MULT;
        endcase
    endfunction
    function automatic int cap_of(input int d);   // capture instant in T (from the rising edge)
        case (P_VARIANT)
            V5205:   return d/2 + ((P5205_CAP_LAW == FIXED) ? P5205_CAP_T * P_CEN_MULT : d / P5205_CAP_DEN);
            V6585:   return (P6585_CAP_RND == FLOOR) ? d / P6585_CAP_DEN : (d + P6585_CAP_DEN - 1) / P6585_CAP_DEN;
            default: return P5218_CAP_T * P_CEN_MULT;
        endcase
    endfunction
    function automatic int out_of(input int d);   // output instant in T (from the rising edge)
        case (P_VARIANT)
            V5205:   return d/2 + ((P5205_OUT_LAW == FIXED) ? P5205_OUT_T * P_CEN_MULT : d / P5205_OUT_DEN);
            V6585:   return (P6585_OUT_T < 0) ? d/2 : P6585_OUT_T * P_CEN_MULT;
            default: return P5218_OUT_T * P_CEN_MULT;
        endcase
    endfunction
    // event "at t == K" = the cen that brings t to K: compare against K-1 (K = 0: against T_END)
    function automatic logic [TW-1:0] km1(input int k, input logic [TW-1:0] tend);
        return (k == 0) ? tend : TW'(k - 1);
    endfunction

    logic [TW-1:0] t_end_r, t_fall_r, t_cap_r, t_out_r;   // registered constants (NOT in the save state)
    logic          stop_r;                                 // 1 = S1 = S2 = H with STOP: counter stopped
    wire signed [31:0] div_w = div_of(sel);
    always_ff @(posedge clk) begin
        if (rst || cen) begin
            stop_r   <= (div_w == 0);
            t_end_r  <= (div_w == 0) ? '0 : TW'(div_w - 1);
            t_fall_r <= km1(div_w / 2, TW'(div_w - 1));
            t_cap_r  <= km1(cap_of(div_w), TW'(div_w - 1));
            t_out_r  <= km1(out_of(div_w), TW'(div_w - 1));
        end
    end

    // ------------------------------------------------------------------ phase counter and VCK
    logic [TW-1:0] t;
    wire           adv    = cen & ~stop_r;
    wire [TW-1:0]  t_next = (t == t_end_r) ? '0 : t + 1'b1;
    wire           ev_rise = adv & (t == t_end_r);      // the cen on which the pin rises (t -> 0)
    wire           ev_fall = adv & (t == t_fall_r);     // the cen on which the pin falls (t -> T_FALL)
    wire           ev_cap  = adv & (t == t_cap_r);
    wire           ev_out  = adv & (t == t_out_r);
    assign t_o     = t;
    assign t_end_o = t_end_r;

    // ------------------------------------------------------------------ save state: positions
    function automatic int fpos(input int f); return ss_pos(P_SS_W, P_SS_F0 + f); endfunction
    function automatic logic ss_we_f(input int p); return P_SS ? ss_wsel[p / 32] : 1'b0; endfunction
    wire ss_any = P_SS & (|ss_wsel);

    // the internal reset (level) is common; the other registers live inside the branch of their machine
    logic irst;

    // field 0 = t, 1 = vck: common to the three branches
    localparam int P_T   = fpos(0);
    localparam int P_VCK = fpos(1);
    always_ff @(posedge clk) begin
        if (rst) begin
            t <= '0; vck <= 1'b1;
        end else if (ss_any) begin
            if (ss_we_f(P_T))   t   <= ss_di[(P_T   % 32) +: TW];
            if (ss_we_f(P_VCK)) vck <= ss_di[(P_VCK % 32) +: 1];
        end else if (adv) begin
            t   <= t_next;
            vck <= (t_next < (t_fall_r + 1'b1));   // load law: high for DIV/2 T (docs/11 section 1.2)
        end
    end
    // (t_fall_r holds T_FALL-1; "t_next < T_FALL" is "t_next < t_fall_r + 1")

    generate
        // ================================================================ MSM5205 (docs/11 section 2.5)
        if (P_VARIANT == V5205) begin : g_5205
            localparam int P_WIN = fpos(2), P_IRST = fpos(3), P_PEND = fpos(4), P_PIND = fpos(5), P_RQ = fpos(6);
            logic win_ok, rst_pend, pin_d;
            wire pin_rise = res_pin_s & ~pin_d;
            always_ff @(posedge clk) begin
                if (rst) begin
                    res_q1 <= 1'b0; res_q2 <= 1'b0;
                    win_ok <= 1'b0; irst <= 1'b1; rst_pend <= 1'b0; pin_d <= 1'b0;
                end else if (ss_any) begin
                    if (ss_we_f(P_WIN))  win_ok   <= ss_di[(P_WIN  % 32) +: 1];
                    if (ss_we_f(P_IRST)) irst     <= ss_di[(P_IRST % 32) +: 1];
                    if (ss_we_f(P_PEND)) rst_pend <= ss_di[(P_PEND % 32) +: 1];
                    if (ss_we_f(P_PIND)) pin_d    <= ss_di[(P_PIND % 32) +: 1];
                    if (ss_we_f(P_RQ))   {res_q2, res_q1} <= ss_di[(P_RQ % 32) +: 2];
                end else begin
                    res_q1 <= res_pin; res_q2 <= res_q1;                       // every clk cycle, NOT on cen
                    if (adv) begin
                        pin_d <= res_pin_s;
                        if (pin_rise) rst_pend <= 1'b1;                        // rising edge of the pin
                        if (ev_rise)  win_ok <= ~irst;                         // t == 0: valid window
                        if (ev_fall) begin                                     // t == T_FALL: falling edge of VCK
                            if (irst) begin
                                if (!res_pin_s) irst <= 1'b0;                  // R3: release at the 1st falling edge
                            end else if (rst_pend) begin
                                rst_pend <= 1'b0;                              // R4: the 1st falling edge passes without effect
                            end else if (res_pin_s && !pin_rise) begin
                                irst <= 1'b1;                                  // R4: reassertion at the 2nd falling edge
                            end
                        end
                    end
                end
            end
            assign ld_stb   = ev_cap & win_ok & ~irst;                         // R5, R6
            assign out_stb  = ev_out & ~irst;                                  // R7
            assign core_rst = irst;
            assign ana_stb = 1'b0; assign ana_out_stb = 1'b0;
            /* verilator lint_off UNUSEDSIGNAL */
            wire ana_unused = ana_syn;
            /* verilator lint_on UNUSEDSIGNAL */
            if (P_SS) begin : g_ss
                always_comb begin
                    ss_do = '0;
                    ss_do[P_T +: TW] = t;       ss_do[P_VCK +: 1] = vck;
                    ss_do[P_WIN +: 1] = win_ok; ss_do[P_IRST +: 1] = irst;
                    ss_do[P_PEND +: 1] = rst_pend; ss_do[P_PIND +: 1] = pin_d;
                    ss_do[P_RQ +: 2] = {res_q2, res_q1};
                end
            end else begin : g_nss
                assign ss_do = '0;
            end
        end
        // ================================================================ MSM6585 (docs/11 section 4.5)
        else if (P_VARIANT == V6585) begin : g_6585
            localparam int P_WIN = fpos(2), P_IRST = fpos(3), P_DIS = fpos(4), P_RQ = fpos(5);
            logic win_ok, dis_pend;
            /* verilator lint_off UNUSEDSIGNAL */
            wire ev_unused = ev_fall;                // the 6585 does everything at the rising edge of VCK
            /* verilator lint_on UNUSEDSIGNAL */
            always_ff @(posedge clk) begin
                if (rst) begin
                    res_q1 <= 1'b0; res_q2 <= 1'b0;
                    win_ok <= 1'b0; irst <= 1'b1; dis_pend <= 1'b0;
                end else if (ss_any) begin
                    if (ss_we_f(P_WIN))  win_ok   <= ss_di[(P_WIN  % 32) +: 1];
                    if (ss_we_f(P_IRST)) irst     <= ss_di[(P_IRST % 32) +: 1];
                    if (ss_we_f(P_DIS))  dis_pend <= ss_di[(P_DIS  % 32) +: 1];
                    if (ss_we_f(P_RQ))   {res_q2, res_q1} <= ss_di[(P_RQ % 32) +: 2];
                end else begin
                    res_q1 <= res_pin; res_q2 <= res_q1;
                    if (ev_rise) begin                                         // everything at the RISING edge of VCK
                        win_ok <= ~irst;                                       // PREVIOUS value of irst
                        if (!res_pin_s) begin
                            irst <= 1'b0; dis_pend <= 1'b0;                    // release
                        end else if (P6585_DIS_DLY == 1) begin
                            irst <= 1'b1;
                        end else if (!irst && !dis_pend) begin
                            dis_pend <= 1'b1;                                  // first rising edge with the pin high
                        end else if (dis_pend) begin
                            irst <= 1'b1;                                      // second rising edge: disable
                        end
                    end
                end
            end
            assign ld_stb   = ev_cap & win_ok & ~irst;
            assign out_stb  = ev_out & ~irst;
            assign core_rst = irst;
            assign ana_stb = 1'b0; assign ana_out_stb = 1'b0;
            /* verilator lint_off UNUSEDSIGNAL */
            wire ana_unused = ana_syn;
            /* verilator lint_on UNUSEDSIGNAL */
            if (P_SS) begin : g_ss
                always_comb begin
                    ss_do = '0;
                    ss_do[P_T +: TW] = t;       ss_do[P_VCK +: 1] = vck;
                    ss_do[P_WIN +: 1] = win_ok; ss_do[P_IRST +: 1] = irst;
                    ss_do[P_DIS +: 1] = dis_pend;
                    ss_do[P_RQ +: 2] = {res_q2, res_q1};
                end
            end else begin : g_nss
                assign ss_do = '0;
            end
        end
        // ================================================================ MSM5218 (docs/11 section 3.4)
        else begin : g_5218
            localparam int P_IRST = fpos(2), P_LAT = fpos(3), P_RQ = fpos(4);
            logic rst_lat;
            /* verilator lint_off UNUSEDSIGNAL */
            wire ev_unused = ev_rise ^ ev_fall;      // the 5218 has no events at the falling edge: everything starts from the rising one
            /* verilator lint_on UNUSEDSIGNAL */
            wire ev_latch = adv & (t == km1(P5218_LATCH_T * P_CEN_MULT, t_end_r));            // latch pulse, every period
            wire ev_ana   = adv & (t == km1((P5218_ANA_SYNTH_T - 1) * P_CEN_MULT, t_end_r));  // one T before 22
            wire ev_anao  = adv & (t == km1(P5218_ANA_SYNTH_T * P_CEN_MULT, t_end_r));        // t == 22
            always_ff @(posedge clk) begin
                if (rst) begin
                    res_q1 <= 1'b0; res_q2 <= 1'b0; irst <= 1'b1; rst_lat <= 1'b1;
                end else if (ss_any) begin
                    if (ss_we_f(P_IRST)) irst    <= ss_di[(P_IRST % 32) +: 1];
                    if (ss_we_f(P_LAT))  rst_lat <= ss_di[(P_LAT  % 32) +: 1];
                    if (ss_we_f(P_RQ))   {res_q2, res_q1} <= ss_di[(P_RQ % 32) +: 2];
                end else begin
                    res_q1 <= res_pin; res_q2 <= res_q1;
                    if (ev_latch) begin
                        rst_lat <= res_pin_s;                                  // "strobed into the internal reset latch"
                        if (P5218_RST_REASSERT == LATCH_SYM) irst <= res_pin_s; // symmetric [ASSUMED]
                        else if (!res_pin_s)                 irst <= 1'b0;
                    end
                    if (P5218_RST_REASSERT == PIN_DIRECT && adv && res_pin_s) irst <= 1'b1;
                end
            end
            // synthesis only: capture at 19 T; analysis with synthesis: the produced code is consumed at 22 T
            assign ld_stb      = ~irst & (ana_syn ? ev_anao : ev_cap);
            assign out_stb     = ev_out & ~irst;
            assign core_rst    = irst;
            assign ana_stb     = ev_ana  & ~irst & ana_syn;
            assign ana_out_stb = ev_anao & ~irst & ana_syn;
            if (P_SS) begin : g_ss
                always_comb begin
                    ss_do = '0;
                    ss_do[P_T +: TW] = t;      ss_do[P_VCK +: 1] = vck;
                    ss_do[P_IRST +: 1] = irst; ss_do[P_LAT +: 1] = rst_lat;
                    ss_do[P_RQ +: 2] = {res_q2, res_q1};
                end
            end else begin : g_nss
                assign ss_do = '0;
            end
        end
    endgenerate

endmodule
