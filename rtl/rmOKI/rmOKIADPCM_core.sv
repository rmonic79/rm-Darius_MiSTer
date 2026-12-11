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
// rtl/rmOKIADPCM_core.sv  -  ADPCM core  rmOKIADPCM_core  (common to the five variants)
//
// 12-bit predictor, step register s_cur (it holds S = 4D), sequencer of NINE
// micro-steps on ONE shared adder, an adder of its own at 7 bits for the index,
// overflow law P_OVF, save state without a shadow register.
//
// Law of the sample [MEASURED] docs/06, confirmed by docs/07:
//     q    = B2*S + B1*(S>>1) + B0*(S>>2) + (S>>3)      every term truncated on its own
//     X(n) = ovf( X(n-1) + (B3 ? -q : +q) )
//     i'   = clamp( i + P_IDX_DELTA[{B2,B1,B0}], 0, 48 )
// The printed factor "(-1 x B3)" ([87] p. 11) is read as (-1)^B3 [INTERPRETATION]:
// evidence in [94] p. 46 (0000 rises, 1000 falls) and [87] p. 139 / [94] p. 467
// ("Sign bit = 1: waveform descending; 0: ascending").
//
// ---------------------------------------------------------------------------
// SHAPE OF THE CONE, redone on 2026-09-29 FROM THE TIMING REPORT, not from guesses.
// ---------------------------------------------------------------------------
// Starting measurement (m5205, Quartus 17, Slow 1100mV -40C, period 10.417 ns): the
// worst path went from s_cur / from the mode pin ALL THE WAY to pred in one clock,
// 8.031 ns of data delay and slack 1.878. Breakdown read from the report, not estimated:
//     sh3            1.107 ns   (mux of the base: 3-bit / 4-bit mode)
//     Mux21~0        1.886 ns   (mux of the second operand on st, first level)
//     Mux21~1        1.071 ns   (second level)
//     adder          1.780 ns   (arithmetic LUT + carry generation)
//     chain          0.490 ns
//     route to pred  1.697 ns
// That is, THREE levels of mux sat in the same clock as the 15-bit adder. On this
// chip a level of logic costs about 1.3-1.6 ns (LUT + route), and between the capture
// of a nibble and the output of its sample there are THOUSANDS of clocks: splitting
// costs nothing in real time. Therefore:
//
//  1. the STEP is pre-shifted once (sh_q): with sh_q the four terms are sh_q>>3, >>2,
//     >>1, >>0 in BOTH modes, so the mux of the second operand has FOUR ways and sits
//     in ONE LUT level. The mode pin leaves the cone of the adder.
//     [COMPUTED] (2S)>>k = floor(2S/2^k) = floor(S/2^(k-1)): identical TERM BY TERM to
//     the previous writing. No sample changes.
//  2. the second operand is REGISTERED (opb_q): the adder sees two registers, not a
//     mux. The term that is off does not go through a zero way of the mux but through
//     the CLEARING of the register (gq), which is a control input and not a data one:
//     the mux stays at four ways and one level.
//  3. acc is the ONLY destination register of the adder, in the micro-step that adds
//     to the predictor too: the fitter packs it in the same ALMs as the adder (measured:
//     acc[0] in LABCELL_X10_Y36, adder in X10_Y36), and the long route to pred leaves
//     the clock of the adder. pred is written ONE micro-step later, from acc, with the
//     overflow law applied to registers.
//  4. the index offset is registered (dlt_q), the index sum is registered (ixs_q) and
//     the clamp at the two ends is a micro-step of its own: none of the three pieces
//     sits in the same clock as the other two.
//  5. the micro-step that adds to the predictor is marked by a REGISTER (s5_q), not by
//     a decoding of st: the selection of the operands reaches the adder from a register,
//     without a decoding level in between.
//
// Paths that remain, by construction:
//   s_cur -> mux of the base             -> sh_q     1 level
//   sh_q  -> four-way mux (kq)           -> opb_q    1 level
//   acc/pred + opb_q -> adder            -> acc      0 levels plus the adder
//   acc   -> overflow law                -> pred     0 levels (WRAP) / 1 (SAT, MSB)
//   idx   -> 7-bit adder                 -> ixs_q    0 levels plus the adder
//   ixs_q -> clamp at the two ends       -> idx      1-2 levels
//   idx   -> step ROM (49 x 11)          -> s_cur    1 level
//
// PRICE IN REAL TIME: nine micro-steps instead of seven, that is TWO clocks more per
// sample on a sampling period of thousands of clocks (12,000 at 8 kHz with clk at 96
// MHz). The 6295, which gave the core a fixed window of eight clocks inside the turn,
// widens it to eleven (rmOKI_6295_voice).
//
// PIPELINE REGISTERS OUTSIDE THE SAVE STATE, declared: sh_q, opb_q, kq, gq, s5_q,
// dlt_q, ixs_q, up_q, down_q are NOT in the save-state map. They are transients INSIDE
// the computation of a sample and are reloaded in the micro-steps S_SH..S_SUM before
// being read, like iram_q and we_r of the stand-alone 6258 that the delivery already
// declares outside the map. The same condition the gate I8 uses holds: the image is
// taken and put back with the machine still (st = 0). The map changes by ONE bit: the
// field st goes from 3 to 4 bits (nine states).
//
// No '*' operator in any branch (DSP = 0 structurally). No array without an attribute
// (M10K = 0 by construction): the step ROM is ONE, romstyle = "logic".
//
// Ports: unified names of SPECIFICATION section 1.4. The ports ch_i, mode3_i,
// ch_init_stb, init_idx_i always exist in the list (a port cannot be generated) but the
// logic that uses them is inside generate: with the parameter off they are unread wires.
// ---------------------------------------------------------------------------
module rmOKIADPCM_core
    import rmOKIADPCM_pkg::*;
#(
    parameter variant_e      P_VARIANT          = V5205,
    parameter mode_e         P_MODE             = dflt_mode(P_VARIANT),        // M4 / M3 / M_PIN
    parameter mode3_map_e    P_MODE3_MAP        = dflt_mode3_map(P_VARIANT),   // HIGH / LOW  [UNKNOWN]
    parameter int            P_MODE3_SHIFT      = -1,                          // [ASSUMED] base lowered by one
    parameter bit            P_SIGNED           = 1'b0,                        // 0 = natural binary
    parameter ovf_e          P_OVF              = dflt_ovf(P_VARIANT),
    parameter int            P_NCH              = dflt_nch(P_VARIANT),         // 1 or 4
    parameter bit            P_D_REG            = 1'b1,                        // only 1 realised (timing)
    parameter bit            P_SS               = 1'b1,
    parameter bit            P_CH_INIT          = dflt_ch_init(P_VARIANT),
    parameter phrase_reset_e P_CH_INIT_LAW      = CENTRO_E_INDICE,             // what ch_init_stb loads
    parameter bit            P_CH_INIT_IDX_PORT = 1'b0,                        // 1: the initial index comes from init_idx_i (6258, P0-P4)
    parameter logic [11:0]   P_RST_PRED         = P_RST_PRED_DFLT,             // [COMPUTED] 2048
    parameter bit            P_RST_FREEZE       = 1'b0,                        // [UNKNOWN] 0 = clears
    parameter out_rst_e      P_OUT_RST          = MIDSCALE,
    parameter tbl_src_e      P_TBL_SRC          = TBL_MEAS,
    // save state: list of the widths of the shell, index of the first field of the core, total words
    parameter ss_w_t         P_SS_W             = '0,
    parameter int            P_SS_F0            = 0,
    parameter int            P_SS_NW            = 1,
    // derived widths (SPECIFICATION section 3.1: never written by hand by the caller)
    parameter  int W_ACC = w_acc_of(P_MODE),
    parameter  int W_SUM = w_sum_of(P_MODE),
    parameter  int CHW   = chw_of(P_NCH),
    parameter  int CHW_P = (P_NCH > 1) ? CHW : 1
)(
    input  logic                  clk,
    input  logic                  rst,          // host reset: power-up values, always
    input  logic                  core_rst,     // internal reset of the chip (level), from the reset machine of the surrounding logic
    input  logic                  ld_stb,       // capture: 1 clk cycle
    input  logic [3:0]            ln_i,         // ADPCM code as it arrives from the pins: {B3,B2,B1,B0}
    input  logic [CHW_P-1:0]      ch_i,         // channel (P_NCH > 1 only)
    input  logic                  mode3_i,      // level of the 4B/3B pin: 1 = 3 bits (M_PIN only)
    input  logic                  out_stb,      // output: pcm_r[ch] <= pred[ch]
    input  logic                  ch_init_stb,  // phrase start / recentring (P_CH_INIT only)
    input  logic [5:0]            init_idx_i,   // initial index (P_CH_INIT_IDX_PORT only)
    output logic [11:0]           pcm_o,        // output register of the channel in turn
    output logic [12*P_NCH-1:0]   pcm_ch_o,     // all the output registers side by side
    output logic                  busy_o,       // high in S_SH..S_WR
    output logic [11:0]           pred_o,       // wires: predictor of the channel in turn (quantiser, P_VER_TAPS)
    output logic [10:0]           s_cur_o,      // wires: step in force of the channel in turn (quantiser, P_VER_TAPS)
    output logic [5:0]            idx_o,        // wires: index of the channel in turn (P_VER_TAPS)
    output logic [P_SS_NW*32-1:0] ss_do,        // save state, flat vector (wires only)
    input  logic [31:0]           ss_di,        // = ss_wdata of the shell, wires only
    input  logic [P_SS_NW-1:0]    ss_wsel       // one-hot per word
);

    `include "rmOKIADPCM_steps.svh"

    // ------------------------------------------------------------------ the nine micro-steps
    // S_IDLE  waiting for ld_stb: the canonical code, the channel and the mode are registered
    // S_SH    sh_q  = step pre-shifted for the mode ; dlt_q = index offset
    // S_T1    opb_q = first term  (sh_q >> 3, always active: it is the half step)
    // S_A1    acc  += first term  ; opb_q = second term (>>2, active if m[0])
    // S_A2    acc  += second      ; opb_q = third       (>>1, active if m[1])
    // S_A3    acc  += third       ; opb_q = fourth      (>>0, active if m[2]) ; ixs_q = idx + dlt_q
    // S_A4    acc  += fourth      ; idx   = clamp(ixs_q) ; s5_q = 1
    // S_SUM   acc   = pred +- acc ; up_q / down_q = overflow
    // S_WR    pred  = ovf(acc)    ; s_cur = ROM[idx]
    localparam logic [3:0] S_IDLE = 4'd0, S_SH  = 4'd1, S_T1  = 4'd2,
                           S_A1   = 4'd3, S_A2  = 4'd4, S_A3  = 4'd5,
                           S_A4   = 4'd6, S_SUM = 4'd7, S_WR  = 4'd8;

    // ------------------------------------------------------------------ guards
    generate
        if (P_D_REG != 1'b1) begin : g_err_dreg
            // GUARD: rmOKIADPCM_core: P_D_REG = 0 is not realised: the ROM would enter the cone of the adder (priority 1)
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P_NCH != 1 && P_NCH != 4) begin : g_err_nch
            // GUARD: rmOKIADPCM_core: P_NCH must be 1 or 4
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P_MODE3_SHIFT != -1 && P_MODE3_SHIFT != 0) begin : g_err_shift
            // GUARD: rmOKIADPCM_core: P_MODE3_SHIFT admits only -1 and 0
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (!rm_steps_ok()) begin : g_err_tbl
            // GUARD: rmOKIADPCM_core: the step table has been altered (SPECIFICATION section 5 step 1)
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
`ifndef RM_BANCO
        // Guard 1 (SPECIFICATION section 3.7): the degenerate table is not compiled for hardware.
        if (P_TBL_SRC != TBL_MEAS) begin : g_tbl_illegale
            // GUARD: rmOKIADPCM_core: P_TBL_SRC must be TBL_MEAS outside the bench (define RM_BANCO in the bench only)
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
`endif
    endgenerate
`ifndef SYNTHESIS
    initial begin
`ifndef RM_BANCO
        if (P_TBL_SRC != TBL_MEAS) $fatal(1, "P_TBL_SRC = TBL_FLAT is forbidden outside the bench: SPECIFICATION section 3.7");
`endif
        if (!rm_steps_ok()) $fatal(1, "step table altered");
    end
`endif

    // ------------------------------------------------------------------ tables (ONE ROM only)
    function automatic logic [P_STEP_W-1:0] step_of(input logic [IXW-1:0] i);
        if (P_TBL_SRC == TBL_MEAS) return P_STEP_TBL_MEAS[i];
        else                       return P_STEP_TBL_FLAT[i];
    endfunction
    function automatic logic signed [4:0] delta_of(input logic [2:0] mm);
        if (P_TBL_SRC == TBL_MEAS) return P_IDX_DELTA_MEAS[mm];
        else                       return P_IDX_DELTA_FLAT[mm];
    endfunction
    localparam logic [P_STEP_W-1:0] S_RST = step_of(IXW'(P_RST_IDX));   // 16: reset constant of s_cur

    // ------------------------------------------------------------------ state registers
    (* ramstyle = "logic" *) logic [11:0]         pred  [0:P_NCH-1];
    (* ramstyle = "logic" *) logic [IXW-1:0]      idx   [0:P_NCH-1];
    (* ramstyle = "logic" *) logic [P_STEP_W-1:0] s_cur [0:P_NCH-1];
    (* ramstyle = "logic" *) logic [11:0]         pcm_r [0:P_NCH-1];
    logic [W_ACC-1:0] acc;       // accumulator: |q| in the steps A1..A4, pred +- q in the step SUM
    logic [3:0]       lc_r;      // canonical code {sgn, m2, m1, m0}: lc_r[3] IS the sign
    logic [CHW_P-1:0] ch_r;      // channel in turn (a register only with P_NCH > 1)
    logic [3:0]       st;        // S_IDLE .. S_WR (nine states)
    wire              ss_any = P_SS & (|ss_wsel);   // save-state write in progress: machine still

    // registers of the arithmetic pipeline (outside the save-state map: see the header)
    logic        mode3_r;        // mode sampled at the CAPTURE of the nibble
    logic [11:0] sh_q;           // step pre-shifted for the mode
    logic [1:0]  kq;             // shift of the NEXT term: 3, 2, 1, 0
    logic        gq;             // the NEXT term is active (magnitude bit)
    logic [11:0] opb_q;          // the term, registered
    logic        s5_q;           // high in the micro-step that adds to the predictor

    wire [2:0] m   = lc_r[2:0];
    wire       neg = lc_r[3];

    // ------------------------------------------------------------------ 3-bit mode (SPECIFICATION section 0.6)
    logic mode3;
    generate
        if (P_MODE == M3)         begin : g_m3   assign mode3 = 1'b1;    end
        else if (P_MODE == M_PIN) begin : g_mpin assign mode3 = mode3_i; end
        else                      begin : g_m4
            assign mode3 = 1'b0;
            /* verilator lint_off UNUSEDSIGNAL */
            wire m3_unused = mode3_i;                       // M4: the pin does not exist on the variant
            /* verilator lint_on UNUSEDSIGNAL */
        end
    endgenerate
    localparam bit MODE3_SYNTH = (P_MODE != M4);            // the 3-bit mode is synthesised
    localparam bit BASE_M1     = (P_MODE3_SHIFT == -1);     // base = -1 in the 3-bit mode

    // canonical code from the code at the pins (docs/10 section 2.2), zero cost with a constant mode
    logic [3:0] lc_in;
    always_comb begin
        if (MODE3_SYNTH && mode3) begin
            if (P_MODE3_MAP == HIGH) lc_in = {ln_i[3], ln_i[2], ln_i[1], 1'b0};   // [READ] 5205: D0 to ground
            else                     lc_in = {ln_i[2], 1'b0, ln_i[1], ln_i[0]};   // [READ] 6258: {B2 sign, B1, B0}
        end else begin
            lc_in = ln_i;
        end
    end

    // ------------------------------------------------------------------ channel in turn
    generate
        if (P_NCH > 1) begin : g_chr
            localparam int PCH = ss_pos(P_SS_W, P_SS_F0 + 4 * P_NCH + 2);
            always_ff @(posedge clk) begin
                if (rst)                             ch_r <= '0;
                else if (ss_any) begin if (ss_wsel[PCH / 32]) ch_r <= ss_di[(PCH % 32) +: CHW_P]; end
                else if (core_rst)                   ch_r <= '0;
                else if (ld_stb && st == S_IDLE)     ch_r <= ch_i;
            end
        end else begin : g_nochr
            assign ch_r = 1'b0;
        end
    endgenerate
    wire [CHW_P-1:0] chw = (P_NCH > 1) ? ch_r : '0;     // read index (a wire with one channel)

    wire [P_STEP_W-1:0] s_now    = s_cur[chw];
    wire [11:0]         pred_now = pred[chw];

    // ------------------------------------------------------------------ pre-shifted step and term
    // sh_q = S in the 4-bit mode, 2S in the 3-bit mode with base = -1 (P_MODE3_SHIFT = -1).
    // The four terms are always sh_q >> 3, >> 2, >> 1, >> 0: a FOUR-way mux, ONE level.
    //   4-bit mode: S>>3, S>>2, S>>1, S
    //   3-bit mode: (2S)>>3 = S>>2, (2S)>>2 = S>>1, (2S)>>1 = S, 2S      [COMPUTED] identical per term
    wire [11:0] sh_pre = (MODE3_SYNTH && BASE_M1 && mode3_r) ? {s_now, 1'b0} : {1'b0, s_now};
    wire [11:0] term   = sh_q >> kq;     // ONE level: four ways, selection from a REGISTER

    // ------------------------------------------------------------------ the shared adder (W_SUM bits)
    // A: acc in the accumulation micro-steps, the predictor in the sum micro-step.
    // B: the REGISTERED term, or acc with the sign applied (two's complement: ~acc + neg).
    // The high bits are extended with neg, NOT with zero: acc is unsigned, and with the zero extension
    // pred = 0, acc = 2, neg = 1 would give sum = 8190 instead of -2 (SPECIFICATION section 0.2.1, table S5).
    // The selection comes from the REGISTER s5_q, not from a decoding of st: for every bit the function of
    // the A side has 3 inputs (acc, pred, s5_q) and the one of the B side has 4 (opb_q, acc, neg, s5_q),
    // that is both fit in the LUTs of the adder in arithmetic mode. No extra level.
    logic [W_SUM-1:0] opa, opb, sum;
    logic             cin;
    always_comb begin
        opa = s5_q ? (P_SIGNED ? W_SUM'($signed(pred_now)) : W_SUM'(pred_now)) : W_SUM'(acc);
        opb = s5_q ? {{(W_SUM-W_ACC){neg}}, (neg ? ~acc : acc)} : W_SUM'(opb_q);
        cin = s5_q & neg;
        sum = opa + opb + W_SUM'(cin);
    end

    // ------------------------------------------------------------------ overflow law (docs/10 section 6.2)
    // It applies to acc, which in the micro-step S_WR holds the sum with the predictor: the corrector does
    // NOT sit in the same clock as the adder. The two overflow detectors read the sum at full width and
    // are registered in the micro-step S_SUM.
    logic [11:0] pred_new;
    generate
        if (P_OVF == WRAP) begin : g_wrap
            // [READ] [87] p. 30: "MSM5205 returns to 'all bits zero'": mod 4096, no detector.
            // The high bits of the sum are not read: it is the law, not an omission.
            /* verilator lint_off UNUSEDSIGNAL */
            wire [W_SUM-13:0] sum_hi_unused = sum[W_SUM-1:12];
            /* verilator lint_on UNUSEDSIGNAL */
            assign pred_new = acc[11:0];
        end else begin : g_prot
            logic up_w, down_w, up_q, down_q;
            if (P_SIGNED == 1'b0) begin : g_u
                assign up_w   = ~sum[W_SUM-1] & (|sum[W_SUM-2:12]);   // sum > 4095
                assign down_w =  sum[W_SUM-1];                        // sum < 0
            end else begin : g_s
                assign up_w   = ~sum[W_SUM-1] & (|sum[W_SUM-2:11]);   // sum > 2047
                assign down_w =  sum[W_SUM-1] & ~(&sum[W_SUM-2:11]);  // sum < -2048
            end
            always_ff @(posedge clk) begin
                if (rst)              begin up_q <= 1'b0; down_q <= 1'b0;   end
                else if (st == S_SUM) begin up_q <= up_w; down_q <= down_w; end
            end
            if (P_OVF == SAT) begin : g_sat
                // "saturates" is NOT a word of the manufacturer: an admitted value, never the default of the core
                assign pred_new = up_q   ? (P_SIGNED ? 12'h7FF : 12'hFFF)
                                : down_q ? (P_SIGNED ? 12'h800 : 12'h000)
                                :          acc[11:0];
            end else begin : g_msb
                // [INTERPRETATION] [87] p. 30: "catched and re-routed as the MSB": the overflow upwards
                // re-enters the upper half; the lower half is the mirror [ASSUMED]
                assign pred_new = up_q   ? {1'b1, acc[10:0]}
                                : down_q ? {1'b0, acc[10:0]}
                                :          acc[11:0];
            end
        end
    endgenerate

    // ------------------------------------------------------------------ index: an adder of ITS OWN at 7 bits
    // Three pieces, three clocks: the ROM of the offsets ends in dlt_q (S_SH), the sum ends in ixs_q
    // (S_A3), the clamp at the two ends writes idx (S_A4). None of the three is in line with the others.
    (* romstyle = "logic" *) logic signed [4:0] dlt;
    always_comb dlt = delta_of(m);
    logic signed [4:0]   dlt_q;
    logic signed [IXW:0] ixs_q;
    wire  signed [IXW:0] dlt_ext = {{(IXW+1-5){dlt_q[4]}}, dlt_q};
    wire  signed [IXW:0] ixs_w   = $signed({1'b0, idx[chw]}) + dlt_ext;
    logic [IXW-1:0]      idx_next;
    always_comb begin
        if (P_IDX_CLAMP) begin
            if (ixs_q < 0)                                 idx_next = '0;                   // held at 0  [COMPUTED]
            else if (ixs_q > $signed((IXW+1)'(P_NSTEP-1))) idx_next = IXW'(P_NSTEP-1);      // held at 48 [MEASURED]
            else                                           idx_next = ixs_q[IXW-1:0];
        end else begin
            idx_next = ixs_q[IXW-1:0];                     // "wraps" branch: admitted value, not used
        end
    end

    // ------------------------------------------------------------------ step ROM: ONE only, read from the REGISTER idx
    logic [IXW-1:0] rom_addr;
    generate
        if (P_CH_INIT && P_CH_INIT_IDX_PORT && P_CH_INIT_LAW == CENTRO_E_INDICE) begin : g_rom_mux
            // 6258: at the start s_cur is loaded from the same ROM at the initial index of the command.
            // A 2:1 mux on the address: the path stays at 2 levels, without a chain.
            assign rom_addr = ch_init_stb ? init_idx_i : idx[chw];
        end else begin : g_rom_direct
            assign rom_addr = idx[chw];
        end
    endgenerate
    (* romstyle = "logic" *) logic [P_STEP_W-1:0] rom_q;
    always_comb rom_q = step_of(rom_addr);

    // ------------------------------------------------------------------ initial index for ch_init
    logic [IXW-1:0] init_idx;
    generate
        if (P_CH_INIT_IDX_PORT) begin : g_ii_port assign init_idx = init_idx_i;           end
        else                    begin : g_ii_cst
            assign init_idx = IXW'(P_RST_IDX);
            /* verilator lint_off UNUSEDSIGNAL */
            wire ii_unused = ^init_idx_i;
            /* verilator lint_on UNUSEDSIGNAL */
        end
    endgenerate
    wire ch_init = P_CH_INIT && (P_CH_INIT_LAW != PROSEGUE) ? ch_init_stb : 1'b0;
    wire ch_init_idx = ch_init && (P_CH_INIT_LAW == CENTRO_E_INDICE);

    // ------------------------------------------------------------------ save state: positions of the fields
    function automatic int fpos(input int f); return ss_pos(P_SS_W, P_SS_F0 + f); endfunction
    localparam int F_ACC = 4 * P_NCH;
    localparam int F_LC  = F_ACC + 1;
    localparam int F_CH  = F_ACC + 2;
    localparam int F_ST  = F_ACC + 3;
    localparam int P_ACC = fpos(F_ACC);
    localparam int P_LC  = fpos(F_LC);
    localparam int P_CH  = fpos(F_CH);
    localparam int P_ST  = fpos(F_ST);
    // write: enable of the word and fixed slice of ss_di
    function automatic logic ss_we_f(input int p);
        return P_SS ? ss_wsel[p / 32] : 1'b0;
    endfunction

    // ------------------------------------------------------------------ sequencer and common registers
    // Save-state write: every field loads from ITS slice when ITS word is selected (the fields of a
    // group may sit in different words); meanwhile the machine is still.
    always_ff @(posedge clk) begin
        if (rst) begin
            acc <= '0; lc_r <= '0; st <= S_IDLE;
            mode3_r <= 1'b0; sh_q <= '0; kq <= '0; gq <= 1'b0; opb_q <= '0; s5_q <= 1'b0;
            dlt_q <= '0; ixs_q <= '0;
        end else if (ss_any) begin
            if (ss_we_f(P_ACC)) acc  <= ss_di[(P_ACC % 32) +: W_ACC];
            if (ss_we_f(P_LC))  lc_r <= ss_di[(P_LC  % 32) +: 4];
            if (ss_we_f(P_ST))  st   <= ss_di[(P_ST  % 32) +: 4];
        end else if (core_rst) begin
            acc <= '0; lc_r <= '0; st <= S_IDLE; s5_q <= 1'b0;   // ALWAYS cleared, whatever P_RST_FREEZE
        end else begin
            // second operand: the term that is off clears the REGISTER (control), not a way of the mux
            if (st >= S_T1 && st <= S_A3) begin
                if (gq) opb_q <= term;
                else    opb_q <= '0;
            end
            // acc is the only destination register of the shared adder
            if (st >= S_A1 && st <= S_SUM) acc <= sum[W_ACC-1:0];
            case (st)
                S_IDLE: if (ld_stb) begin
                            lc_r    <= lc_in;
                            mode3_r <= mode3;
                            acc     <= '0;             // the load of the half step does not go through the adder
                            st      <= S_SH;
                        end
                S_SH:   begin sh_q <= sh_pre; dlt_q <= dlt; kq <= 2'd3; gq <= 1'b1; st <= S_T1;  end
                S_T1:   begin kq <= 2'd2; gq <= m[0];                                st <= S_A1;  end
                S_A1:   begin kq <= 2'd1; gq <= m[1];                                st <= S_A2;  end
                S_A2:   begin kq <= 2'd0; gq <= m[2];                                st <= S_A3;  end
                S_A3:   begin ixs_q <= ixs_w;                                        st <= S_A4;  end
                S_A4:   begin s5_q <= 1'b1;                                          st <= S_SUM; end
                S_SUM:  begin s5_q <= 1'b0;                                          st <= S_WR;  end
                default:                                                             st <= S_IDLE;
            endcase
        end
    end
    assign busy_o = (st != S_IDLE);

    // ------------------------------------------------------------------ per-channel registers
    generate
        genvar c;
        for (c = 0; c < P_NCH; c++) begin : g_ch
            localparam int PP = fpos(4*c + 0);
            localparam int PI = fpos(4*c + 1);
            localparam int PS = fpos(4*c + 2);
            localparam int PO = fpos(4*c + 3);
            wire sel_turn = (P_NCH > 1) ? (ch_r == CHW_P'(c)) : 1'b1;   // channel in turn
            wire sel_init = (P_NCH > 1) ? (ch_i == CHW_P'(c)) : 1'b1;   // channel of ch_init
            wire we_pred  = ss_we_f(PP);
            wire we_idx   = ss_we_f(PI);
            wire we_scur  = ss_we_f(PS);
            wire we_pcm   = ss_we_f(PO);

            // musical state: pred, idx, s_cur
            always_ff @(posedge clk) begin
                if (rst) begin
                    pred[c] <= P_RST_PRED; idx[c] <= IXW'(P_RST_IDX); s_cur[c] <= S_RST;
                end else if (ss_any) begin
                    if (we_pred) pred[c]  <= ss_di[(PP % 32) +: 12];
                    if (we_idx)  idx[c]   <= ss_di[(PI % 32) +: IXW];
                    if (we_scur) s_cur[c] <= ss_di[(PS % 32) +: P_STEP_W];
                end else if (core_rst) begin
                    if (!P_RST_FREEZE) begin
                        pred[c] <= P_RST_PRED; idx[c] <= IXW'(P_RST_IDX); s_cur[c] <= S_RST;
                    end
                end else if (ch_init && sel_init) begin
                    pred[c] <= P_RST_PRED;                       // the centre
                    if (ch_init_idx) begin
                        idx[c]   <= init_idx;
                        s_cur[c] <= (P_CH_INIT_IDX_PORT) ? rom_q : S_RST;
                    end
                end else if (sel_turn) begin
                    case (st)
                        S_A4: idx[c] <= idx_next;
                        S_WR: begin pred[c] <= pred_new; s_cur[c] <= rom_q; end
                        default: ;
                    endcase
                end
            end
            // output register: independent of the sequencer
            always_ff @(posedge clk) begin
                if (rst) begin
                    pcm_r[c] <= P_RST_PRED;
                end else if (ss_any) begin
                    if (we_pcm) pcm_r[c] <= ss_di[(PO % 32) +: 12];
                end else if (core_rst) begin
                    if (P_OUT_RST == MIDSCALE) pcm_r[c] <= P_RST_PRED;
                end else if (out_stb && sel_turn) begin
                    pcm_r[c] <= pred[c];
                end
            end
            assign pcm_ch_o[12*c +: 12] = pcm_r[c];
        end
    endgenerate

    assign pcm_o   = pcm_r[chw];
    assign pred_o  = pred_now;
    assign s_cur_o = s_now;
    assign idx_o   = idx[chw];

    // ------------------------------------------------------------------ save state: flat read (wires only)
    generate
        if (P_SS) begin : g_ss_rd
            always_comb begin
                ss_do = '0;
                for (int c = 0; c < P_NCH; c++) begin
                    ss_do[fpos(4*c+0) +: 12]       = pred[c];
                    ss_do[fpos(4*c+1) +: IXW]      = idx[c];
                    ss_do[fpos(4*c+2) +: P_STEP_W] = s_cur[c];
                    ss_do[fpos(4*c+3) +: 12]       = pcm_r[c];
                end
                ss_do[P_ACC +: W_ACC] = acc;
                ss_do[P_LC  +: 4]     = lc_r;
                if (P_NCH > 1) ss_do[P_CH +: CHW_P] = ch_r;
                ss_do[P_ST  +: 4]     = st;
            end
        end else begin : g_ss_off
            assign ss_do = '0;
        end
    endgenerate

endmodule
