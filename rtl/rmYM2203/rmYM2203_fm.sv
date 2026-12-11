// This file is part of rmYamahaFM, the Yamaha FM sound chips (OPN, OPM and OPL) in SystemVerilog.
// Copyright (c) 2026 Umberto Parisi (rmonic79)
//
// rmYamahaFM is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
// License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
// later version. It is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details: LICENSE in the root of the repository, or <https://www.gnu.org/licenses/>.
//
// A commercial license, for use without the obligations of the GPL (for example in closed-source products), is
// available from the author, who can also be contacted for other licensing needs.

// rmYM2203_fm - the FM section of rmYM2203: a state bank in an MLAB (word A and word B per slot), a single
// datapath (selected-bit EG, PG with the multiplier in a DSP block, barrel-shift operator, accumulator with
// limiter), one stream per tick. Written from the measurements of docs/02-behaviour.md and from the structure
// of docs/01-architecture.md.
//
// Time: T cen per tick (6/3/2), 12 ticks per round; c = T*tick + cit is the cen within the round, c = 0 is the
// cen of the rising edge of snd_sample. The "turn" of slot k is the cen (tick k, cit 1): there the key-on and the
// pending writes are snapshotted (a write seen in that same cen does not enter), and from there the stream of the
// slot starts (counter sus = 1 at the internal cen of the turn):
//   sus 2..7   merge of up to 3 pending writes (read A, write A the clock after)
//   sus 11..15 reads: A(k), B(k), A(S4 of the channel), B(modulator 1), B(modulator 2)
//   sus 14..17 EG in 4 stages (outputs at 18); PG in parallel: increment, x MUL in the DSP, phase at 18
//   sus 19     write A(k) (EG, phase, clear counter)
//   sus 16..24 operator (with the phase just computed) -> accumulate and write B(k) at 25
//   sus 27..29 save state (read, possibly write); with the stream idle (sus 63) every 4 clocks
// The output of round Y (sum of the carriers) is emitted at the falling edge of the pulse of round Y+1: the sample
// at the falling edge of round Q is computed in round Q-1 with the phase updated in that round (measured). The
// measured latencies between a register write and the output are reproduced by delaying the MERGE of the write
// into the word: the entry is armed at the consumption tick (turn + o) and merges D = 12*(n-1) - o ticks later
// (n = samples from the write to the first one that changes), see rm_fuse_class.
`include "rmYM2203_tables.svh"
`include "rmYM2151_tab.svh"
import rmYM2203_pkg::*;

// =====================================================================================
// Detune, measured on all 32 keycodes (probe dt32, 0 mismatches): increment delta for DT 1..3
// =====================================================================================
function automatic logic [4:0] rm_dt(input logic [4:0] kc, input logic [1:0] d);
    logic [4:0] v1, v2, v3;
    unique case (kc)
        5'd0, 5'd1, 5'd2, 5'd3: begin v1 = 5'd0; v2 = 5'd1;  v3 = 5'd2;  end
        5'd4:                   begin v1 = 5'd1; v2 = 5'd2;  v3 = 5'd2;  end
        5'd5, 5'd6, 5'd7:       begin v1 = 5'd1; v2 = 5'd2;  v3 = 5'd3;  end
        5'd8:                   begin v1 = 5'd1; v2 = 5'd2;  v3 = 5'd4;  end
        5'd9, 5'd10:            begin v1 = 5'd1; v2 = 5'd3;  v3 = 5'd4;  end
        5'd11:                  begin v1 = 5'd1; v2 = 5'd3;  v3 = 5'd5;  end
        5'd12:                  begin v1 = 5'd2; v2 = 5'd4;  v3 = 5'd5;  end
        5'd13, 5'd14:           begin v1 = 5'd2; v2 = 5'd4;  v3 = 5'd6;  end
        5'd15:                  begin v1 = 5'd2; v2 = 5'd5;  v3 = 5'd7;  end
        5'd16:                  begin v1 = 5'd2; v2 = 5'd5;  v3 = 5'd8;  end
        5'd17:                  begin v1 = 5'd3; v2 = 5'd6;  v3 = 5'd8;  end
        5'd18:                  begin v1 = 5'd3; v2 = 5'd6;  v3 = 5'd9;  end
        5'd19:                  begin v1 = 5'd3; v2 = 5'd7;  v3 = 5'd10; end
        5'd20:                  begin v1 = 5'd4; v2 = 5'd8;  v3 = 5'd11; end
        5'd21:                  begin v1 = 5'd4; v2 = 5'd8;  v3 = 5'd12; end
        5'd22:                  begin v1 = 5'd4; v2 = 5'd9;  v3 = 5'd13; end
        5'd23:                  begin v1 = 5'd5; v2 = 5'd10; v3 = 5'd14; end
        5'd24:                  begin v1 = 5'd5; v2 = 5'd11; v3 = 5'd16; end
        5'd25:                  begin v1 = 5'd6; v2 = 5'd12; v3 = 5'd17; end
        5'd26:                  begin v1 = 5'd6; v2 = 5'd13; v3 = 5'd19; end
        5'd27:                  begin v1 = 5'd7; v2 = 5'd14; v3 = 5'd20; end
        default:                begin v1 = 5'd8; v2 = 5'd16; v3 = 5'd22; end
    endcase
    unique case (d)
        2'd0: rm_dt = 5'd0;
        2'd1: rm_dt = v1;
        2'd2: rm_dt = v2;
        default: rm_dt = v3;
    endcase
endfunction

// keycode from the block and the fnum (OPN manual: N4 = F11, N3 = F11&(F10|F9|F8) | !F11&F10&F9&F8)
function automatic logic [4:0] rm_kc(input logic [2:0] blk, input logic [10:0] fnum);
    logic n3;
    n3 = fnum[10] ? (fnum[9] | fnum[8] | fnum[7]) : (fnum[9] & fnum[8] & fnum[7]);
    rm_kc = {blk, fnum[10], n3};
endfunction

// envelope rate: 0 if R = 0, otherwise min(63, 2R + (kc >> (3-KS))); for RR: R = 2*RR+1
function automatic logic [5:0] rm_rate(input logic [4:0] R, input logic [4:0] kc, input logic [1:0] ks);
    logic [6:0] w; logic [4:0] kck;
    kck = kc >> (2'd3 - ks);
    w = {1'b0, R, 1'b0} + {2'b0, kck};
    rm_rate = (R == 5'd0) ? 6'd0 : (w[6] ? 6'd63 : w[5:0]);
endfunction
// 2151: no exception for R = 0: the rate is min(63, 2R + Rks) with R = 0 too (probe D23: with D1R 0 and KS 3 at KC 7A the
// decay runs at rate 30 = Rks; with KS 0 and 1 (Rks 3 and 7) the difference does not show in 90 samples; docs/07 section 7)
function automatic logic [5:0] rm_rate_opm(input logic [4:0] R, input logic [4:0] kc, input logic [1:0] ks);
    logic [6:0] w; logic [4:0] kck;
    kck = kc >> (2'd3 - ks);
    w = {1'b0, R, 1'b0} + {2'b0, kck};
    rm_rate_opm = w[6] ? 6'd63 : w[5:0];
endfunction
// 2151, attack rates above 63: the limit at 63 holds (probe D14: AR 16..28 with 2AR + Rks = 62..86 all attack in about 16
// samples; only AR 31 is instantaneous). This function is the rejected alternative, a wrap on 6 bits: it is off (opm_arwrap
// 0) and can be selected in a test bench with +arwrap=1. In the decay the limit holds (D1R 31 at KC 7A = 65 falls fast)
function automatic logic [5:0] rm_rate_wrap(input logic [4:0] R, input logic [4:0] kc, input logic [1:0] ks);
    logic [6:0] w; logic [4:0] kck;
    kck = kc >> (2'd3 - ks);
    w = {1'b0, R, 1'b0} + {2'b0, kck};
    rm_rate_wrap = (R == 5'd0) ? 6'd0 : w[5:0];
endfunction

// shift of the selected bit: 11 - (rate>>2) in attack, 12 - (rate>>2) in decay, saturated at 0
function automatic logic [3:0] rm_sh(input logic [5:0] rate, input logic attack);
    logic [3:0] base;
    base = attack ? 4'd11 : 4'd12;
    rm_sh = (rate[5:4] == 2'b11) ? 4'd0 : (base - rate[5:2]);
endfunction

// row PAT[rate&3] at index idx (0,1,0,1,0,1,0,1) (0,1,0,1,0,1,1,1) (0,1,1,1,0,1,1,1) (0,1,1,1,1,1,1,1)
function automatic logic rm_pat(input logic [1:0] row, input logic [2:0] idx);
    unique case (row)
        2'd0: rm_pat = idx[0];
        2'd1: rm_pat = idx[0] | (idx == 3'd6);
        2'd2: rm_pat = (idx[1:0] != 2'd0);
        default: rm_pat = (idx != 3'd0);
    endcase
endfunction

// PAT48[rate-48][idx]: 1<<lb, doubled according to the row (rate&3): 1: idx 3,7; 2: odd idx;
// 3: idx&3 != 0; never for lb = 3 (rows all at 8)
function automatic logic rm_pat48_dbl(input logic [3:0] r, input logic [2:0] idx);
    logic m2;
    unique case (r[1:0])
        2'd0: m2 = 1'b0;
        2'd1: m2 = (idx[1:0] == 2'd3);
        2'd2: m2 = idx[0];
        default: m2 = (idx[1:0] != 2'd0);
    endcase
    rm_pat48_dbl = m2 & (r[3:2] != 2'd3);
endfunction

// =====================================================================================
// State bank: MLAB 32 x W_WORD, one read and one write per clock
// =====================================================================================
(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name AUTO_ROM_RECOGNITION OFF; -name AUTO_SHIFT_REGISTER_RECOGNITION OFF" *)
module rm_bank #(parameter int AW = 5) (
    input  logic              clk,
    input  logic [AW-1:0]     raddr,
    output logic [W_WORD-1:0] rdata,
    input  logic              we,
    input  logic [AW-1:0]     waddr,
    input  logic [W_WORD-1:0] wdata
);
    (* ramstyle = "MLAB, no_rw_check" *) logic [W_WORD-1:0] mem [0:(1 << AW) - 1];
    always_ff @(posedge clk) begin
        rdata <= mem[raddr];
        if (we) mem[waddr] <= wdata;
    end
endmodule

// =====================================================================================
// Envelope generator: one round per slot, 4 registered stages (docs/02 "The engine")
// =====================================================================================
(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name AUTO_ROM_RECOGNITION OFF; -name AUTO_SHIFT_REGISTER_RECOGNITION OFF" *)
module rm_eg #(parameter bit KON_FAST = 1'b0, parameter bit OPM = 1'b0) (
    input  logic        clk,
    // steps of the stream: sus 12 (attack rate), 13 (sustain rate), 14 (rate of the phase and snapshot of the globals),
    // 15 and 16 (SSG look-ahead with the current rate and with the sustain rate)
    input  logic        pre0,
    input  logic        pre1,
    input  logic        start,
    input  logic        s15,
    input  logic        s16,
    // state of the slot (word A, stable from sus 12 to sus 19)
    input  logic [9:0]  att,
    input  logic [1:0]  ph,
    input  logic        keyed, sel, inv, hold,
    input  logic [1:0]  konp, koffp, rkind,
    input  logic [2:0]  rcnt,
    // registers
    input  logic [4:0]  ar, dr, sr,
    input  logic [3:0]  rr, sl, ssg,
    input  logic [1:0]  ks,
    input  logic [4:0]  kc,
    // globals (snapshotted at sus 14)
    input  logic        gtick,
    input  logic [14:0] cnt,
    input  logic        kon_req,
    // outputs (valid at sus 18 and 19)
    output logic [9:0]  att_n,
    output logic [1:0]  ph_n,
    output logic        keyed_n, sel_n, inv_n, hold_n,
    output logic [1:0]  konp_n, koffp_n, rkind_n,
    output logic [2:0]  rcnt_n,
    // 0 none; N: phase cleared at the PG of round +N-1 (3 key-on, 5 SSG restart)
    output logic [2:0]  pgcnt_set,
    output logic [9:0]  eg_out,
    output logic        inst_n        // instantaneous attack in this round (att brought to 0 by the step)
);
    // ------------------------------------------------------------ pending effects (combinational on the word)
    logic on, alt, holdm, attb;
    assign on = ssg[3]; assign alt = ssg[1]; assign holdm = ssg[0]; assign attb = ssg[2];
    // 2151: attack rate above 63 with a wrap on 6 bits instead of the limit (rejected alternative, D14): off; test bench only, +arwrap=1
    logic opm_arwrap;
    initial begin
        opm_arwrap = 1'b0;
`ifdef RM_GATE
        begin logic [3:0] v; if ($value$plusargs("arwrap=%h", v)) opm_arwrap = v[0]; end
`endif
    end
    logic [1:0] ph1, konp1, koffp1;
    logic [2:0] rcnt1;
    logic       inv1, hold1, ev_f0, silnow1, reent1, reent_q0;
    logic [9:0] att1, sl_lv;
    always_comb begin
        ph1 = ph; inv1 = inv; hold1 = hold;
        konp1  = (konp  == 2'd0) ? 2'd0 : konp  - 2'd1;
        koffp1 = (koffp == 2'd0) ? 2'd0 : koffp - 2'd1;
        rcnt1  = (rcnt  == 3'd0) ? 3'd0 : rcnt  - 3'd1;
        // effect of the key-on (Rr+3): phase ATT; SSG: initial inversion, hold cleared. With KON_FAST (24 slots) the
        // effect is in the very round of the registration (probe m28: the four positions start one round earlier)
        if (konp == 2'd1 || (KON_FAST && kon_req && !keyed)) begin
            ph1 = PH_ATT;
            // the inversion stays until a key-on or a key-off changes it, with SSG off too (probe ssgoff on the
            // YM2203 reference and m36/m37 on the YM2612 one: SSG switched off on an inverted note -> the note stays mute until the key-off)
            inv1 = on ? attb : 1'b0;
            if (on) hold1 = 1'b0;
        end
        // effect of the key-off (Ro+3): phase REL; from hold sel stays frozen: if bit != sel the release step is
        // immediate in this round (probe ssghold: it depends on the parity of the EG counter; no resynchronisation)
        // (with KON_FAST the key-off too acts in the round of the registration: probe m34)
        if (koffp == 2'd1 || (KON_FAST && !kon_req && keyed)) begin
            ph1 = PH_REL;
            inv1 = 1'b0;
            if (on) hold1 = 1'b0;
        end
        // pending SSG events
        if (rcnt == 3'd1) begin
            unique case (rkind)
                RK_HOLD: begin hold1 = 1'b1; if (alt) inv1 = ~inv1; end
                RK_RST:  begin ph1 = PH_ATT; if (alt) inv1 = ~inv1; end
                default: ;
            endcase
        end
        // instantaneous attack (attack rate >= 62): at the effect of the key-on, at the SSG restart and in EVERY round of
        // ATT (probe cut2, class AR 4->31: AR written during a slow attack -> att = 0 at once)
        ev_f0 = (konp == 2'd1) | (KON_FAST & kon_req & ~keyed) | ((rcnt == 3'd1) & (rkind == RK_RST)) | (ph1 == PH_ATT);
        // SSG, silence after the key-off (probe ssgkoff): slot off, modes without alternate/hold, att >= 512 (before the
        // step) -> 1023 in this round: from the round of the effect of the key-off if att was already >= 512, from the
        // round after the crossing; not in the round of the key-on with 24 slots (probe f6, mode 8 with AR 31: the first sample sounds)
        silnow1 = on && !keyed && !(KON_FAST && kon_req) && !alt && !holdm && (att >= 10'd512);
        att1 = silnow1 ? 10'd1023 : att;
        sl_lv = (sl == 4'd15) ? (OPM ? 10'd512 : 10'd1023) : {1'b0, sl, 5'b0};   // 2151: D1L 15 = -48 dB, level 31 out of 8168 (docs/07 section 7)
        // SUS -> DEC if the level is below SL (SL raised in steady state: probe slraise on the YM2203 reference, m20 on
        // the YM2612 one): the DEC/SUS choice is the compare att >= SL at every round, not a state that persists. The
        // first step of the re-entered decay: on the YM2612 reference (m20) it is in the very round; on the YM2203 one
        // (probes slraise2/3) one sample later in 1 case out of 4 [TO MEASURE]: the window of the step follows the parity
        // of the EG counter (3 samples yes, 3 no)
        // the compare is registered one clock earlier (reent_q0: the word is stable from sus 12, the rate is taken at
        // sus 14): inline it cost the setup margin of the chip (rmtest e2e125ed: -0.572 ns on k -> rate_q1)
        reent1 = reent_q0 && (ph1 == PH_SUS);
        if (reent1) ph1 = PH_DEC;
    end
    always_ff @(posedge clk) reent_q0 <= (ph == PH_SUS) && (att < sl_lv) && !silnow1;
    // ------------------------------------------------------------ rate: one computation, three uses
    logic [4:0] r_in;
    logic [5:0] rate_u;
    always_comb begin
        unique case (ph1)
            PH_ATT:  r_in = ar;
            PH_DEC:  r_in = dr;
            PH_SUS:  r_in = sr;
            default: r_in = {rr, 1'b1};
        endcase
        if (pre0) r_in = ar;
        if (pre1) r_in = sr;
        rate_u = (OPM && opm_arwrap && (pre0 || (!pre1 && ph1 == PH_ATT))) ? rm_rate_wrap(r_in, kc, ks) : OPM ? rm_rate_opm(r_in, kc, ks) : rm_rate(r_in, kc, ks);
    end
    logic        ar_inst;
    logic [5:0]  rate_q1, ratesr_r;
    logic [14:0] cnt_s;
    logic        gtick_s, kon_s;
    // SSG hold = rate 0 (probe ssghold2, 24 alignments x bit 12 at 0 and at 1): in hold `sel` follows bit 12 of the
    // counter, like every phase at rate 0; at the key-off the immediate step depends on bit_RR != bit 12
    always_ff @(posedge clk) begin
        // 2151: instantaneous attack with AR 31 only (probe D14: AR 16..28 with 2AR + Rks = 62..86 attack in ~16 samples, AR 31 at once)
        if (pre0) ar_inst <= OPM ? (ar == 5'd31) : (rate_u >= 6'd62);
        if (pre1) ratesr_r <= rate_u;
        if (start) begin rate_q1 <= hold1 ? 6'd0 : rate_u; cnt_s <= cnt; gtick_s <= gtick; kon_s <= kon_req; end
    end
    // pending effects registered for the step: the word is stable from sus 12, so they hold from sus 13 to sus 20
    logic [9:0]  att_q1;
    logic [1:0]  ph_q1;
    logic        hold_q1, f0_q1, reent_q1;
    always_ff @(posedge clk) begin att_q1 <= att1; ph_q1 <= ph1; hold_q1 <= hold1; f0_q1 <= ar_inst & ev_f0; reent_q1 <= reent1; end
    assign inst_n = f0_q1;
    // ------------------------------------------------------------ stage 2 (sus 15): selected bit, increments
    logic attack2, bit2, hi2, pat2, dbl2, r02;
    logic [3:0]  sh2;
    logic [14:0] csh2;
    logic [2:0]  idx2;
    logic [1:0]  lb2;
    // decay increment of one step (x4 with SSG)
    logic [11:0] dinc2;
    // addend of the step: attack step (probe atkfn: rates 56..61 x different starting points: the right shift does not
    // go below 2; the group 60-63 doubles afterwards: (~att >> 2) << 1, not ~att >> 1) or decay increment
    logic signed [10:0] natt2;
    logic signed [11:0] astep2, add2;
    always_comb begin
        attack2 = (ph_q1 == PH_ATT);
        sh2   = rm_sh(rate_q1, attack2);
        csh2  = cnt_s >> sh2;
        // at rate 0 too: sh = 12, sel follows bit 12 (empty step: r02)
        bit2  = csh2[0];
        idx2  = csh2[2:0];
        hi2   = (rate_q1[5:4] == 2'b11);
        r02   = (rate_q1 == 6'd0);
        lb2   = rate_q1[3:2];
        // slowest class in decay (rates 2 and 3, shift 12): row 3 for both (probe eg1)
        pat2  = rm_pat((!attack2 && rate_q1[5:2] == 4'd0) ? 2'd3 : rate_q1[1:0], idx2);
        dbl2  = rm_pat48_dbl(rate_q1[3:0], idx2);
        if (hi2) dinc2 = 12'd1 << (rate_q1[3:2] + {1'b0, dbl2});
        else dinc2 = pat2 ? 12'd2 : 12'd0;
        if (on) dinc2 = dinc2 << 2;
        natt2 = $signed({1'b1, ~att_q1});
        if (hi2) begin
            astep2 = $signed({natt2[10], natt2}) >>> ((lb2 == 2'd3) ? 3'd2 : (3'd4 - {1'b0, lb2}));
            if (lb2 == 2'd3) astep2 = astep2 <<< 1;
            if (dbl2) astep2 = astep2 <<< 1;
        end else astep2 = pat2 ? ($signed({natt2[10], natt2}) >>> 4) : 12'sd0;
        add2 = attack2 ? astep2 : $signed(dinc2);
    end
    logic        bit_q2, r0_q2, attack_q2;
    logic signed [11:0] add_q2;
    always_ff @(posedge clk) begin bit_q2 <= bit2; r0_q2 <= r02; attack_q2 <= attack2; add_q2 <= add2; end
    // look-ahead (SSG): masked step of the next slot (counter + 1) with the given rate. The counter + 1 is not
    // computed: the bits below the shift are zero in cnt + 1 if and only if they are all one in cnt, and in that case
    // (and only in that one) the carry enters the bits of the index
    function automatic logic [11:0] anticip(input logic [5:0] rate, input logic [14:0] c);
        logic [3:0] sh; logic [14:0] cs; logic [14:0] low; logic hi; logic [2:0] ix; logic aligned; logic [11:0] inc;
        hi = (rate[5:4] == 2'b11);
        sh = rm_sh(rate, 1'b0);
        cs = c >> sh;
        low = ~(15'h7FFF << sh);
        aligned = ((c & low) == low);
        ix = cs[2:0] + {2'b0, aligned};
        if (rate == 6'd0) inc = 12'd0;
        else if (hi) inc = 12'd1 << (rate[3:2] + {1'b0, rm_pat48_dbl(rate[3:0], ix)});
        else inc = (aligned && rm_pat((rate[5:2] == 4'd0) ? 2'd3 : rate[1:0], ix)) ? 12'd2 : 12'd0;
        anticip = inc << 2;
    endfunction
    logic [5:0]  rate_a;
    logic [11:0] ainc, ainccur_r, aincsus_r;
    assign rate_a = s15 ? rate_q1 : ratesr_r;
    assign ainc   = anticip(rate_a, cnt_s);
    always_ff @(posedge clk) begin
        if (s15) ainccur_r <= ainc;
        if (s16) aincsus_r <= ainc;
    end
    // ------------------------------------------------------------ stage 3 (sus 16): the step, the transitions
    logic do_step3;
    logic signed [11:0] asum3;
    logic [9:0]  att3;
    logic [1:0]  ph3;
    logic        tosus3;
    always_comb begin
        do_step3 = (bit_q2 != sel) & ~hold_q1;
        asum3 = $signed({2'b00, att_q1}) + add_q2;
        att3 = att_q1;
        if (do_step3 && !r0_q2) begin
            if (attack_q2) att3 = asum3[11] ? 10'd0 : asum3[9:0];
            else att3 = asum3[10] ? 10'd1023 : asum3[9:0];
        end
        // transitions: ATT->DEC when att == 0; DEC->SUS in EVERY round in which att >= SL (measured, probe dr31: with SL 0
        // and AR 31 the reference takes the DEC step only if the EG clock falls in the round after the entry into DEC,
        // otherwise it goes to SUS without a step; "only after a step or at a tick" was over-fitted to one alignment)
        ph3 = ph_q1;
        // ATT->DEC in EVERY round in which att == 0, step or no step (probe rekey4: key-on with att already at 0 and a
        // non-instantaneous attack; the core stayed in ATT until the first step and lost the DEC step of the EG clock in between)
        if (ph_q1 == PH_ATT && att3 == 10'd0) ph3 = PH_DEC;
        tosus3 = (ph_q1 == PH_DEC) && (att3 >= sl_lv);
        if (tosus3) ph3 = PH_SUS;
        if (f0_q1) begin att3 = 10'd0; if (ph3 == PH_ATT) ph3 = PH_DEC; end
    end
    logic [9:0]  att_q3;
    logic [1:0]  ph_q3;
    logic        tosus_q3;
    always_ff @(posedge clk) begin att_q3 <= att3; ph_q3 <= ph3; tosus_q3 <= tosus3; end
    // ------------------------------------------------------------ stage 4 (sus 17): SSG threshold, key-on/off, output
    logic [1:0]  konp4, koffp4, rkind4;
    logic [2:0]  rcnt4, pgset4;
    logic        keyed4, hi4;
    logic [11:0] nxt4;
    logic [9:0]  egout4;
    always_comb begin
        konp4 = konp1; koffp4 = koffp1; rkind4 = rkind; rcnt4 = rcnt1;
        keyed4 = keyed; pgset4 = 3'd0;
        // threshold with one tick of look-ahead: the step of the next tick would bring att to >= 512
        nxt4 = {2'b0, att_q3} + (tosus_q3 ? aincsus_r : ainccur_r);
        if (on && gtick_s && keyed && !hold_q1 && ph_q3 != PH_ATT && att_q3 < 10'd512 && nxt4 >= 12'd512) begin
            rcnt4 = 3'd4;
            if (holdm) rkind4 = RK_HOLD;
            else begin rkind4 = RK_RST; if (!alt) pgset4 = 3'd5; end
        end
        hi4 = (att_q3 >= 10'd512);
        // SSG slow attack (att >= 512 at the key-on): no entry restart (probe ssgtrace: first step at the next tick, no
        // stop); the PG phase is held at zero by the PG while att >= 512 in ATT (rm_fm, pg_hold0)
        // edge of the key-on/off ($28), snapshotted at the turn
        // with 24 slots (KON_FAST) the effect is one round earlier (probe m13 with the sample window of m26)
        // 2151: the key-on state reaches the EG one round after it is taken (rm_fm, kon_at): effect at the next round (konp 1), phase cleared there
        if (kon_s && !keyed) begin keyed4 = 1'b1; konp4 = OPM ? 2'd1 : KON_FAST ? 2'd0 : 2'd2; pgset4 = OPM ? 3'd2 : KON_FAST ? 3'd1 : 3'd3; end
        if (!kon_s && keyed) begin keyed4 = 1'b0; koffp4 = OPM ? 2'd1 : KON_FAST ? 2'd0 : 2'd2; end
        // envelope output for the operator (end of round): SSG inversion, mute in attack above 512
        egout4 = inv1 ? (10'd512 - att_q3) : att_q3;    // with SSG off too (probe ssgoff, m36)
        // only in modes 8 and 12 (without alternate or hold): probe f7, slow attack (KS 3, AR 21, block 0): in mode 9 above 512
        // the reference sounds (att, not mute), in modes 10/11 too; in 13 the inversion is silent by itself
        // and not in the round of the instantaneous attack (probe f6, mode 8 with AR 31: the first sample sounds, 12 and not 0)
        if (on && !alt && !holdm && keyed4 && ph_q3 == PH_ATT && hi4 && !f0_q1) egout4 = 10'd1023;
        // silence after the key-off: mute in the round of the replacement, with inv too
        if (silnow1) egout4 = 10'd1023;
    end
    // the outputs are recomputed at every clock from the same stable inputs: they hold at sus 18 and 19, where they are read
    always_ff @(posedge clk) begin
        keyed_n <= keyed4; konp_n <= konp4; koffp_n <= koffp4; rkind_n <= rkind4; rcnt_n <= rcnt4;
        pgcnt_set <= pgset4; eg_out <= egout4;
    end
    assign att_n = att_q3; assign ph_n = ph_q3; assign sel_n = bit_q2; assign inv_n = inv1; assign hold_n = hold1;
endmodule

// =====================================================================================
// Merge class of a write: target, consumption tick (turn + o) and delay D in ticks
// (measurements: docs/02 "Latencies"). part = second part of a byte with two fields of different latency.
// =====================================================================================
typedef struct packed {
    logic       ok;         // mergeable write
    logic       two;        // the byte has two parts
    logic [4:0] slot;
    logic [4:0] o;          // consumption tick relative to the turn
    logic [6:0] d;          // delay from the taking to the consumption tick (7 bits: the 2151 reaches 89)
    logic       anyk;       // channel register: armed at the first turn after the write (every slot reads at its own tick)
    logic [3:0] kind;       // 0 DT 1 MUL 2 TL 3 AR 4 KS 5 DR 6 SR 7 SLRR 8 SSG 9 FNUM 10 HILAT 11 FB 12 ALG
} rm_fuse_t;
// nch = channels of the model (3 or 6); bank2 = second part of the registers (channels 4..6); nslot = 4*nch.
// Latencies (12 slots: docs/02; 24 slots: YM2612 reference, m16/m19/m26 on TL, MUL, SL, FB): operator registers consumed
// at tick slot + o (+12 with 24 slots: modulo 12 it is the same tick, and the measured deadline is that one) and merged
// at the turn of the slot (D = 24 - o'), where they enter the stream of that turn; SL: consumption slot + 1 (+12), merge
// 11 ticks later (with 24 slots one round before the others, as with 12); FB: 12 ticks with 12 slots, 0 with 24 (like ALG).
function automatic rm_fuse_t rm_fuse_class(input logic [7:0] a, input logic part, input logic bank2, input int nch);
    int ch; int nslot; int ox; int pos; logic [4:0] opslot; logic [4:0] s4slot;
    rm_fuse_t r;
    nslot = 4 * nch;
    ox = (nslot == 24) ? 12 : 0;
    ch = int'(a[1:0]) + (bank2 ? 3 : 0);
    // position in the round of the operator of the register (+0 S1, +4 S3, +8 S2, +C S4): the order of the registers,
    // with 12 slots (YM2203) and with 24 (YM2612, m26: TL deadlines "slot + 16" for the four operators)
    pos = int'(a[3:2]);
    opslot = 5'(pos * nch + ch);
    s4slot = 5'(3 * nch + ch);
    r = '{ok: 1'b0, two: 1'b0, slot: 5'd0, o: 5'd0, d: 7'd0, anyk: 1'b0, kind: 4'd0};
    if (a >= 8'h30 && a < 8'hA0 && a[1:0] != 2'd3) begin
        r.ok = 1'b1; r.slot = opslot;
        unique case (a[7:4])
            4'h3: begin r.two = 1'b1; if (!part) begin r.kind = 4'd0; r.o = 5'(1 + ox); r.d = 7'(23 - ox); end else begin r.kind = 4'd1; r.o = 5'(2 + ox); r.d = 7'(22 - ox); end end
            4'h4: begin r.kind = 4'd2; r.o = 5'(4 + ox); r.d = 7'(20 - ox); end
            4'h5: begin r.two = 1'b1; if (!part) begin r.kind = 4'd3; r.o = 5'(1 + ox); r.d = 7'(23 - ox); end else begin r.kind = 4'd4; r.o = 5'(2 + ox); r.d = 7'(22 - ox); end end
            4'h6: begin r.kind = 4'd5; r.o = 5'(1 + ox); r.d = 7'(23 - ox); end
            4'h7: begin r.kind = 4'd6; r.o = 5'(1 + ox); r.d = 7'(23 - ox); end
            // $80: RR and SL with different latencies (probe egcut, 72 phases x 3 alignments): SL counts one round before RR
            4'h8: begin r.two = 1'b1; if (!part) begin r.kind = 4'd7; r.o = 5'(1 + ox); r.d = 7'(23 - ox); end else begin r.kind = 4'd9; r.o = 5'(1 + ox); r.d = 7'd11; end end
            default: begin r.kind = 4'd8; r.o = 5'(1 + ox); r.d = 7'(23 - ox); end
        endcase
    end else if (a >= 8'hB0 && a <= 8'hB2) begin
        r.ok = 1'b1; r.two = 1'b1; r.slot = s4slot; r.o = 5'd0;
        if (nslot == 12) begin
            // channel register: armed at the first turn after the write (FB 12 ticks later, ALG at once)
            r.anyk = 1'b1;
            if (!part) begin r.kind = 4'd11; r.d = 7'd12; end else begin r.kind = 4'd12; r.d = 7'd0; end
        end else begin
            // 24 slots: FB a channel register armed at once (m16); ALG merged at the turn of the S4 slot of the channel,
            // where the sum of the carriers is done (m38: deadline tick 17+c like the key-on)
            if (!part) begin r.kind = 4'd11; r.anyk = 1'b1; r.d = 7'd0; end
            else begin r.kind = 4'd12; r.anyk = 1'b0; r.d = 7'd0; end
        end
    end
    return r;
endfunction

// 2151 (docs/07 section 3): block = a[4:3] (0 M1, 1 C1, 2 M2, 3 C2 = positions S1, S3, S2, S4 of the stream), channel = a[2:0],
// slot = 8 x block + channel (= a[4:0]). Consumption tick o and delay d from the measured thresholds (docs/07 section 5: the
// TL counts if written before cen 14 + 2 x slot of the sample, that is 7 ticks after the turn of the slot), closed by the
// comparison with the reference. DT2 ($C0 bits 7-6) does not go through the bank: it is in dt2_op (the PG needs it before the word).
function automatic rm_fuse_t rm_fuse_class_opm(input logic [7:0] a, input logic part);
    rm_fuse_t r;
    r = '{ok: 1'b0, two: 1'b0, slot: 5'd0, o: 5'd0, d: 7'd0, anyk: 1'b0, kind: 4'd0};
    if (a >= 8'h40) begin
        r.ok = 1'b1; r.slot = a[4:0]; r.o = 5'd7; r.d = 7'd57;   // d = 57: fused one sample later (probe D8: with 25 the TL acted one sample early)
        unique case (a[7:5])
            3'b010:  begin r.two = 1'b1; r.kind = part ? 4'd1 : 4'd0; end    // $40 DT1 (bits 6-4) / MUL (bits 3-0)
            3'b011:  r.kind = 4'd2;                                            // $60 TL
            3'b100:  begin r.two = 1'b1; r.kind = part ? 4'd4 : 4'd3; end    // $80 KS (bits 7-6) / AR
            3'b101:  r.kind = 4'd5;                                            // $A0 AMS-EN (bit 7) / D1R
            3'b110:  r.kind = 4'd6;                                            // $C0 D2R (DT2 outside the bank)
            default: begin r.two = 1'b1; r.kind = part ? 4'd9 : 4'd7; end    // $E0 D1L (bits 7-4) / RR
        endcase
    end else if (a[7:3] == 5'b00100) begin
        // $20-$27 RL/FB/CON: FB channel register (bits 5-3, armed at once), CON (bits 2-0) at the turn of the S4 of the channel, like
        // the six channels; RL (bits 7-6) is the pan, taken apart
        r.ok = 1'b1; r.two = 1'b1; r.slot = {2'b11, a[2:0]}; r.o = 5'd0; r.d = 7'd0;
        if (!part) begin r.kind = 4'd11; r.anyk = 1'b1; end else r.kind = 4'd12;
    end
    return r;
endfunction

// =====================================================================================
// The FM section
// =====================================================================================
(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name AUTO_ROM_RECOGNITION OFF; -name AUTO_SHIFT_REGISTER_RECOGNITION OFF" *)
module rm_fm #(parameter int NCH = 3, parameter bit OUT_FULL = 0, parameter bit [7:0] CH_MASK = 8'b11111111, parameter bit HAS_DAC = 1,
               parameter bit OPM = 0) (   // OPM = YM2151 (docs/07): eight channels, its own registers and PG, LFO and noise, saturated output
    input  logic        clk,
    input  logic        rst,
    input  logic        cen_i,        // internal cen (cen delayed by one clock)
    input  logic        c0_i,         // internal cen of (tick k, cit 0): here the reset enters the stream
    input  logic        cutoff_raw,   // raw cen of the turn (tick k, cit 1): it starts the stream
    input  logic [4:0]  tick,         // slot of the current turn (0 .. 4*NCH-1)
    input  logic        pulse_cen,    // cen_i of the rising edge of the pulse (c = 0): round boundary
    input  logic        fall_cen,     // cen_i of the falling edge of the pulse: missed EG step
    input  logic        emit_cen,     // cen_i of the emission of the sample (three channels: fall_cen; six: one tick later, m24)
    input  logic        lfo_cen,      // cen_i of the step of the LFO prescaler: tick 22, between the S4 slots of channels 4 and 5 (m56)
    // data writes (registered at the internal cen)
    input  logic        wr_i,
    input  logic [7:0]  wr_addr,
    input  logic [7:0]  wr_data,
    input  logic        wr_part,      // second part of the registers (channels 4..6): A1 of the data write; 0 with NCH = 3
    input  logic        ch3_mode,     // $27 bit 7|6
    // save state: [8:3] word (0..NSLOT-1 A, BB..BB+NSLOT-1 B, 2*BB-4..2*BB-1 register groups), [2:0] 32-bit piece;
    // the fields of the groups sit where ss_at puts them (none straddling two pieces)
    // (2151: [9] = 1 selects the region of the groups, 16 words in [6:3]; the bank fills the 64 words of [9] = 0)
    input  logic [9:0]  ss_addr,
    input  logic [31:0] ss_wdata,
    input  logic        ss_we,
    output logic [31:0] ss_rdata,
    // output (mono; on the stereo models fm_l and fm_r, and fm_snd = fm_l)
    output logic [15:0] fm_snd,
    output logic [15:0] fm_l,
    output logic [15:0] fm_r
);
    // ---------------------------------------------------------------- dimensions of the model
    localparam int NSLOT = 4 * NCH;                 // slots per round (12 / 24)
    localparam int SW    = (NCH == 3) ? 4 : 5;      // bits of the slot
    localparam int CW    = (NCH == 3) ? 2 : 3;      // bits of the channel
    localparam int BB    = 1 << SW;                 // base of the B words in the bank (16 / 32)
    localparam int AW    = SW + 1;                  // bits of the bank address
    localparam int RHW   = NSLOT + 9;               // depth of the reset history
    localparam int FW    = $clog2(3 * NSLOT);       // bits of the count of a pending write (max 2*NSLOT + NSLOT - 1)
    localparam int GW    = 2 * BB - 4;              // first word of the register groups of the save state (28 / 60)
    // 2151: stereo accumulator of 20 bits (8 channels x 4 carriers x 8168 = 261376) and carrier term of 14 full bits
    localparam int ACW   = OPM ? 20 : 18;
    // ---------------------------------------------------------------- bank and initialisation
    logic [AW-1:0] raddr, waddr; logic we; logic [W_WORD-1:0] rdata, wdata;
    rm_bank #(.AW(AW)) u_bank(.clk(clk), .raddr(raddr), .rdata(rdata), .we(we), .waddr(waddr), .wdata(wdata));
    // save state: load of the register groups (G1 28, G2 29, G3 30, fnum and latches 31) and their new value (see the end).
    // Field positions DERIVED from the widths (rmYM2203_pkg::ss_at): no field straddles two 32-bit pieces; a new field
    // goes at the end of the list of its group.
    logic         ss_we_g1, ss_we_g2, ss_we_g3, ss_we_gfn, ss_we_g4, ss_we_g5, ss_we_g6, ss_we_g7, ss_we_g8, ss_we_g9;
    logic [255:0] g4_new, g5_new, g6_new, g7_new, g8_new, g9_new;
    logic [255:0] g1_new, g2_new, g3_new, gfn_new;
    localparam int SG1_EGCNT = 0;
    localparam int SG1_EGPH  = ss_at(SG1_EGCNT + 15, 2);
    localparam int SG1_EGMIS = ss_at(SG1_EGPH + 2, 1);
    localparam int SG1_RSTQ  = ss_at(SG1_EGMIS + 1, 1);
    localparam int SG1_RH    = ss_at(SG1_RSTQ + 1, RHW);
    localparam int SG1_RSTT  = ss_at(SG1_RH + RHW, 1);
    localparam int SG1_PUT   = ss_at(SG1_RSTT + 1, 1);
    localparam int SG1_PUC   = ss_at(SG1_PUT + 1, 4);
    localparam int SG1_K     = ss_at(SG1_PUC + 4, SW);
    localparam int SG1_KON   = ss_at(SG1_K + SW, NSLOT);
    localparam int SG1_KPCH  = ss_at(SG1_KON + NSLOT, CW);
    localparam int SG1_KPOP  = ss_at(SG1_KPCH + CW, 4);
    localparam int SG1_KVOP  = ss_at(SG1_KPOP + 4, 4);
    localparam int SG1_MODE  = ss_at(SG1_KVOP + 4, 3);
    localparam int SG1_KPW   = ss_at(SG1_MODE + 3, 2);
    localparam int SG1_END   = SG1_KPW + 2;
    localparam int SG2_ACC   = 0;
    localparam int SG2_HELD  = ss_at(SG2_ACC + ACW, ACW);
    localparam int SG2_FMSND = ss_at(SG2_HELD + ACW, 16);
    localparam int SG2_ALG   = ss_at(SG2_FMSND + 16, 3*NCH);
    localparam int SG2_ALGR  = ss_at(SG2_ALG + 3*NCH, 3*NCH);
    localparam int SG2_FB    = ss_at(SG2_ALGR + 3*NCH, 3*NCH);
    // from the six-channel models on (at the end; with NCH = 3 the fields are zero and have no registers behind them)
    localparam int SG2_END   = SG2_FB + 3*NCH;
    // G4..G6: six channels only (words GW-4, GW-3, GW-2)
    localparam int SG4_ACCR  = 0;
    localparam int SG4_HELDR = ss_at(SG4_ACCR + ACW, ACW);
    localparam int SG4_FMR   = ss_at(SG4_HELDR + ACW, 16);
    localparam int SG4_PANL  = ss_at(SG4_FMR + 16, NCH);
    localparam int SG4_PANR  = ss_at(SG4_PANL + NCH, NCH);
    localparam int SG4_AMS   = ss_at(SG4_PANR + NCH, 2*NCH);
    localparam int SG4_PMS   = ss_at(SG4_AMS + 2*NCH, 3*NCH);
    localparam int SG4_LFO   = ss_at(SG4_PMS + 3*NCH, 4);
    localparam int SG4_DAC   = ss_at(SG4_LFO + 4, 10);
    localparam int SG4_PANLQ = ss_at(SG4_DAC + 10, NCH);
    localparam int SG4_PANRQ = ss_at(SG4_PANLQ + NCH, NCH);
    localparam int SG4_DACQ  = ss_at(SG4_PANRQ + NCH, 9);
    localparam int SG4_DACON = ss_at(SG4_DACQ + 9, 1);
    localparam int SG4_LFOP  = ss_at(SG4_DACON + 1, 7);
    localparam int SG4_LFOC  = ss_at(SG4_LFOP + 7, 8);
    localparam int SG4_END   = SG4_LFOC + 8;
    // 9-bit fields of the operator values: three per piece (j-th field at 32*(j/3) + 9*(j%3))
    // terms of the stereo stage (t1, t3, t2c, t2p, t4: 5 x NCH fields of TWS bits, 9 on the 2612 and 13 with OUT_FULL) in {g6, g5}:
    // flat index f = 0..5*NCH-1 (t1, t3, t2c, t2p, t4 in this order, channel 0 lowest), SGT_PER fields per piece, the first
    // SGT_SPLIT fields in G5 and the others in G6. At 9 bits the map is the earlier one (G5 = t1, t3, t2c; G6 = t2p, t4); at 13
    // bits (two per piece) G5 holds 16 fields (t1, t3, t2c[0..3]) and G6 the remaining 14 (t2c[4..5], t2p, t4), in 7 pieces.
    localparam int TWS       = OPM ? 14 : (OUT_FULL ? 13 : 9);
    localparam int SGT_PER   = 32 / TWS;
    localparam int SGT_SPLIT = (3 * NCH < 8 * SGT_PER) ? 3 * NCH : 8 * SGT_PER;
    // 2151: 40 terms of 14 bits, two per piece, in a row over G5, G6 and G7 (eight pieces per group)
    function automatic int sgt(input int f);
        int j; begin
            if (OPM) sgt = 256 * ((f / SGT_PER) / 8) + 32 * ((f / SGT_PER) % 8) + TWS * (f % SGT_PER);
            else begin j = (f < SGT_SPLIT) ? f : f - SGT_SPLIT; sgt = ((f < SGT_SPLIT) ? 0 : 256) + 32 * (j / SGT_PER) + TWS * (j % SGT_PER); end
        end
    endfunction
    logic [767:0] gt_new;
    // 2151: G8 (LFO and noise) and G9 (DT2 of the operators, snapshots of KC/KF), words 8 and 9 of the region of the groups
    localparam int SG8_LPH   = 0;                        // phase of the LFO (8 bits)
    localparam int SG8_LFRQ  = ss_at(SG8_LPH + 8, 8);
    localparam int SG8_AMD   = ss_at(SG8_LFRQ + 8, 7);
    localparam int SG8_PMD   = ss_at(SG8_AMD + 7, 7);
    localparam int SG8_W     = ss_at(SG8_PMD + 7, 2);
    localparam int SG8_NFRQ  = ss_at(SG8_W + 2, 5);
    localparam int SG8_NE    = ss_at(SG8_NFRQ + 5, 1);
    localparam int SG8_NX    = ss_at(SG8_NE + 1, 17);    // noise: register (16 + 1 bits)
    localparam int SG8_NC    = ss_at(SG8_NX + 17, 5);    // noise: counter of the half samples
    localparam int SG8_NTL   = ss_at(SG8_NC + 5, 5);     // noise: terminal count in use
    localparam int SG8_NTS   = ss_at(SG8_NTL + 5, 5);    // noise: terminal count taken at tick 13
    localparam int SG8_NFO   = ss_at(SG8_NTS + 5, 5);    // noise: NFRQ of the tick processed before
    localparam int SG8_NFL   = ss_at(SG8_NFO + 5, 15);   // noise: one-bit states (order in the noise block)
    localparam int SG8_AMP   = ss_at(SG8_NFL + 15, 15);
    localparam int SG8_PMP   = ss_at(SG8_AMP + 15, 16);
    localparam int SG8_AMPN  = ss_at(SG8_PMP + 16, 15);
    localparam int SG8_PMPN  = ss_at(SG8_AMPN + 15, 16);
    localparam int SG8_AMW   = ss_at(SG8_PMPN + 16, 8);
    localparam int SG8_PMW   = ss_at(SG8_AMW + 8, 9);
    localparam int SG8_NZ    = ss_at(SG8_PMW + 9, 8);
    localparam int SG8_LG    = ss_at(SG8_NZ + 8, 3);     // counter of the 8-sample grid of the LFO
    localparam int SG8_LC    = ss_at(SG8_LG + 3, 16);    // down counter of the LFO prescaler (armed by the write of LFRQ)
    localparam int SG8_LFRQL = ss_at(SG8_LC + 16, 8);    // LFRQ in use in the LFO (copied at the clock)
    localparam int SG8_X2    = ss_at(SG8_LFRQL + 8, 1);  // double step of the phase at the last clock (noise byte complemented)
    localparam int SG8_CLK   = ss_at(SG8_X2 + 1, 1);     // clock of the LFO fired in this cycle
    localparam int SG8_SQ0   = ss_at(SG8_CLK + 1, 1);    // AM square: old bit 0 in this cycle (double step full -> silent)
    localparam int SG8_XC    = ss_at(SG8_SQ0 + 1, 4);    // LFO clocks (modulo 16)
    localparam int SG8_LTOG  = ss_at(SG8_XC + 4, 2);     // counter of the writes of LFRQ
    localparam int SG8_LTOGQ = ss_at(SG8_LTOG + 2, 2);   // counter consumed by the LFO
    localparam int SG8_NEQ   = ss_at(SG8_LTOGQ + 2, 1);  // NE as the noise sees it (copied at tick 16)
    localparam int SG8_NW0   = ss_at(SG8_NEQ + 1, 16);   // noise: window of the noise byte with lfo_x2 = 0
    localparam int SG8_END   = SG8_NW0 + 16;
    localparam int SG9_DT2   = 0;                        // 32 x 2 bits, slot 0 in the low bits
    localparam int SG9_FNF   = ss_at(SG9_DT2 + 64, 88);  // 8 x 11 bits, channel 0 in the low bits
    localparam int SG9_BLKF  = ss_at(SG9_FNF + 88, 24);  // 8 x 3 bits
    localparam int SG9_NW1   = ss_at(SG9_BLKF + 24, 16); // noise: window of the noise byte with lfo_x2 = 1
    localparam int SG9_NWS   = ss_at(SG9_NW1 + 16, 16);  // noise: window of the noise byte with lfo_x2 = 0, being collected
    localparam int SG9_END   = SG9_NWS + 16;
    // entries of the table of pending writes: 4; 6 on the 2151 (the fusing delay d = 57 holds a write for ~3 samples and the
    // writes arrive at every sample: with 4 entries some were lost, probe D11)
    localparam int NF  = OPM ? 6 : 4;
    localparam int NFW = (NF > 4) ? 3 : 2;
    localparam int SG3_FV    = 0;
    localparam int SG3_FOLD  = ss_at(SG3_FV + NF, NF);
    localparam int SG3_FKIND = ss_at(SG3_FOLD + NF, 4 * NF);
    localparam int SG3_FSLOT = ss_at(SG3_FKIND + 4 * NF, NF * SW);
    localparam int SG3_FREM  = ss_at(SG3_FSLOT + NF * SW, NF * FW);
    localparam int SG3_FDT   = ss_at(SG3_FREM + NF * FW, 8 * NF);
    localparam int SG3_END   = SG3_FDT + 8 * NF;
    // group 31: for every channel fn 11, blk 3, lat 6 (NCH channels), then the same three fields for the three special CH3 indices.
    // sgf_pos(j) = position of the j-th field of the list (j = 3*channel + {0 fn, 1 blk, 2 lat}; specials from 3*NCH)
    function automatic int sgf_pos(input int idx);
        int p; int e; int w;
        p = 0; e = 0;
        for (int j = 0; j <= idx; j++) begin
            w = (j % 3 == 0) ? 11 : (j % 3 == 1) ? 3 : 6;
            p = (j == 0) ? 0 : ss_at(e, w);
            e = p + w;
        end
        sgf_pos = p;
    endfunction
    function automatic int sgf_fn(input int i); sgf_fn = sgf_pos(3*i); endfunction
    function automatic int sgf_bl(input int i); sgf_bl = sgf_pos(3*i + 1); endfunction
    function automatic int sgf_lt(input int i); sgf_lt = sgf_pos(3*i + 2); endfunction
    function automatic int sgf_sn(input int i); sgf_sn = sgf_pos(3*NCH + 3*i); endfunction
    function automatic int sgf_sb(input int i); sgf_sb = sgf_pos(3*NCH + 3*i + 1); endfunction
    function automatic int sgf_sl(input int i); sgf_sl = sgf_pos(3*NCH + 3*i + 2); endfunction
    // The reset enters the FM stream at the start of the turn of a slot (rst_turn): the slot already in progress ends
    // with the state from before the reset (probe rstout, phases 13-14: the reference still adds the contribution of that slot)
    logic rst_turn;
    // Entry at the internal cen of (tick k, cit 0), exit at the raw cen of the turn (probes rstfl, rstphase)
    always_ff @(posedge clk)
        if (ss_we_g1) rst_turn <= g1_new[SG1_RSTT];
        else if (c0_i && rst) rst_turn <= 1'b1;
        else if (cutoff_raw && !rst) rst_turn <= 1'b0;
    initial rst_turn = 1'b0;
    // history of the reset sampled at the internal cen of (tick, cit 0): rh[0] = this tick, rh[j] = j ticks ago
    logic [RHW-1:0] rh;
    logic        under, fl, fl_any, mode_g, route0, reset_wr, flush_clr;
    // power-up (probe puwr): the first tick does not enter the history
    logic        pu_tick;
    initial begin rh = '0; pu_tick = 1'b0; end
    always_ff @(posedge clk)
        if (ss_we_g1) begin rh <= g1_new[SG1_RH +: RHW]; pu_tick <= g1_new[SG1_PUT]; end
        else if (c0_i) begin rh <= {rh[RHW-2:0], rst & pu_tick}; pu_tick <= 1'b1; end
    // power-up (probes puwr, pul): for the first 6 turns (S1 and S3 of round 0) the output of the operator is zero
    localparam logic [3:0] PU_N = 4'(2 * NCH);
    logic [3:0]  pu_cnt;
    logic        pu_zero;
    initial pu_cnt = 4'd0;
    always_ff @(posedge clk)
        if (ss_we_g1) pu_cnt <= g1_new[SG1_PUC +: 4];
        else if (sus == 6'd26 && pu_zero) pu_cnt <= pu_cnt + 4'd1;
    assign pu_zero = (pu_cnt != PU_N);
    assign under     = rst_turn;
    assign fl        = ~rh[NSLOT+8];                // the slot is not yet at rest for this reset
    assign fl_any    = fl & (|rh[NSLOT+7:0]);       // turn with the state from before the reset
    assign mode_g    = fl & rh[10];                 // phase at zero, envelope step in the reset state
    assign route0    = fl & rh[12];                 // routing with algorithm 0 and feedback 0
    assign reset_wr  = fl & rh[8];                  // at the end of the turn the state goes to rest
    // copies of ALG, FB and CH3 mode: cleared 12 ticks after the first sample under reset, or at the release if that comes first
    assign flush_clr = c0_i & ((rh[11] & ~rh[12]) | (rh[0] & ~rst));
    // envelope counter seen by the step in the reset state (probe rstfl3)
    localparam logic [14:0] RST_CNT = 15'd0;

    // ---------------------------------------------------------------- stream counter and slot
    logic [5:0] sus;
    logic [SW-1:0] k;                    // slot of the stream (turn)
    always_ff @(posedge clk) begin
        if (cutoff_raw) begin sus <= 6'd1; k <= tick[SW-1:0]; end
        else begin
            if (sus != 6'd63) sus <= sus + 6'd1;
            if (ss_we_g1) k <= g1_new[SG1_K +: SW];
        end
    end
    // channel and operator (0 S1, 1 S3, 2 S2, 3 S4) of slot k: slot = NCH*operator + channel
    logic [CW-1:0] ch_k; logic [1:0] op_k;
    // name of the operator at position op_k (0 S1, 1 S3, 2 S2, 3 S4 = register order, measured with 12 and with 24
    // slots: m26). OPSWAP would swap positions 1 and 2: no measured model needs it
    localparam bit OPSWAP = 1'b0;
    localparam int POS_S3 = OPSWAP ? 2 : 1;
    localparam int POS_S2 = OPSWAP ? 1 : 2;
    logic [1:0] opn_k;
    assign opn_k = (OPSWAP && (op_k == 2'd1 || op_k == 2'd2)) ? 2'd3 - op_k : op_k;
    // channel and position of the slot: a table of constants (with NCH = 6 the quotient and remainder by 6 became two
    // lpm dividers in the critical path: setup -7.3 ns in the rmtest_2612 project)
    function automatic logic [CW-1:0] ch_of(input logic [SW-1:0] s);
        ch_of = '0;
        for (int i = 0; i < NSLOT; i++) if (s == SW'(i)) ch_of = CW'(i % NCH);
    endfunction
    function automatic logic [1:0] op_of(input logic [SW-1:0] s);
        op_of = '0;
        for (int i = 0; i < NSLOT; i++) if (s == SW'(i)) op_of = 2'(i / NCH);
    endfunction
    assign ch_k = ch_of(k); assign op_k = op_of(k);
    logic [SW-1:0] s4_k;
    assign s4_k = SW'(3 * NCH) + SW'(ch_k);

    // ---------------------------------------------------------------- global EG counter
    // the counter changes at rounds P = 1 mod 3 (P = pulses since the first after reset; measured on the REL steps at
    // rate 63: probes sine, env); value 94 at the round of the registration in the envelope probes
    // 15-bit linear counter (0x7FFF at reset: the first clock gives 0). Measured (probes egwrap/egdrift/env): bit 12
    // exists and is the one a phase at rate 0 (sh = 12) follows in `sel`: that is how the entry step into REL changes
    // parity in [4096, 8192) and [12288, 16384) clocks. NOT a 12-bit counter with a skipped zero (it would move bits 3-9
    // used by the slow rates: probe env AR 4 / DR 16 / KS3 at gap 0 only with the linear counter).
    // Reset (probe rstphase): the pulse fallen under reset is remembered (eg_missed) and recovered at the falling edge
    // of the pulse if the reset has already been released: the reference counts the sample up to that point.
    logic [1:0]  egph;
    logic [14:0] egcnt;
    logic        eg_missed, eg_adv;
    assign eg_adv = pulse_cen | (fall_cen & eg_missed);
    // One counter only. Under reset it keeps counting at every pulse (probe rstfl3: it is the counter seen by the step in
    // the reset state); at the first clock after the release it restarts from the reset value (phase 2, 0x7FFF: the
    // first advance gives 0); out of reset it advances with eg_adv.
    logic rst_q1, eg_step;
    always_ff @(posedge clk) rst_q1 <= ss_we_g1 ? g1_new[SG1_RSTQ] : rst;
    assign eg_step = rst ? pulse_cen : eg_adv;
    always_ff @(posedge clk) begin
        if (ss_we_g1) begin egcnt <= g1_new[SG1_EGCNT +: 15]; egph <= g1_new[SG1_EGPH +: 2]; eg_missed <= g1_new[SG1_EGMIS]; end
        else begin
            if (pulse_cen) eg_missed <= rst;
            else if (fall_cen) eg_missed <= 1'b0;
            if (!rst && rst_q1) begin
                if (eg_adv) begin egph <= 2'd0; egcnt <= 15'd0; end
                else begin egph <= 2'd2; egcnt <= 15'h7FFF; end
            end else if (eg_step) begin
                if (egph == 2'd2) begin egph <= 2'd0; egcnt <= egcnt + 15'd1; end
                else egph <= egph + 2'd1;
            end
        end
    end
    // with six channels slots 0..11 (second half of the sample window) see the state of the counter after the following
    // pulse (m34 on the YM2612 reference: their release steps are one count ahead of slots 12..23)
    logic gtick, eg_ahead;
    logic [14:0] egcnt_k;
    assign eg_ahead = (NCH == 6) && (k < SW'(12));
    assign gtick    = eg_ahead ? (egph == 2'd2) : (egph == 2'd0);
    assign egcnt_k  = (eg_ahead && egph == 2'd2) ? egcnt + 15'd1 : egcnt;

    // ---------------------------------------------------------------- key-on: buffer of $28
    // pending per slot, consumed at the turn of the slot; a new data write overwrites everything
    logic [NSLOT-1:0] kon;
    logic        kon_snap;
    logic        wr28;
    // 2151: $08 = key-on, channel in bits 2-0, operators in bits 3 (M1 = S1), 4 (M2 = S2), 5 (C1 = S3), 6 (C2 = S4) (docs/07 section 5)
    assign wr28 = wr_i && (OPM ? (wr_addr == 8'h08) : ((wr_addr == 8'h28) && (wr_data[1:0] != 2'd3)));
    // pending: the channel, the operators (index 0 S1, 1 S3, 2 S2, 3 S4) and their values; with six channels bit 2 of the
    // data selects channels 4..6 ([TO MEASURE] on the six-channel reference; with three channels bit 2 is ignored, measured)
    logic [CW-1:0] kp_ch, wr28_ch;
    assign wr28_ch = OPM ? CW'(wr_data[2:0]) : (NCH == 3) ? CW'(wr_data[1:0]) : CW'(int'(wr_data[1:0]) + (wr_data[2] ? 3 : 0));
    logic [3:0]  kp_op, kv_op;
    logic        kp_hit, kv_hit;
    // with 24 slots the write of $28 in tick t is consumed by the turns >= t+2 (m13/m19 on the YM2612 reference: deadline
    // one tick earlier than the core with 12 slots, the same on the six channels); with 12 slots by the turns >= t+1
    // (measured on the YM2203 reference). kp_wait counts the ticks
    // With 24 slots the key-on is per channel (m28: the four positions start from the same round, whatever the phase of
    // the write): taken at the turn of the S4 slot of the channel and valid for the four slots from their following turn
    // (S4 too: the turn of the taking still reads the old value)
    logic [1:0]  kp_wait;
    // 2151: key-on per operator, consumed at the turn of its slot as with 12 slots (measured: threshold 2 + 16 x block + 2 x channel, docs/07 section 5)
    assign kp_hit = (ch_k == kp_ch) & ((NCH == 3 || OPM) ? kp_op[op_k] : ((|kp_op) & (op_k == 2'd3) & (kp_wait == 2'd0)));
    assign kv_hit = kv_op[op_k];
    logic at_turn;
    assign at_turn = cen_i && (sus == 6'd1);
    // 2151: the key-on is taken one clock after the turn, so that a write falling in the cen of the turn counts too (measured:
    // threshold at cen 2 + 16 x block + 2 x channel, docs/07 section 5; probe D8)
    logic kon_at;
    assign kon_at = at_turn;   // 2151: with slot k-1 taken at turn k, the measured acceptance window (cen of the turn included) comes out of the turn alone
    // 2151: at turn k the pending key-on of slot k-1 is registered (its turn passed one tick ago: so a write falling in the cen of
    // the turn counts too, measured threshold 2 + 2 x slot, docs/07 section 5); slot k reads the state registered the round before
    logic [SW-1:0] k_prev; logic [CW-1:0] ch_prev; logic [1:0] op_prev; logic kp_hit_p;
    assign k_prev   = k - SW'(1);
    assign ch_prev  = ch_of(k_prev);
    assign op_prev  = op_of(k_prev);
    assign kp_hit_p = (ch_prev == kp_ch) & kp_op[op_prev];
    always_ff @(posedge clk) begin
        if (rst) begin kon <= '0; kp_op <= '0; kv_op <= '0; kp_ch <= '0; kon_snap <= 1'b0; kp_wait <= '0; end
        else if (ss_we_g1) begin kon <= g1_new[SG1_KON +: NSLOT]; kp_ch <= g1_new[SG1_KPCH +: CW]; kp_op <= g1_new[SG1_KPOP +: 4]; kv_op <= g1_new[SG1_KVOP +: 4]; kp_wait <= g1_new[SG1_KPW +: 2]; end
        else begin
            if (kon_at) begin
                if (OPM) begin
                    kon_snap <= kon[k];
                    if (kp_hit_p) begin kon[k_prev] <= kv_op[op_prev]; kp_op[op_prev] <= 1'b0; end
                end else if (NCH == 3) begin
                    kon_snap <= kp_hit ? kv_hit : kon[k];
                    if (kp_hit) begin kon[k] <= kv_hit; kp_op[op_k] <= 1'b0; end
                end else begin
                    kon_snap <= kon[k];
                    if (kp_hit) begin for (int q = 0; q < 4; q++) kon[q * NCH + int'(ch_k)] <= kv_op[q]; kp_op <= 4'b0000; end
                end
            end
            if (c0_i && kp_wait != 2'd0) kp_wait <= kp_wait - 2'd1;
            // measured: any data write replaces the buffer (a key-on not yet consumed is lost)
            if (wr_i) begin
                kp_op <= wr28 ? 4'b1111 : 4'b0000;
                if (wr28) begin kp_ch <= wr28_ch; kv_op <= OPM ? {wr_data[6], wr_data[4], wr_data[5], wr_data[3]} : OPSWAP ? {wr_data[7], wr_data[6], wr_data[5], wr_data[4]} : {wr_data[7], wr_data[5], wr_data[6], wr_data[4]}; kp_wait <= c0_i ? 2'd1 : 2'd2; end
            end
        end
    end
    // only for the bench printouts: the pending bits per slot (slot = 3 * operator + channel)
    logic [NSLOT-1:0] kon_pend;
    always_comb for (int i = 0; i < NSLOT; i++) kon_pend[i] = (kp_ch == (i % NCH)) & kp_op[i / NCH];
    // ---------------------------------------------------------------- fnum/block (probes fnidx, fnidx2)
    // channel registers ($A0-$A2 with latches $A4-$A6) and special CH3 ones ($A8-$AA with latches $AC-$AE; index = a[1:0]:
    // 0 -> S3 of ch2, 1 -> S1, 2 -> S2) written at the bus; every slot takes its copy at its own turn and uses it from the
    // next round (write before the turn -> W+1, after -> W+2, like the key-on)
    logic [10:0] fn_ch [NCH], fn_sp [3]; logic [2:0] blk_ch [NCH], blk_sp [3]; logic [5:0] lat_ch [NCH], lat_sp [3];
    // channel of the write: a[1:0] plus 3 in the second part; the special CH3 fnums ($A8-$AE) in the first part only
    // ([TO MEASURE] on the six-channel reference what the second part does at those addresses)
    logic [CW-1:0] wr_ch;
    assign wr_ch = (NCH == 3) ? CW'(wr_addr[1:0]) : CW'(int'(wr_addr[1:0]) + (wr_part ? 3 : 0));
    always_ff @(posedge clk) begin
        if (rst) begin
            for (int i = 0; i < NCH; i++) begin fn_ch[i] <= '0; blk_ch[i] <= '0; lat_ch[i] <= '0; end
            for (int i = 0; i < 3; i++) begin fn_sp[i] <= '0; blk_sp[i] <= '0; lat_sp[i] <= '0; end
        end else if (ss_we_gfn) begin
            for (int i = 0; i < NCH; i++) begin fn_ch[i] <= gfn_new[sgf_fn(i) +: 11]; blk_ch[i] <= gfn_new[sgf_bl(i) +: 3]; lat_ch[i] <= gfn_new[sgf_lt(i) +: 6]; end
            for (int i = 0; i < 3; i++) begin fn_sp[i] <= gfn_new[sgf_sn(i) +: 11]; blk_sp[i] <= gfn_new[sgf_sb(i) +: 3]; lat_sp[i] <= gfn_new[sgf_sl(i) +: 6]; end
        end else if (OPM && wr_i) begin
            // 2151: KC ($28+ch, bits 6-0) and KF ($30+ch, bits 7-2) without a latch, in the channel copy as fn = {KC, KF[5:2]} and blk = {0, KF[1:0]}
            if (wr_addr[7:3] == 5'b00101) fn_ch[CW'(wr_addr[2:0])][10:4] <= wr_data[6:0];
            if (wr_addr[7:3] == 5'b00110) begin fn_ch[CW'(wr_addr[2:0])][3:0] <= wr_data[7:4]; blk_ch[CW'(wr_addr[2:0])] <= {1'b0, wr_data[3:2]}; end
        end else if (wr_i && wr_addr[1:0] != 2'd3) begin
            unique case (wr_addr[7:2])
                6'h28: begin fn_ch[wr_ch] <= {lat_ch[wr_ch][2:0], wr_data}; blk_ch[wr_ch] <= lat_ch[wr_ch][5:3]; end
                6'h29: lat_ch[wr_ch] <= wr_data[5:0];
                6'h2A: if (!wr_part) begin fn_sp[wr_addr[1:0]] <= {lat_sp[wr_addr[1:0]][2:0], wr_data}; blk_sp[wr_addr[1:0]] <= lat_sp[wr_addr[1:0]][5:3]; end
                6'h2B: if (!wr_part) lat_sp[wr_addr[1:0]] <= wr_data[5:0];
                default: ;
            endcase
        end
    end
    logic [10:0] cp_fn_ch, cp_fn_sp; logic [2:0] cp_blk_ch, cp_blk_sp; logic [1:0] sp_idx;
    assign sp_idx = (opn_k == 2'd0) ? 2'd1 : (opn_k == 2'd1) ? 2'd0 : 2'd2;
    // 2151: KC and KF are snapshotted for all the channels at a fixed point of the sample (measured: threshold between cen 4 and
    // 8, the same for channels 0 and 7, docs/07 section 5) [ASSUMED] at the raw cen of the turn of tick 3; the slots read the snapshot at their turn
    logic [10:0] fnf_ch [NCH]; logic [2:0] blkf_ch [NCH];
    always_ff @(posedge clk)
        if (ss_we_g9) begin for (int i = 0; i < NCH; i++) begin fnf_ch[i] <= g9_new[SG9_FNF + 11*i +: 11]; blkf_ch[i] <= g9_new[SG9_BLKF + 3*i +: 3]; end end
        else if (OPM && cutoff_raw && tick == 5'd3) begin for (int i = 0; i < NCH; i++) begin fnf_ch[i] <= fn_ch[i]; blkf_ch[i] <= blk_ch[i]; end end
    initial begin for (int i = 0; i < NCH; i++) begin fnf_ch[i] = '0; blkf_ch[i] = '0; end end
    always_ff @(posedge clk) if (at_turn) begin cp_fn_ch <= OPM ? fnf_ch[ch_k] : fn_ch[ch_k]; cp_blk_ch <= OPM ? blkf_ch[ch_k] : blk_ch[ch_k]; cp_fn_sp <= fn_sp[sp_idx]; cp_blk_sp <= blk_sp[sp_idx]; end
    // CH3 mode snapshotted at tick k+1 for the slots of ch2 S1, S3, S2 (2, NCH+2, 2*NCH+2; measured: consumption at k+1, latency 3)
    logic [2:0] mode_snap;
    always_ff @(posedge clk)
        if (ss_we_g1) mode_snap <= g1_new[SG1_MODE +: 3];
        else if (flush_clr) mode_snap <= '0;
        else if (cutoff_raw && !rst_turn) begin
            // at the raw cen of the turn (the mode written in THIS cen does not enter: probe cut2, class CH3, write at c19)
            // slot 2 (S1 of ch2), NCH+2 (S3), 2*NCH+2 (S2): snapshot at the tick after their turn
            if (tick == 5'd3)          mode_snap[0] <= ch3_mode;
            if (tick == 5'(NCH + 3))   mode_snap[1] <= ch3_mode;
            if (tick == 5'(2*NCH + 3)) mode_snap[2] <= ch3_mode;
        end

    // ---------------------------------------------------------------- pending writes: a table of 4 entries
    logic       fv [NF];       // valid
    logic [3:0] fkind [NF];    // field to write
    logic [SW-1:0] fslot [NF]; // target slot
    logic [7:0] fdt [NF];
    logic [FW-1:0] frem [NF];  // turns left until the merge
    rm_fuse_t wcl0, wcl1;
    assign wcl0 = OPM ? rm_fuse_class_opm(wr_addr, 1'b0) : rm_fuse_class(wr_addr, 1'b0, wr_part, NCH);
    assign wcl1 = OPM ? rm_fuse_class_opm(wr_addr, 1'b1) : rm_fuse_class(wr_addr, 1'b1, wr_part, NCH);
    // initial count: turns from the next one (slot k + 1) to the consumption tick (slot + o), that one included, plus D.
    // Consumption tick and base (D + 1) are computed from the address ahead of time (the address is stable for at least
    // one cen when the data arrives) and registered; for the channel registers the count is the base alone.
    function automatic logic [SW-1:0] fuse_tgt12(input rm_fuse_t c);
        int t;
        t = int'(c.slot) + int'(c.o);
        fuse_tgt12 = SW'((t >= NSLOT) ? t - NSLOT : t);
    endfunction
    logic [SW-1:0] ftgt0_q, ftgt1_q; logic [6:0] fbase0_q, fbase1_q; logic fany0_q, fany1_q;
    always_ff @(posedge clk) begin
        ftgt0_q <= fuse_tgt12(wcl0); fbase0_q <= wcl0.d + 7'd1; fany0_q <= wcl0.anyk;
        ftgt1_q <= fuse_tgt12(wcl1); fbase1_q <= wcl1.d + 7'd1; fany1_q <= wcl1.anyk;
    end
    function automatic logic [FW-1:0] fuse_cnt0(input logic [SW-1:0] tgt, input logic [6:0] base, input logic anyk, input logic [SW-1:0] kcur);
        int k1, diff;
        k1   = (int'(kcur) == NSLOT - 1) ? 0 : int'(kcur) + 1;
        diff = (int'(tgt) >= k1) ? (int'(tgt) - k1) : (int'(tgt) + NSLOT - k1);
        fuse_cnt0 = FW'(int'(base) + (anyk ? 0 : diff));
    endfunction
    // choice of the entries ready for the three merge places (sus 2, 5, 8)
    logic       fready [NF];
    always_comb for (int i = 0; i < NF; i++) fready[i] = fv[i] && (frem[i] == '0);
    logic       fsel_any; logic [NFW-1:0] fsel;
    always_comb begin
        fsel_any = 1'b0; fsel = '0;
        for (int i = NF - 1; i >= 0; i--) if (fready[i]) begin fsel_any = 1'b1; fsel = NFW'(i); end
    end
    logic       fuse_go;                 // a merge is in progress: read at sus 2/4/6, write at 3/5/7
    logic [NFW-1:0] fuse_idx_q;
    logic       fuse_v_q;
    assign fuse_go = (sus == 6'd2 || sus == 6'd4 || sus == 6'd6) && fsel_any;
    // delay D of the field (as in rm_fuse_class): an entry has already been taken if frem <= D
    localparam int OX = (NSLOT == 24) ? 12 : 0;
    function automatic logic [6:0] fuse_d(input logic [3:0] kind, input logic [SW-1:0] slot);
        if (OPM) fuse_d = (kind == 4'd11 || kind == 4'd12) ? 7'd0 : 7'd57;   // 2151: one delay for all the operator registers (rm_fuse_class_opm); slot unused
        else
        unique case (kind)
            4'd1, 4'd4: fuse_d = 7'(22 - OX);
            4'd2:       fuse_d = 7'(20 - OX);
            4'd9:       fuse_d = 7'd11;
            4'd11:      fuse_d = (NSLOT == 12) ? 7'd12 : 7'd0;
            4'd12:      fuse_d = 7'd0;
            default:    fuse_d = 7'(23 - OX);
        endcase
    endfunction
    logic       fold [NF];               // entry taken before the reset in progress
    logic       rst_begin;               // start of the first tick under reset
    assign rst_begin = c0_i & rst & ~rst_turn;
    // has the target slot already gone to rest? its previous turn was j ticks ago (j = 1..12)
    int         fuse_dk;
    int         fuse_j;
    logic       fuse_blk, fuse_blk_q;
    always_comb begin
        fuse_dk  = (int'(k) >= int'(fslot[fsel])) ? (int'(k) - int'(fslot[fsel])) : (int'(k) + NSLOT - int'(fslot[fsel]));
        fuse_j   = (fuse_dk == 0) ? NSLOT + 8 : 8 + fuse_dk;
        fuse_blk = fold[fsel] & ((fkind[fsel] == 4'd11 || fkind[fsel] == 4'd12) ? rh[12] : rh[fuse_j]);
    end
    // insertion: the first free place (and the second for the two-part bytes)
    logic [NFW-1:0] free0, free1; logic free0_any, free1_any;
    always_comb begin
        free0_any = 1'b0; free0 = '0; free1_any = 1'b0; free1 = '0;
        for (int i = NF - 1; i >= 0; i--) if (!fv[i]) begin free1_any = free0_any; free1 = free0; free0_any = 1'b1; free0 = NFW'(i); end
    end
    always_ff @(posedge clk) begin
        if (ss_we_g3) begin
            for (int i = 0; i < NF; i++) begin
                fv[i] <= g3_new[SG3_FV + i]; fold[i] <= g3_new[SG3_FOLD + i]; fkind[i] <= g3_new[SG3_FKIND + 4*i +: 4]; fslot[i] <= g3_new[SG3_FSLOT + SW*i +: SW];
                frem[i] <= g3_new[SG3_FREM + FW*i +: FW]; fdt[i] <= g3_new[SG3_FDT + 8*i +: 8];
            end
            fuse_v_q <= 1'b0;
        end else begin
            // countdown at the turn (under reset too: the entries already taken continue their journey)
            if (at_turn) for (int i = 0; i < NF; i++) if (fv[i] && frem[i] != '0) frem[i] <= frem[i] - 1'b1;
            // taking of a merge (read) and its closure (write) the clock after
            fuse_v_q <= 1'b0;
            if (fuse_go) begin fuse_v_q <= 1'b1; fuse_idx_q <= fsel; fuse_blk_q <= fuse_blk; end
            if (fuse_v_q) fv[fuse_idx_q] <= 1'b0;
            // start of the reset: the entries not yet taken drop, the others are from before the reset
            if (rst_begin) for (int i = 0; i < NF; i++) begin
                if (int'(frem[i]) > int'(fuse_d(fkind[i], fslot[i]))) fv[i] <= 1'b0;
                else fold[i] <= fv[i];
            end
            // insertion of a mergeable write (not under reset)
            if (!rst && wr_i && wcl0.ok && free0_any) begin
                fv[free0] <= 1'b1; fold[free0] <= 1'b0; fkind[free0] <= wcl0.kind; fslot[free0] <= wcl0.slot[SW-1:0]; fdt[free0] <= wr_data; frem[free0] <= fuse_cnt0(ftgt0_q, fbase0_q, fany0_q, k);
                if (wcl0.two && free1_any) begin
                    fv[free1] <= 1'b1; fold[free1] <= 1'b0; fkind[free1] <= wcl1.kind; fslot[free1] <= wcl1.slot[SW-1:0]; fdt[free1] <= wr_data; frem[free1] <= fuse_cnt0(ftgt1_q, fbase1_q, fany1_q, k);
                end
            end
        end
    end
    logic [AW-1:0] fuse_tgt;
    assign fuse_tgt = {1'b0, fslot[fsel]};
    initial begin for (int i = 0; i < NF; i++) begin fv[i] = 1'b0; fold[i] = 1'b0; fkind[i] = '0; fslot[i] = '0; fdt[i] = '0; frem[i] = '0; end fuse_v_q = 1'b0; fuse_idx_q = '0; fuse_blk_q = 1'b0; end
    // SSG-EG mode of an entry taken before the reset and not yet merged, for the slot of the turn (the most recent one)
    // TOURNAMENT selection: the matches m_i and the pairwise compares gt_ij = frem[i] > frem[j] all in parallel, then the
    // entry with the largest frem wins (lowest index on ties: strict gt towards the lower j, not-gt towards the higher
    // j). Same result as the earlier serial search, 5-6 LUT levels instead of 10: measured, rmtest_2610 at
    // -40 C, the path k -> ssg_hd_q was the critical one of the chip (-0.086 ns) and did not touch the tables.
    logic       ssg_hit, ssg_hit_q; logic [3:0] ssg_hd, ssg_hd_q;
    logic [NF-1:0] ssg_m, ssg_win;
    logic       ssg_gt [NF][NF];
    always_comb begin
        for (int i = 0; i < NF; i++) begin
            ssg_m[i] = fv[i] && fold[i] && fkind[i] == 4'd8 && fslot[i] == k;
            for (int j = 0; j < NF; j++) ssg_gt[i][j] = frem[i] > frem[j];
        end
        ssg_hit = 1'b0; ssg_hd = 4'd0;
        for (int i = 0; i < NF; i++) begin
            ssg_win[i] = ssg_m[i];
            for (int j = 0; j < NF; j++) begin
                if (j < i) ssg_win[i] = ssg_win[i] && (!ssg_m[j] || ssg_gt[i][j]);
                if (j > i) ssg_win[i] = ssg_win[i] && (!ssg_m[j] || !ssg_gt[j][i]);
            end
            if (ssg_win[i]) begin ssg_hit = 1'b1; ssg_hd = ssg_hd | fdt[i][3:0]; end
        end
    end
    always_ff @(posedge clk) if (sus == 6'd12) begin ssg_hit_q <= ssg_hit; ssg_hd_q <= ssg_hd; end
    logic [AW-1:0] fuse_tgt_q;
    always_ff @(posedge clk) if (fuse_go) fuse_tgt_q <= fuse_tgt;
    // merged word (rdata = word A of the target, read the clock before)
    logic [W_WORD-1:0] fused;
    logic [7:0] fd; logic [3:0] fk;
    always_comb begin
        fused = rdata; fd = fdt[fuse_idx_q]; fk = fkind[fuse_idx_q];
        unique case (fk)
            4'd0:  fused[F_DT +: 3]   = fd[6:4];
            4'd1:  fused[F_MUL +: 4]  = fd[3:0];
            4'd2:  fused[F_TL +: 7]   = fd[6:0];
            4'd3:  fused[F_AR +: 5]   = fd[4:0];
            4'd4:  fused[F_KS +: 2]   = fd[7:6];
            4'd5:  begin fused[F_DR +: 5] = fd[4:0]; if (NCH == 6 || OPM) fused[F_AM] = fd[7]; end
            4'd6:  fused[F_SR +: 5]   = fd[4:0];
            4'd7:  fused[F_RR +: 4] = fd[3:0];
            4'd9:  fused[F_SL +: 4] = fd[7:4];
            4'd8:  fused[F_SSG +: 4]  = fd[3:0];
            4'd11: fused[F_FB +: 3]   = fd[5:3];
            default: fused[F_ALG +: 3] = fd[2:0];
        endcase
    end

    // ---------------------------------------------------------------- reads of the stream and latches of the words
    // word A of the slot is the output of the bank (valid from clock 12 to 19 of the stream); the B words are read earlier
    logic [W_WORD-1:0] Ak;
    assign Ak = rdata;
    // copy of ALG and FB per channel, written together with the bank (same clock as the merge)
    logic [2:0] sh_alg [NCH], sh_algr [NCH], sh_fb [NCH];   // ALG for the carriers, ALG for the routing, FB
    logic [CW-1:0] fuse_ch_q;
    assign fuse_ch_q = CW'(int'(fuse_tgt_q[SW-1:0]) - 3 * NCH);   // slot S4 = 3*NCH + channel
    always_ff @(posedge clk)
        if (ss_we_g2) begin for (int i = 0; i < NCH; i++) begin sh_alg[i] <= g2_new[SG2_ALG + 3*i +: 3]; sh_algr[i] <= g2_new[SG2_ALGR + 3*i +: 3]; sh_fb[i] <= g2_new[SG2_FB + 3*i +: 3]; end end
        else if (flush_clr) begin for (int i = 0; i < NCH; i++) begin sh_alg[i] <= '0; sh_algr[i] <= '0; sh_fb[i] <= '0; end end
        else if (fuse_v_q && !fuse_blk_q) begin
            if (fk == 4'd11) begin sh_fb[fuse_ch_q] <= fd[5:3]; sh_algr[fuse_ch_q] <= fd[2:0]; end
            if (fk == 4'd12) sh_alg[fuse_ch_q] <= fd[2:0];
        end
    initial begin for (int i = 0; i < NCH; i++) begin sh_alg[i] = '0; sh_algr[i] = '0; sh_fb[i] = '0; end end
    // fnum/blk used by the EG (kc) and the PG: channel copy from its own word, or the special copy for S1/S3/S2 of ch2 in CH3 mode
    logic use_own_k;
    assign use_own_k = (ch_k == CW'(2)) && (op_k != 2'd3) && mode_snap[op_k == 2'd0 ? 0 : op_k == 2'd1 ? 1 : 2];
    // with 12 slots the copy taken at the turn counts from the next round (word); with 24 from this round (m14 on the
    // YM2612 reference with the sample window: same deadlines, effect one sample earlier)
    logic [10:0] fnum_k; logic [2:0] blk_k;
    assign fnum_k = (NCH == 6) ? (use_own_k ? cp_fn_sp  : cp_fn_ch)  : (use_own_k ? Ak[F_FNUM2 +: 11] : Ak[F_FNUM +: 11]);
    assign blk_k  = (NCH == 6) ? (use_own_k ? cp_blk_sp : cp_blk_ch) : (use_own_k ? Ak[F_BLK2 +: 3]   : Ak[F_BLK +: 3]);
    logic [4:0] kc_k;
    assign kc_k = rm_kc(blk_k, fnum_k);

    // ---------------------------------------------------------------- 2151 (docs/07 sections 6-10): its own LFO, noise, DT2 outside the bank
    // declarations (the blocks are below); all zero in the other models (g_no_opm)
    logic [7:0]  lfo_phr; logic [15:0] lfo_pre; logic lfo_x2, lfo_clk_q, lfo_sq0, ne_q;   // phase; down counter of the prescaler; double step; clock fired; old bit 0 of the square; NE of the noise
    logic [3:0]  lfo_xc; logic [1:0] lfrq_wc, lfrq_wc_q;                                              // LFO clocks (mod 16); counter of the writes of LFRQ and its consumed copy
    logic [7:0]  lfrq_r; logic [6:0] amd_r, pmd_r; logic [1:0] lfo_w; logic [4:0] nfrq_r; logic ne_r;
    logic noise_k; logic [13:0] nz;
    // noise (docs/07 section 9): register of 16 + 1 bits, counter of the half samples and its terminal counts, NFRQ of the tick before,
    // one-bit states, output sign; windows of the noise byte (x2 = 1, x2 = 0 being collected, x2 = 0 ready)
    logic [16:0] nx; logic [4:0] nc, ntl, nts, nfo;
    logic nhp, nprun, nfirst, npend, nready, nprev_run, ncur_all, nprev_all, neo_inj, neo_r2, noe_act, noe_cnt, nfe, nlh2, nsign;
    logic [15:0] nw1, nws, nw0;
    logic [14:0] am_prod, am_prod_n; logic [15:0] pm_prod, pm_prod_n;                                       // pm_prod: [15] sign, [14:0] magnitude; *_n: accumulators of the serial MAC
    logic [7:0]  am_w_q; logic [7:0] lfo_nz, lfrq_l; logic [8:0] pm_w_q; logic [2:0] lfo_g;
    logic [1:0]  dt2_op [NSLOT]; logic [1:0] dt2_k;
    logic [10:0] am_att, am_att_q; logic signed [13:0] pm_steps_k;
    logic [4:0]  kcp_q;                                   // key code of the note reached after DT2 and PM (PG, below)
    assign dt2_k = dt2_op[k];
    // ---------------------------------------------------------------- EG (stage 1 at sus 14, outputs at 18)
    logic [9:0] eg_att; logic [1:0] eg_ph, eg_konp, eg_koffp, eg_rkind; logic [2:0] eg_rcnt, eg_pgset;
    logic eg_keyed, eg_sel, eg_inv, eg_hold, eg_inst; logic [9:0] eg_out;
    // 2151: key-on with its effect one round after it is taken, as with 12 slots (probe D8: with an immediate effect the sound
    // started one sample early)
    rm_eg #(.KON_FAST(NCH == 6), .OPM(OPM)) u_eg(.clk(clk), .pre0(sus == 6'd12), .pre1(sus == 6'd13), .start(sus == 6'd14), .s15(sus == 6'd15), .s16(sus == 6'd16),
        .att(Ak[F_ATT +: 10]), .ph(Ak[F_EPH +: 2]), .keyed(Ak[F_KEYED]), .sel(Ak[F_SEL]), .inv(Ak[F_INV]), .hold(Ak[F_HOLD]),
        .konp(Ak[F_KONP +: 2]), .koffp(Ak[F_KOFFP +: 2]),
        .rkind(Ak[F_RKIND +: 2]), .rcnt(Ak[F_RCNT +: 3]),
        .ar(Ak[F_AR +: 5]), .dr(Ak[F_DR +: 5]), .sr(Ak[F_SR +: 5]), .rr(Ak[F_RR +: 4]), .sl(Ak[F_SL +: 4]), .ssg(Ak[F_SSG +: 4]),
        .ks(Ak[F_KS +: 2]), .kc(OPM ? kcp_q : kc_k), .gtick(mode_g ? 1'b0 : gtick),
        .cnt(mode_g ? RST_CNT : egcnt_k), .kon_req((fl_any | rst) ? Ak[F_KEYED] : kon_snap),
        .att_n(eg_att), .ph_n(eg_ph), .keyed_n(eg_keyed), .sel_n(eg_sel), .inv_n(eg_inv), .hold_n(eg_hold),
        .konp_n(eg_konp), .koffp_n(eg_koffp), .rkind_n(eg_rkind), .rcnt_n(eg_rcnt), .inst_n(eg_inst),
        .pgcnt_set(eg_pgset), .eg_out(eg_out));

    // ---------------------------------------------------------------- PG (stage A at sus 14, new phase at 19)
    // the modulated fnum*2 stays at 12 bits (m48: 7FF at PMS 7 and block 2 wraps low on the reference, it does not saturate)
    logic [18:0] shf; logic [16:0] base_k, inc1, inc1_q, ma_q; logic [4:0] dtv_k; logic [3:0] mb_q;
    // LFO PM (six channels, m46-m51 on the YM2612 reference): table T[PMS][q] of small integers and shift s[PMS]; offset in
    // the fnum*2 domain = (sum over the bits i of fnum[10:4] of ((T << i) >> 2)) >> s, with T: PMS 1 {0,0,1,1,1,1}, 2 {0,1,1,1,2,2},
    // 3 {1,1,2,2,3,3}, 4 {1,2,2,2,3,4}, 5..7 {2,3,4,4,5,6} (q = 2..7; q 0,1 = 0) and s = 2 (PMS 1..5), 1 (PMS 6), 0 (PMS 7).
    // Truncation per bit at 1/4 (m50: at PMS 3 with F7 = 6 it is 1, with 11 it is 1, with 12 it is 2) and then the shift.
    logic [2:0]  pm_t; logic [1:0] pm_s; logic [12:0] pm_sum, pm_mag, fnum_x2w; logic [11:0] fnum_x2;
    function automatic logic [2:0] pm_table(input logic [2:0] pms, input logic [2:0] q);
        unique case (pms)
            3'd1: pm_table = (q >= 3'd4) ? 3'd1 : 3'd0;
            3'd2: pm_table = (q <= 3'd2) ? 3'd0 : (q <= 3'd5) ? 3'd1 : 3'd2;
            3'd3: pm_table = (q <= 3'd1) ? 3'd0 : (q <= 3'd3) ? 3'd1 : (q <= 3'd5) ? 3'd2 : 3'd3;
            3'd4: pm_table = (q <= 3'd1) ? 3'd0 : (q == 3'd2) ? 3'd1 : (q <= 3'd5) ? 3'd2 : (q == 3'd6) ? 3'd3 : 3'd4;
            3'd5, 3'd6, 3'd7: pm_table = (q <= 3'd1) ? 3'd0 : (q == 3'd2) ? 3'd2 : (q == 3'd3) ? 3'd3 : (q <= 3'd5) ? 3'd4 : (q == 3'd6) ? 3'd5 : 3'd6;
            default: pm_table = 3'd0;
        endcase
    endfunction
    // PM in stages (sus 11, 12, 13; copies of fnum and PMS stable from the turn): all in one clock, from k to the PMS of the
    // channel, the table, the sum, the fnum, the block and the detune, it was worth 14.2 ns (setup -4.356 on the 2612,
    // against +0.724 without LFO). With three channels the fnum*2 enters directly as before the LFO.
    // ---- PG of the 2151 (docs/07 section 6): index = note x 64 + KF + DT2 + PM, carry into the octave, 12 x 64 table, shift, kc'
    // sus 9: idx_pre (note, KF, DT2); sus 10: idx13 (+ PM, signed); sus 11: carry, octave', index', kc'; sus 12: table;
    // sus 13: base increment (octave shift, saturations); sus 14: inc1 with the detune, as the OPN branch
    logic [6:0]  kc_opm; logic [5:0] kf_opm; logic [3:0] nota13; logic [9:0] dt2off;
    assign kc_opm = cp_fn_ch[10:4];
    assign kf_opm = {cp_fn_ch[3:0], cp_blk_ch[1:0]};
    assign nota13 = kc_opm[3:0] - {2'b0, kc_opm[3:2]};                 // code - code/4: 0,1,2,3,3,4,5,6,6,7,8,9,9,10,11,12 (measured)
    assign dt2off = (dt2_k == 2'd1) ? 10'd384 : (dt2_k == 2'd2) ? 10'd500 : (dt2_k == 2'd3) ? 10'd608 : 10'd0;
    logic [10:0] idx_pre_q; logic signed [13:0] idx13_q, idx13_s; logic signed [4:0] octp, octp_q; logic [9:0] idxp, idxp_q; logic [4:0] kcp;
    logic [3:0]  rowp; logic [1:0] rowd3; logic [11:0] tab_q; logic [16:0] base_opm, base_opm_q;
    always_comb begin
        idx13_s = $signed({3'b0, idx_pre_q}) + pm_steps_k;
        octp    = $signed({2'b0, kc_opm[6:4]}) + ((idx13_q >= 14'sd768) ? 5'sd1 : (idx13_q < 14'sd0) ? -5'sd1 : 5'sd0);
        idxp    = (idx13_q >= 14'sd768) ? 10'(idx13_q - 14'sd768) : (idx13_q < 14'sd0) ? 10'(idx13_q + 14'sd768) : 10'(idx13_q);
        rowp    = idxp[9:6];
        rowd3   = (rowp >= 4'd9) ? 2'd3 : (rowp >= 4'd6) ? 2'd2 : (rowp >= 4'd3) ? 2'd1 : 2'd0;
        kcp     = (octp > 5'sd7) ? 5'd31 : (octp < 5'sd0) ? 5'd0 : {octp[2:0], rowd3};   // octave 8 saturated: kc 31 [ASSUMED]
        // octave' >= 8: 82976 = table[767] << 5 (measured, docs/07 section 6); octave' < 0: table[0] >> 2 [ASSUMED, not measurable on the
        // reference with DT2; the negative PM at octave 0 is open]; octaves 0 and 1: truncated right shift (measured)
        if (octp_q > 5'sd7)      base_opm = 17'd82976;
        else if (octp_q < 5'sd0) base_opm = 17'(12'd1299 >> 2);
        else if (octp_q >= 5'sd2) base_opm = 17'({5'b0, tab_q} << (octp_q - 5'sd2));
        else                      base_opm = 17'({5'b0, tab_q} >> (5'sd2 - octp_q));
    end
    always_ff @(posedge clk) begin
        if (sus == 6'd9)  idx_pre_q <= {nota13, 6'b0} + {5'b0, kf_opm} + {1'b0, dt2off};
        if (sus == 6'd10) idx13_q <= idx13_s;
        if (sus == 6'd11) begin octp_q <= octp; idxp_q <= idxp; kcp_q <= kcp; end
        if (sus == 6'd12) tab_q <= rm_opm_tab(idxp_q);
        if (sus == 6'd13) base_opm_q <= base_opm;
    end
    initial begin idx_pre_q = '0; idx13_q = '0; octp_q = '0; idxp_q = '0; kcp_q = '0; tab_q = '0; base_opm_q = '0; end
    logic [2:0] pm_t_q; logic [1:0] pm_s_q; logic [12:0] pm_mag_q; logic [11:0] fx2_q, fx2_k;
    always_ff @(posedge clk) begin
        if (sus == 6'd11) begin pm_t_q <= pm_t; pm_s_q <= pm_s; end
        if (sus == 6'd12) pm_mag_q <= pm_mag;
        if (sus == 6'd13) fx2_q <= fnum_x2;
    end
    assign fx2_k = (NCH == 6) ? fx2_q : {fnum_k, 1'b0};
    always_comb begin
        pm_t   = (NCH == 6) ? pm_table(pms[ch_k], lfo_pos_p[5] ? ~lfo_pos_p[4:2] : lfo_pos_p[4:2]) : 3'd0;
        pm_s   = (pms[ch_k] == 3'd7) ? 2'd0 : (pms[ch_k] == 3'd6) ? 2'd1 : 2'd2;
        pm_sum = 13'd0;
        for (int i = 0; i < 7; i++) if (fnum_k[4 + i]) pm_sum = pm_sum + 13'((int'(pm_t_q) << i) >> 2);
        pm_mag = pm_sum >> pm_s_q;
        fnum_x2w = lfo_pos_p[6] ? ({1'b0, fnum_k, 1'b0} - pm_mag_q) : ({1'b0, fnum_k, 1'b0} + pm_mag_q);
        fnum_x2 = fnum_x2w[11:0];
        shf    = {7'b0, fx2_k} << blk_k;
        base_k = OPM ? base_opm_q : shf[18:2];
        dtv_k  = rm_dt(OPM ? kcp_q : kc_k, Ak[F_DT + 1 -: 2]);
        inc1   = Ak[F_DT + 2] ? (base_k - {12'b0, dtv_k}) : (base_k + {12'b0, dtv_k});
    end
    (* multstyle = "dsp" *) logic [20:0] prod;
    logic [20:0] prod_q;
    logic [2:0]  pgcnt_eff;
    logic [19:0] ph_new;
    assign pgcnt_eff = (eg_pgset != 3'd0) ? eg_pgset : Ak[F_PGCNT +: 3];
    // SSG, slow attack (probes ssgtrace/ssg08b): phase held at zero while on, keyed, ATT and att >= 512 (modes without
    // alternate); the sound starts with phase 0 in the round of the step that goes below 512
    logic pg_hold0;
    // only modes 8 and 12 (probe f7: in mode 13 the phase runs during the slow attack, at the crossing of 512 the output is already mid-sine)
    // with the attenuation BEFORE the step of this round (f5/f7: slow attack), but not in the round of the instantaneous attack
    // (AR 31: probe f6, mode 8: at the first round the phase already runs, 12 at sample 2 and not 0)
    assign pg_hold0 = Ak[F_SSG + 3] && !Ak[F_SSG + 1] && !Ak[F_SSG + 0] && Ak[F_KEYED] && (Ak[F_EPH +: 2] == PH_ATT) && (Ak[F_ATT +: 10] >= 10'd512) && !eg_inst;
    always_ff @(posedge clk) begin
        if (sus == 6'd14) inc1_q <= inc1;
        if (sus == 6'd15) begin ma_q <= (Ak[F_MUL +: 4] == 4'd0) ? {1'b0, inc1_q[16:1]} : inc1_q; mb_q <= (Ak[F_MUL +: 4] == 4'd0) ? 4'd1 : Ak[F_MUL +: 4]; end
        if (sus == 6'd16) prod_q <= prod;
        if (sus == 6'd18) ph_new <= (pgcnt_eff == 3'd1 || pg_hold0 || mode_g) ? 20'd0 : (Ak[F_PH +: 20] + prod_q[19:0]);
    end
    assign prod = ma_q * mb_q;
    logic [W_WORD-1:0] Ak_new;
    always_comb begin
        Ak_new = Ak;
        Ak_new[F_ATT +: 10] = eg_att; Ak_new[F_EPH +: 2] = eg_ph; Ak_new[F_KEYED] = eg_keyed; Ak_new[F_SEL] = eg_sel;
        Ak_new[F_INV] = eg_inv; Ak_new[F_HOLD] = eg_hold;
        // fields without readers: zero in the bank
        Ak_new[F_HIPRV] = 1'b0; Ak_new[F_SIL] = 1'b0; Ak_new[F_ENTRY] = 1'b0; Ak_new[F_IDLE +: 2] = 2'd0; Ak_new[F_HILAT +: 6] = 6'd0;
        Ak_new[F_KONP +: 2] = eg_konp; Ak_new[F_KOFFP +: 2] = eg_koffp;
        Ak_new[F_RKIND +: 2] = eg_rkind; Ak_new[F_RCNT +: 3] = eg_rcnt;
        Ak_new[F_PH +: 20] = ph_new;
        Ak_new[F_PGCNT +: 3] = (pgcnt_eff == 3'd0) ? 3'd0 : pgcnt_eff - 3'd1;
        Ak_new[F_FNUM +: 11] = cp_fn_ch; Ak_new[F_BLK +: 3] = cp_blk_ch; Ak_new[F_FNUM2 +: 11] = cp_fn_sp; Ak_new[F_BLK2 +: 3] = cp_blk_sp;
    end
    // SSG-EG mode seen by the extra contribution: that of the entry taken and not yet merged, if any (probe rstssg)
    logic [3:0] ssg_eff;
    assign ssg_eff = ssg_hit_q ? ssg_hd_q : Ak[F_SSG +: 4];
    // word at rest: as after reset, with the fnum copies of the turn and, out of reset, the registered key-on
    logic [W_WORD-1:0] Ak_rst;
    always_comb begin
        Ak_rst = init_word_a();
        Ak_rst[F_HIPRV] = 1'b0;
        Ak_rst[F_FNUM +: 11] = cp_fn_ch; Ak_rst[F_BLK +: 3] = cp_blk_ch; Ak_rst[F_FNUM2 +: 11] = cp_fn_sp; Ak_rst[F_BLK2 +: 3] = cp_blk_sp;
        if (!under && kon_snap) begin Ak_rst[F_KEYED] = 1'b1; Ak_rst[F_KONP +: 2] = 2'd2; Ak_rst[F_PGCNT +: 3] = 3'd2; end
        // SSG-EG modes 8 and C, held note, reset begun less than 11 ticks ago: one extra contribution at the next turn
        Ak_rst[F_SIL] = ~rh[11] & ssg_eff[3] & ~ssg_eff[1] & ~ssg_eff[0] & Ak[F_KEYED];
    end
    logic flush_x;
    assign flush_x = Ak[F_SIL];

    // ---------------------------------------------------------------- operator (stage 0 at sus 16, output at 25)
    logic [2:0] alg_k, fb_k, alg_c;
    // routing: the copy is cleared by flush_clr 12 ticks after the start of the reset; after the release it is what
    // has been written (probe puwr)
    assign alg_k = sh_algr[ch_k];
    assign fb_k  = sh_fb[ch_k];
    assign alg_c = under  ? 3'd0 : sh_alg[ch_k];           // choice of the carriers
    // modulators of slot k according to algorithm and operator (fig. 2-3 of the OPN manual, measured docs/02)
    logic mA_on, mB_on, carrier_k;
    logic [SW-1:0] mA_slot, mB_slot, sl1_k, sl2_k, sl3_k;
    // field of the B word of the modulator: 0 last output, 1 one round before, 2 two rounds before (m33 on the YM2612 reference; 12 slots: 1)
    logic [1:0] mA_fld, mB_fld;
    // 2151: the rounds of the modulator output per link, measured (probe D13, modulator in steady state), are those of the six
    // channels (LNK): no table of its own
    localparam bit LNK = (NCH == 6) || OPM;   // 2151: same rounds of the modulator output as the six channels (probe D13)
    assign sl1_k = SW'(ch_k);                           // S1 of the channel
    assign sl3_k = SW'(POS_S3 * NCH) + SW'(ch_k);       // S3
    assign sl2_k = SW'(POS_S2 * NCH) + SW'(ch_k);       // S2
    always_comb begin
        mA_on = 1'b0; mB_on = 1'b0; mA_slot = sl1_k; mB_slot = sl1_k; carrier_k = 1'b0; mA_fld = 2'd1; mB_fld = 2'd1;
        unique case (opn_k)
            2'd0: carrier_k = (alg_c == 3'd7);                                                        // S1: feedback
            2'd2: begin                                                                               // S2
                mA_on = (alg_k == 3'd0) || (alg_k == 3'd3) || (alg_k == 3'd4) || (alg_k == 3'd5) || (alg_k == 3'd6);
                mA_slot = sl1_k;                                                                      // S1 (MOD1)
                carrier_k = (alg_c >= 3'd4);
            end
            2'd1: begin                                                                               // S3
                unique case (alg_k)
                    3'd0, 3'd2: begin mA_on = 1'b1; mA_slot = sl2_k; if (LNK) mA_fld = 2'd0; end      // S2 (MOD0)
                    3'd1: begin mA_on = 1'b1; mB_on = 1'b1; mA_slot = sl1_k; mB_slot = sl2_k; if (LNK) mB_fld = 2'd0; end   // S1 (MOD1) + S2 (MOD0)
                    3'd5: begin mA_on = 1'b1; mA_slot = sl1_k; if (LNK) mA_fld = 2'd2; end            // S1 (MOD2)
                    default: ;
                endcase
                carrier_k = (alg_c >= 3'd5);
            end
            default: begin                                                                            // S4
                unique case (alg_k)
                    3'd0, 3'd1, 3'd4: begin mA_on = 1'b1; mA_slot = sl3_k; if (LNK) mA_fld = 2'd0; end                 // S3 (MOD0)
                    3'd2: begin mA_on = 1'b1; mB_on = 1'b1; mA_slot = sl1_k; mB_slot = sl3_k; if (LNK) begin mA_fld = 2'd0; mB_fld = 2'd0; end end   // S1 + S3 (MOD0)
                    3'd3: begin mA_on = 1'b1; mB_on = 1'b1; mA_slot = sl2_k; mB_slot = sl3_k; if (LNK) mB_fld = 2'd0; end   // S2 (MOD1) + S3 (MOD0)
                    3'd5: begin mA_on = 1'b1; mA_slot = sl1_k; if (LNK) mA_fld = 2'd0; end            // S1 (MOD0)
                    default: ;
                endcase
                carrier_k = 1'b1;
            end
        endcase
    end
    // stage 0 (sus 16): sum of the modulators >> 1, or feedback >> (10 - FB)
    // The B words leave the bank at sus 9 (slot k), 10 (modulator 1) and 11 (modulator 2): the sum is done as they come
    // out. S1 (feedback): the two outputs of the slot, at sus 9. The others: first modulator at sus 10, plus the second
    // at sus 11. b0_q = output of the last round of the slot, for the new B word.
    logic signed [14:0] r_m0, r_m1, r_m2, r_sel, msum, ms_x, ms_y, sh_sum;
    logic [13:0] b0_q, b1_q;
    logic        ms_gate, ms_ld;
    logic [1:0]  ms_fld;
    assign r_m0 = $signed({rdata[F_MOD0 + 13], rdata[F_MOD0 +: 14]});
    assign r_m1 = $signed({rdata[F_MOD1 + 13], rdata[F_MOD1 +: 14]});
    assign r_m2 = $signed({rdata[F_MOD2 + 13], rdata[F_MOD2 +: 14]});
    always_comb begin
        ms_x = 15'sd0; ms_gate = 1'b0; ms_ld = 1'b0; ms_fld = 2'd1;
        if (op_k == 2'd0) begin
            if (sus == 6'd9) begin ms_x = r_m0; ms_gate = 1'b1; ms_ld = 1'b1; end
        end else begin
            if (sus == 6'd10) begin ms_gate = mA_on; ms_ld = 1'b1; ms_fld = mA_fld; end
            if (sus == 6'd11) begin ms_x = msum; ms_gate = mB_on; ms_ld = 1'b1; ms_fld = mB_fld; end
        end
        r_sel = (ms_fld == 2'd0) ? r_m0 : (ms_fld == 2'd2) ? r_m2 : r_m1;
        ms_y = ms_gate ? r_sel : 15'sd0;
    end
    always_ff @(posedge clk) begin
        if (sus == 6'd9) begin b0_q <= rdata[F_MOD0 +: 14]; b1_q <= rdata[F_MOD1 +: 14]; end
        if (ms_ld) msum <= ms_x + ms_y;
    end
    logic [9:0] term_q;
    always_comb begin
        if (op_k == 2'd0) sh_sum = (fb_k == 3'd0) ? 15'sd0 : (msum >>> (4'd10 - {1'b0, fb_k}));
        else sh_sum = msum >>> 1;
    end
    logic [9:0] idx_q; logic [13:0] tleg_q; logic [13:0] att_q;
    (* romstyle = "logic" *) logic [11:0] ls_q;   // logsin table (256 x 12): kept in logic by the module attribute AUTO_ROM_RECOGNITION OFF (in the source, no project setting); romstyle alone is ignored by Quartus 17 (measured 2026-11-25: 2 M10K)
    (* romstyle = "logic" *) logic [9:0]  bs_q;   // exp base (32 x 10): the same (too small to be inferred)
    (* romstyle = "logic" *) logic [5:0]  dl_q;   // exp delta (256 x 6): the same
    logic [9:0] ex_q; logic [13:0] op_out;
    // sign and shift: idx_q (loaded at sus 19) and att_q (at sus 21) stay stable until the next turn
    logic sgn5; logic [5:0] sh5_q;
    assign sgn5 = idx_q[9];
    assign sh5_q = att_q[13:8];
    logic [12:0] vsh;
    always_ff @(posedge clk) begin
        if (sus == 6'd16) term_q <= sh_sum[9:0];
        if (sus == 6'd19) idx_q <= (flush_x ? 10'd0 : ph_new[19:10]) + term_q;
        if (sus == 6'd19) tleg_q <= flush_x ? 14'd0 : ({2'b0, Ak[F_TL +: 7], 5'b0} + {2'b0, eg_out, 2'b0} + ((NCH == 6 && Ak[F_AM]) ? {5'b0, lfo_am_q, 2'b0} : (OPM && Ak[F_AM]) ? {1'b0, am_att_q, 2'b0} : 14'd0));
        if (sus == 6'd20) ls_q <= rm_logsin(idx_q[8] ? ~idx_q[7:0] : idx_q[7:0]);
        if (sus == 6'd21) att_q <= {2'b0, ls_q} + tleg_q;
        if (sus == 6'd22) begin bs_q <= rm_exp_base(~att_q[7:3]); dl_q <= rm_exp_dlt(~att_q[7:0]); end
        if (sus == 6'd23) ex_q <= bs_q + {4'd0, dl_q};
        if (sus == 6'd24) op_out <= pu_zero ? 14'd0 : noise_k ? (nsign ? ~nz : nz) : (sgn5 ? (14'd0 - {1'b0, vsh}) : {1'b0, vsh});
    end
    assign vsh = (sh5_q >= 6'd13) ? 13'd0 : ({1'b1, ex_q, 2'b00} >> sh5_q[3:0]);
    logic [W_WORD-1:0] Bk_new;
    always_comb begin
        Bk_new = '0;                               // of the B word only the last three outputs are needed
        Bk_new[F_MOD0 +: 14] = op_out;
        Bk_new[F_MOD1 +: 14] = b0_q;
        if (NCH == 6 || OPM) Bk_new[F_MOD2 +: 14] = b1_q;   // with 12 slots the field stays at zero (identical netlist); 2151: S3 <- S1 two rounds before
    end
    logic carrier_q;
    always_ff @(posedge clk) if (sus == 6'd16) carrier_q <= carrier_k;

    // ---------------------------------------------------------------- registers of the six-channel models
    // $B4-$B6 (+ part): pan L [7], pan R [6], AMS [5:4], PMS [2:0]; $22: LFO enable [3] and frequency [2:0];
    // $2A DAC data, $2B bit 7 DAC on (channel 6 is replaced by the DAC). Latencies: immediate for now, [TO MEASURE]
    // on the six-channel reference. With NCH = 3 none of this exists in the silicon.
    logic        pan_l [NCH], pan_r [NCH];
    logic [1:0]  ams [NCH];
    logic [2:0]  pms [NCH];
    logic        lfo_en, dac_en;
    // LFO: 7-bit position and sample prescaler (m40-m42 on the YM2612 reference); lfo_am = attenuation of the triangle
    // already reduced by the AMS of the current channel, in EG units
    logic [6:0]  lfo_pos, lfo_pos_k, lfo_pos_p, lfo_tri, lfo_am, lfo_am_q;   // lfo_am_q: copy at sus 17 for the current slot
    logic [7:0]  lfo_cnt;                    // sample prescaler (8 bits: room for an early or late start)
    function automatic logic [6:0] lfo_period(input logic [2:0] f);
        unique case (f)
            // periods measured on the YM2612 reference (m44: f = 7 -> 768 samples per round of 128 positions, f = 6 -> 1152): 6 and 9,
            // i.e. one more than the catalogue value {108, 77, 71, 67, 62, 44, 8, 5}; the other six follow the same law [TO MEASURE]
            3'd0: lfo_period = 7'd109; 3'd1: lfo_period = 7'd78; 3'd2: lfo_period = 7'd72; 3'd3: lfo_period = 7'd68;
            3'd4: lfo_period = 7'd63;  3'd5: lfo_period = 7'd45; 3'd6: lfo_period = 7'd9;  default: lfo_period = 7'd6;
        endcase
    endfunction
    logic [2:0]  lfo_f;
    logic [8:0]  dac_d;      // 9-bit value of the DAC: {~data[7], data[6:0], 1}; 0 at reset (m25 on the YM2612 reference: DAC on
                             // without data written sounds 0, which no data produces)
    generate if (NCH == 3) begin : g_mono_regs
        assign lfo_pos = '0; assign lfo_pos_k = '0; assign lfo_pos_p = '0; assign lfo_cnt = '0; assign lfo_tri = '0; assign lfo_am = '0; assign lfo_am_q = '0;
        always_comb begin
            for (int i = 0; i < NCH; i++) begin pan_l[i] = 1'b1; pan_r[i] = 1'b1; ams[i] = 2'd0; pms[i] = 3'd0; end
            lfo_en = 1'b0; lfo_f = 3'd0; dac_en = 1'b0; dac_d = 9'd0;
        end
    end else if (OPM) begin : g_opm_regs
        assign lfo_pos = '0; assign lfo_pos_k = '0; assign lfo_pos_p = '0; assign lfo_cnt = '0; assign lfo_tri = '0; assign lfo_am = '0; assign lfo_am_q = '0;
        always_comb begin lfo_en = 1'b0; lfo_f = 3'd0; dac_en = 1'b0; dac_d = 9'd0; end
        // registers written at the internal cen of the data write [ASSUMED], cleared by reset (measured: reset clears everything, docs/07 section 12):
        // $0F NE (bit 7) NFRQ (bits 4-0); $18 LFRQ; $19 AMD (bit 7 = 0) / PMD (bit 7 = 1); $1B W (bits 1-0); $20+ch RL (bit 6 L, bit 7 R);
        // $38+ch PMS (bits 6-4) AMS (bits 1-0); $C0+op DT2 (bits 7-6)
        always_ff @(posedge clk) begin
            if (rst) begin
                for (int i = 0; i < NCH; i++) begin pan_l[i] <= 1'b0; pan_r[i] <= 1'b0; ams[i] <= 2'd0; pms[i] <= 3'd0; end
                for (int i = 0; i < NSLOT; i++) dt2_op[i] <= 2'd0;
                lfrq_r <= '0; amd_r <= '0; pmd_r <= '0; lfo_w <= '0; nfrq_r <= '0; ne_r <= 1'b0; lfrq_wc <= '0;
            end else if (ss_we_g4 || ss_we_g8 || ss_we_g9) begin
                if (ss_we_g4) for (int i = 0; i < NCH; i++) begin pan_l[i] <= g4_new[SG4_PANL + i]; pan_r[i] <= g4_new[SG4_PANR + i]; ams[i] <= g4_new[SG4_AMS + 2*i +: 2]; pms[i] <= g4_new[SG4_PMS + 3*i +: 3]; end
                if (ss_we_g8) begin lfrq_wc <= g8_new[SG8_LTOG +: 2]; lfrq_r <= g8_new[SG8_LFRQ +: 8]; amd_r <= g8_new[SG8_AMD +: 7]; pmd_r <= g8_new[SG8_PMD +: 7]; lfo_w <= g8_new[SG8_W +: 2]; nfrq_r <= g8_new[SG8_NFRQ +: 5]; ne_r <= g8_new[SG8_NE]; end
                if (ss_we_g9) for (int i = 0; i < NSLOT; i++) dt2_op[i] <= g9_new[SG9_DT2 + 2*i +: 2];
            end else if (wr_i) begin
                if (wr_addr[7:3] == 5'b00100) begin pan_l[CW'(wr_addr[2:0])] <= wr_data[6]; pan_r[CW'(wr_addr[2:0])] <= wr_data[7]; end
                if (wr_addr[7:3] == 5'b00111) begin pms[CW'(wr_addr[2:0])] <= wr_data[6:4]; ams[CW'(wr_addr[2:0])] <= wr_data[1:0]; end
                if (wr_addr == 8'h0F) begin ne_r <= wr_data[7]; nfrq_r <= wr_data[4:0]; end
                if (wr_addr == 8'h18) begin lfrq_r <= wr_data; lfrq_wc <= lfrq_wc + 2'd1; end
                if (wr_addr == 8'h19) begin if (wr_data[7]) pmd_r <= wr_data[6:0]; else amd_r <= wr_data[6:0]; end
                if (wr_addr == 8'h1B) lfo_w <= wr_data[1:0];
                if (wr_addr[7:5] == 3'b110) dt2_op[wr_addr[4:0]] <= wr_data[7:6];
            end
        end
        // CLOCKED LFO (measured: probes D24n/q/r/s/t/u, D5; docs/07 section 8): a whole 8-bit phase (lfo_phr) and a DOWN COUNTING
        // PRESCALER ARMED BY THE WRITE OF LFRQ (lfo_pre): at the point P (tick 2 of lfo_g 1) that consumes the write, 2^(15 - e) - 1
        // is loaded (e = LFRQ[7:4]); it counts down at every following P and the CLOCK fires when it reaches zero (with e = 15 at
        // that very P), then reloads 2^(15 - e): one clock every 2^(15 - e) cycles of 8 samples; a rewrite, even of the same value,
        // arms it again (D24u). At reset lfo_pre = 2^15 - 1 [ASSUMED]: with LFRQ 00 the phase stands still (D24t: 30 cycles). The
        // phase advances by 1 step, plus one when bit (3 - tz) of m (m = LFRQ[3:0]) is one, tz being the number of low zeros of the
        // clock counter x (4 bits, lfo_xc), which counts the clocks FROM RESET and is NOT cleared by the writes of LFRQ (D32/D33:
        // rewrites and changes of value with the LFO running; tz > 3: no extra step): on average (16 + m) / 16 steps per clock,
        // without an accumulator. [OPEN] docs/07 section 14: one case of a write falling in lfo_g 6 (D24r).
        // Waveforms (W): 0 sawtooth, 1 square, 2 triangle, 3 noise (noise byte).
        // For AM the waveform is the attenuation (0 = full); for PM sign and magnitude. GRID OF 8 SAMPLES (measured, D24b/d/e/f): the
        // products wave x AMD and wave x PMD are valid from sample G, G mod 8 = 6 from the release of reset (lfo_g counts the samples);
        // AMD and PMD enter the product through a SERIAL MAC (measured, D24f1): for every bit of the depth, from 6 to 0, two bits per
        // sample in samples G-5 .. G-2, eight steps at consecutive ticks adding bit x wave[i] x 2^(i + k) while reading the live
        // register (a write inside the window gives the same partial product as the reference); the noise byte is reloaded and the
        // waves are snapshotted at G-5 before the first step; the product is loaded at the cutoff of tick LFO_LOAD_TICK of G (no DSP).
        // The PM has the same sequence shifted by 4 samples. LFRQ is copied at the clock (tick 2 of G-6: a write up to tick 21 of G-7
        // gets in, one at tick 4 of G-6 does not; D24r).
        logic [7:0] lfo_ph, am_w; logic [8:0] pm_w; logic [3:0] lfo_x; logic lfo_x2n, lfo_wr, lfo_fire; logic [15:0] lfo_per, lfo_pre_n;   // pm_w: [8] sign, [7:0] magnitude
        localparam logic [4:0] LFO_LOAD_TICK = 5'd16;
        assign lfo_wr    = (lfrq_wc != lfrq_wc_q);                                                     // write of LFRQ to be consumed at P
        assign lfo_per   = 16'd1 << (4'd15 - lfrq_r[7:4]);                                             // period of the clock in cycles
        assign lfo_pre_n = lfo_wr ? (lfo_per - 16'd1) : (lfo_pre - 16'd1);                             // counter at P: loaded by the write, otherwise it counts down
        assign lfo_fire  = (lfo_pre_n == 16'd0);                                                        // clock
        // decoding of the steps of the serial MAC: mac_d = sample of the sequence (0..3), mac_hi = second half of the sample (odd bits),
        // mac_k = bit of the depth (6 - 2 mac_d - mac_hi), mac_i = bit of the wave (tick - first tick of the window), term 2^(i + k)
        logic mac_am, mac_hi, mac_on, mac_first; logic [1:0] mac_d; logic [2:0] mac_k, mac_i; logic [4:0] mac_s, mac_i5; logic [3:0] mac_p; logic [14:0] mac_one, mac_add_am, mac_add_pm;
        assign mac_am     = (lfo_g >= 3'd2 && lfo_g <= 3'd5);                                          // AM in lfo_g 2..5, PM in 6, 7, 0, 1
        assign mac_d      = 2'(lfo_g + 3'd6);                                                          // (lfo_g + 2) mod 4
        assign mac_hi     = tick[4];
        assign mac_s      = 5'd7 - {2'b0, mac_d, 1'b0} + (mac_hi ? 5'd15 : 5'd0);                      // first tick: 7 - 2d, +15 in the second half
        assign mac_i5     = tick - mac_s;
        assign mac_on     = (mac_i5[4:3] == 2'b00) && !(mac_d == 2'd3 && mac_hi);                       // eight ticks; no odd bit in the fourth sample
        assign mac_k      = 3'd6 - {mac_d, 1'b0} - {2'b0, mac_hi};
        assign mac_i      = mac_i5[2:0];
        assign mac_first  = (mac_d == 2'd0) && !mac_hi && (mac_i == 3'd0);                             // first step (bit 6, wave[0]): clears the accumulator
        assign mac_p      = {1'b0, mac_i} + {1'b0, mac_k};
        assign mac_one    = 15'd1 << mac_p;
        assign mac_add_am = (amd_r[mac_k] & am_w_q[mac_i]) ? mac_one : 15'd0;
        assign mac_add_pm = (pmd_r[mac_k] & pm_w_q[{1'b0, mac_i}]) ? mac_one : 15'd0;
        // x = LFO clocks from reset, modulo 16; extra step = m[3 - tz(x)]
        assign lfo_x    = lfo_xc + 4'd1;                                                             // x of this clock
        assign lfo_x2n  = lfo_x[0] ? lfrq_r[3] : lfo_x[1] ? lfrq_r[2] : lfo_x[2] ? lfrq_r[1] : lfo_x[3] ? lfrq_r[0] : 1'b0;   // extra step
        assign lfo_ph   = lfo_phr;
        // AM square: silent (255) with bit 7 of the phase at 0, full (0) with the bit at 1 (D24, D28e); lfo_phn = phase after the clock
        logic [7:0] lfo_phn;
        assign lfo_phn = lfo_phr + 8'd1 + {7'd0, lfo_x2n};
        // NOISE (docs/07 section 9; model measured on the reference, probes D52..D59) [NO MANUFACTURER SOURCE].
        // Register x of 16 + 1 bits. Every tick is a "run" (the 17 bits shift, ~(x16 ^ x13) enters) or a "hold" (bits 0..15 rotate,
        // x15 ^ hp enters bit 0, x16 stands still). Counter c of the half samples (16 ticks): at tick 0 of every half c counts up; when
        // c reaches the terminal count there is a step (c = 0, hp = (last run with odd NFRQ) & odd NFRQ, half of the step); the terminal
        // count in use is copied at tick 0 from the one taken at tick 13 ((-NFRQ) mod 32); the half before the step is all run. Write of
        // NFRQ at a tick of phase j: fixed corrections of the state (change run -> hold and hold -> run with an even old NFRQ); from even
        // to odd a constant (0CB97 rotated by the phase) at the first run (odd frame); from odd to even 0CB97 at the first end of run after
        // the first step (even frame); at every end of run with odd NFRQ and hp = 0 the complement of all the bits stays pending and is
        // applied after the first tick of the next run. Tick k is processed at cit 1 of tick k + 1 with the NFRQ of the register (a write
        // counts from the tick in which the data strobe is seen at cit 1). Output: bit 9 of the state after tick 0, inverted if hp = 0 and
        // the step is in the second half, and if hp = 1 with the complement pending. Noise byte: bit 15 of the state of the tick (after the
        // corrections of the tick) at ticks 13..20 of the sample before (x2 = 1) or 29..31 and 0..4 (x2 = 0), corrected for the pending
        // complement; if hp is 0 both in the tick and at tick 6, polarity 07 (plus 60 with an even frame), complemented with x2 = 0 and
        // with a step in the first half.
        localparam logic [15:0] N_S = 16'h2C58;                 // phases of the write with the correction of bit 16 (3, 4, 6, 10, 11, 13)
        logic [4:0]  nk_tk, nk_mnf, nk_ts, nk_c, nk_tl, nk_c1, nk_n1; logic [3:0] nk_ph; logic [2:0] nk_b1, nk_b0;
        logic        nk_wr, nk_step, nk_hp, nk_lh2, nk_run, nk_eo_inj, nk_eo_r2, nk_oe_act, nk_oe_cnt, nk_r2post, nk_fe, nk_prun, nk_a, nk_u0, nk_w;
        logic [16:0] nk_pre, nk_post, nk_x1, nk_xt, nk_x; logic [15:0] nk_rot; logic nk_cc15;
        always_comb begin
            nk_tk  = tick - 5'd1;                                // tick being processed (this is cit 1 of the next tick)
            nk_ph  = nk_tk[3:0];
            nk_mnf = 5'd0 - nfrq_r;                              // (-NFRQ) mod 32
            nk_wr  = (nfrq_r != nfo);
            nk_ts  = (nk_ph == 4'd13) ? nk_mnf : nts;
            nk_c = nc; nk_tl = ntl; nk_hp = nhp; nk_lh2 = nlh2; nk_step = 1'b0;
            if (nk_ph == 4'd0 && !nfirst) begin
                nk_c = nc + 5'd1;
                if (nk_c == ntl) begin nk_c = 5'd0; nk_step = 1'b1; nk_hp = nprun & nfrq_r[0]; nk_lh2 = nk_tk[4]; end
                nk_tl = nts;
            end
            nk_c1  = nk_c + 5'd1;
            nk_n1  = (nk_c1 == nk_tl) ? 5'd0 : nk_c1;
            nk_run = ((nk_n1 + 5'd1) == nk_mnf);
            nk_pre = '0; nk_eo_inj = neo_inj; nk_eo_r2 = neo_r2; nk_oe_act = noe_act; nk_oe_cnt = noe_cnt;
            if (nk_wr) begin
                nk_eo_inj = 1'b0; nk_eo_r2 = 1'b0; nk_oe_act = 1'b0;
                if (nk_ph != 4'd0) begin
                    if (nprev_run && !nk_run && !nfo[0] && N_S[nk_ph]) nk_pre = 17'h10000;
                    if (!nprev_run && nk_run && !nfo[0]) begin
                        if (nprev_all || nfrq_r[0]) nk_pre = {1'b0, (16'd1 << nk_ph) - 16'd1};
                        else if (N_S[nk_ph])        nk_pre = 17'h10000;
                    end
                end
                if (!nfo[0] && nfrq_r[0]) nk_eo_inj = 1'b1;
                if (nfo[0] && !nfrq_r[0]) begin nk_oe_act = 1'b1; nk_oe_cnt = 1'b0; end
            end else if (nk_step && noe_act) begin
                if (noe_cnt) nk_oe_act = 1'b0; else nk_oe_cnt = 1'b1;
            end
            nk_r2post = 1'b0;
            if (!nk_run && nprev_run && nprun && !nk_hp) nk_eo_r2 = 1'b1;
            else if (nk_eo_r2 && nk_run) begin nk_r2post = 1'b1; nk_eo_r2 = 1'b0; end
            nk_post = nk_r2post ? 17'h1FFFF : 17'h00000;
            nk_rot  = (16'hCB97 << nk_ph) | (16'hCB97 >> (5'd16 - {1'b0, nk_ph}));
            nk_cc15 = 1'b0; nk_fe = nfe;
            if (nk_eo_inj && nk_run) begin nk_cc15 = nk_rot[15]; nk_post = {nk_rot, nk_rot[13]}; nk_eo_inj = 1'b0; nk_fe = 1'b0; end
            if (!nk_run && nprev_run && nk_oe_act && nk_oe_cnt) begin nk_pre = nk_pre ^ 17'h0CB97; nk_oe_act = 1'b0; nk_fe = 1'b1; end
            nk_x1  = nx ^ nk_pre;
            nk_xt  = nk_run ? {nk_x1[15:0], ~(nk_x1[16] ^ nk_x1[13])} : {nk_x1[16], nk_x1[14:0], nk_x1[15] ^ nk_hp};
            nk_x   = nk_xt ^ nk_post;
            nk_prun = nk_run ? nfrq_r[0] : nprun;
            // tap of the noise byte of this tick: nk_a with the effective hp at 1, otherwise nk_u0 (polarity of the position in the byte)
            nk_a  = nx[15] ^ nk_pre[15] ^ nk_cc15 ^ (neo_r2 & nk_hp);
            nk_u0 = nk_a ^ ((nk_tk >= 5'd13 && nk_tk <= 5'd15) || nk_tk >= 5'd29)
                         ^ (nk_fe & (nk_tk == 5'd2 || nk_tk == 5'd3 || nk_tk == 5'd18 || nk_tk == 5'd19))
                         ^ !nk_lh2 ^ (nk_tk >= 5'd29 || nk_tk <= 5'd4);
            nk_w  = nk_hp ? nk_a : nk_u0;
            nk_b1 = nk_tk[2:0] - 3'd5;                           // bit of the byte at ticks 13..20
            nk_b0 = nk_tk[2:0] + 3'd3;                           // bit of the byte at ticks 29..31, 0..4
        end
        always_comb begin
            unique case (lfo_w)
                // measured (probes D17/D24, docs/07 section 8): AM = 8-bit wave, 0 = full, 255 = maximum attenuation (sawtooth ~phase; square
                // 255 in the first half: silent first; triangle ~(2 phase) in the first half and 2 phase - 256 in the second, minimum at half
                // round). PM in SIGN AND MAGNITUDE (D27, the wave read phase by phase through the sine): sign = phase[7]; magnitude: sawtooth =
                // phase in the first half and ~phase in the second (0..127, -127..0: no -128), square 128, triangle 2 phase[6:0] rising and its
                // complement falling (maximum 127 at 64, minimum -127 at 192); the product with PMD and the PMS scaling work on the magnitude
                // and the sign is applied afterwards (truncation towards zero). Noise: the noise byte [ASSUMED] as the sawtooth, on ~byte
                2'd0:    begin am_w = ~lfo_ph;                                                   pm_w = {lfo_ph[7], lfo_ph[7] ? ~lfo_ph : lfo_ph}; end
                2'd1:    begin am_w = lfo_ph[7] ? 8'd0 : {7'h7F, ~lfo_sq0};                        pm_w = {lfo_ph[7], 8'd128}; end   // AM: old bit 0 at the double step full -> silent (wave 254, D28b)
                2'd2:    begin am_w = lfo_ph[7] ? {lfo_ph[6:0], 1'b0} : ~{lfo_ph[6:0], 1'b0};
                               pm_w = {lfo_ph[7], lfo_ph[6] ? ~{lfo_ph[6:0], 1'b0} : {lfo_ph[6:0], 1'b0}}; end
                default: begin am_w = lfo_nz;                                                    pm_w = {~lfo_nz[7], ~lfo_nz[7] ? lfo_nz : ~lfo_nz}; end
            endcase
        end
        always_ff @(posedge clk) begin
            if (rst) begin lfo_phr <= '0; lfo_pre <= 16'd32767; lfo_xc <= '0; lfrq_wc_q <= '0; lfo_x2 <= 1'b0; lfo_clk_q <= 1'b0; ne_q <= 1'b0; lfo_sq0 <= 1'b0; am_prod <= '0; pm_prod <= '0; am_prod_n <= '0; pm_prod_n <= '0; lfo_nz <= 8'hFF; lfo_g <= '0; lfrq_l <= '0;
                nx <= 17'h0CB94; nc <= 5'd31; ntl <= '0; nts <= '0; nfo <= '0; nhp <= 1'b0; nprun <= 1'b0; nfirst <= 1'b1; npend <= 1'b0; nready <= 1'b0;
                nprev_run <= 1'b0; ncur_all <= 1'b0; nprev_all <= 1'b0; neo_inj <= 1'b0; neo_r2 <= 1'b0; noe_act <= 1'b0; noe_cnt <= 1'b0; nfe <= 1'b1; nlh2 <= 1'b0; nsign <= 1'b0;
                nw1 <= '0; nws <= '0; nw0 <= '0; end
            else if (ss_we_g8) begin
                lfo_phr <= g8_new[SG8_LPH +: 8]; lfo_pre <= g8_new[SG8_LC +: 16]; lfo_xc <= g8_new[SG8_XC +: 4]; lfrq_wc_q <= g8_new[SG8_LTOGQ +: 2]; lfo_x2 <= g8_new[SG8_X2]; lfo_clk_q <= g8_new[SG8_CLK]; ne_q <= g8_new[SG8_NEQ]; lfo_sq0 <= g8_new[SG8_SQ0];
                nx <= g8_new[SG8_NX +: 17]; nc <= g8_new[SG8_NC +: 5]; ntl <= g8_new[SG8_NTL +: 5]; nts <= g8_new[SG8_NTS +: 5]; nfo <= g8_new[SG8_NFO +: 5]; nw0 <= g8_new[SG8_NW0 +: 16];
                {nready, nsign, nlh2, nfe, noe_cnt, noe_act, neo_r2, neo_inj, nprev_all, ncur_all, nprev_run, npend, nfirst, nprun, nhp} <= g8_new[SG8_NFL +: 15];
                am_prod <= g8_new[SG8_AMP +: 15]; pm_prod <= g8_new[SG8_PMP +: 16]; am_prod_n <= g8_new[SG8_AMPN +: 15]; pm_prod_n <= g8_new[SG8_PMPN +: 16];
                am_w_q <= g8_new[SG8_AMW +: 8]; pm_w_q <= g8_new[SG8_PMW +: 9];
                lfo_nz <= g8_new[SG8_NZ +: 8]; lfo_g <= g8_new[SG8_LG +: 3]; lfrq_l <= g8_new[SG8_LFRQL +: 8];
            end else if (ss_we_g9) begin
                nw1 <= g9_new[SG9_NW1 +: 16]; nws <= g9_new[SG9_NWS +: 16];
            end else begin
                // noise: tick k is processed at cit 1 of tick k + 1 (after reset the first tick processed is that of the first c0)
                if (c0_i) begin npend <= 1'b1; nready <= npend; end
                if (cutoff_raw && nready) begin
                    nx <= nk_x; nc <= nk_c; ntl <= nk_tl; nts <= nk_ts; nfo <= nfrq_r; nhp <= nk_hp; nlh2 <= nk_lh2; nprun <= nk_prun; nfirst <= 1'b0;
                    nprev_run <= nk_run; ncur_all <= (nk_ph == 4'd0) ? nk_run : (ncur_all & nk_run); if (nk_ph == 4'd0) nprev_all <= ncur_all;
                    neo_inj <= nk_eo_inj; neo_r2 <= nk_eo_r2; noe_act <= nk_oe_act; noe_cnt <= nk_oe_cnt; nfe <= nk_fe;
                    if (nk_tk == 5'd0) nsign <= nk_xt[9] ^ (nk_hp ? nk_eo_r2 : nk_lh2);
                    if (nk_tk >= 5'd13 && nk_tk <= 5'd20) begin nw1[{1'b0, nk_b1}] <= nk_a; nw1[{1'b1, nk_b1}] <= nk_w; end
                    if (nk_tk >= 5'd29 || nk_tk <= 5'd4) begin nws[{1'b0, nk_b0}] <= nk_a; nws[{1'b1, nk_b0}] <= nk_w; end
                    if (nk_tk == 5'd6) nw0 <= nws;               // after the load of tick 6: ready for the next one
                end
                // counter of the grid (after tick 1 of sample s it is (s + 1) mod 8) and of the cycles
                if (lfo_cen) lfo_g <= lfo_g + 3'd1;
                // point P of the LFO at tick 2 of sample G-6 (lfo_g 1): consumption of the write of LFRQ (the counter is armed), step of the
                // down counter and, at zero, clock: phase forward by 1 or 2 and reload of the period
                if (c0_i && tick == 5'd2 && lfo_g == 3'd1) begin
                    lfrq_l <= lfrq_r; lfrq_wc_q <= lfrq_wc;
                    if (lfo_fire) begin
                        lfo_pre    <= lfo_per;
                        lfo_phr    <= lfo_phn;
                        lfo_x2     <= lfo_x2n;
                        lfo_xc     <= lfo_x;
                        lfo_clk_q  <= 1'b1;
                        lfo_sq0    <= lfo_x2n && !lfo_phn[7] && lfo_phr[7];   // double step that takes the square from full to silent: old bit 0 (wave 254, measured 254 -> 0)
                    end else begin lfo_pre <= lfo_pre_n; lfo_x2 <= 1'b0; lfo_clk_q <= 1'b0; lfo_sq0 <= 1'b0; end
                end
                // SERIAL MAC wave x depth (measured D24f1 at one cen, docs/07 section 8): for every bit k of AMD (6 .. 0) eight steps at
                // consecutive ticks (cit 1 = cutoff_raw); step i adds AMD[k] x wave[i] x 2^(i + k) while reading the LIVE AMD REGISTER, so that
                // a write inside the window gives the partial product of the reference (low bits of the wave with the old value). Windows of
                // the AM: bit 6 at ticks 7..14 and 5 at 22..29 of lfo_g 2 (G-5), 4 at 5..12 and 3 at 20..27 of lfo_g 3, 2 at 3..10 and 1 at
                // 18..25 of lfo_g 4, 0 at 1..8 of lfo_g 5 (G-2); PM: same sequence four samples later (lfo_g 6, 7, 0, 1: grid of the PM = grid
                // of the AM + 4 samples, measured D25 to the sample) [NO MANUFACTURER SOURCE]
                if (cutoff_raw && mac_on) begin
                    if (mac_am) am_prod_n <= (mac_first ? 15'd0 : am_prod_n) + mac_add_am;
                    else        pm_prod_n <= {mac_first ? pm_w_q[8] : pm_prod_n[15], (mac_first ? 15'd0 : pm_prod_n[14:0]) + mac_add_pm};   // [15] sign of the wave
                end
                // NOISE BYTE (docs/07 section 10): reloaded at every clock of the LFO, at tick 6 of sample G-5 (lfo_g 2, before the first step
                // of the MAC at tick 7), from the window of the noise selected by x2; with hp at 1 the direct tap
                if (c0_i && tick == 5'd6 && lfo_g == 3'd2 && lfo_clk_q) lfo_nz <= lfo_x2 ? (nhp ? nw1[7:0] : nw1[15:8]) : (nhp ? nw0[7:0] : nw0[15:8]);
                // NE as the noise sees it: the reference applies the write of $0F with this latency (D40/D42): copied at tick 16
                if (c0_i && tick == 5'd16) ne_q <= ne_r;
                // the waves are snapshotted at tick 7 of lfo_g 2, before the first step of the MAC of the AM; the PM (four samples later) uses
                // pm_w_q as it is (D5: the PM works with the phase of one clock before)
                if (c0_i && tick == 5'd7 && lfo_g == 3'd2) begin am_w_q <= am_w; pm_w_q <= pm_w; end
                // the new product counts from tick LFO_LOAD_TICK of lfo_g 6 (AM, sample G) and of lfo_g 2 (PM) (measured D26/D26b: M1 and C1
                // see it one sample after M2, C2 and the noise)
                if (cutoff_raw && tick == LFO_LOAD_TICK) begin if (lfo_g == 3'd6) am_prod <= am_prod_n; if (lfo_g == 3'd2) pm_prod <= pm_prod_n; end
            end
        end
        initial begin lfo_phr = '0; lfo_pre = 16'd32767; lfo_xc = '0; lfrq_wc_q = '0; lfo_x2 = 1'b0; lfo_clk_q = 1'b0; ne_q = 1'b0; lfo_sq0 = 1'b0; am_prod = '0; pm_prod = '0; am_prod_n = '0; pm_prod_n = '0; am_w_q = '0; pm_w_q = '0; lfo_nz = 8'hFF; lfo_g = '0; lfrq_l = '0;
            nx = 17'h0CB94; nc = 5'd31; ntl = '0; nts = '0; nfo = '0; nhp = 1'b0; nprun = 1'b0; nfirst = 1'b1; npend = 1'b0; nready = 1'b0;
            nprev_run = 1'b0; ncur_all = 1'b0; nprev_all = 1'b0; neo_inj = 1'b0; neo_r2 = 1'b0; noe_act = 1'b0; noe_cnt = 1'b0; nfe = 1'b1; nlh2 = 1'b0; nsign = 1'b0;
            nw1 = '0; nws = '0; nw0 = '0; end
    end else begin : g_stereo_regs
        always_ff @(posedge clk) begin
            if (ss_we_g4) begin lfo_pos <= g4_new[SG4_LFOP +: 7]; lfo_cnt <= g4_new[SG4_LFOC +: 8]; end
            else if (!lfo_en) begin lfo_pos <= '0; lfo_cnt <= 8'h00; end
            else if (lfo_cen) begin
                if (lfo_cnt == {1'b0, lfo_period(lfo_f) - 7'd1}) begin lfo_cnt <= '0; lfo_pos <= lfo_pos + 7'd1; end
                else lfo_cnt <= lfo_cnt + 8'd1;
            end
        end
        // the step of the prescaler is at tick 1, cen 1 (m57: a write of $22 up to 4 cen after the strobe of tick 0 is
        // taken in the same round); the reference reads the position for the AM 4 ticks after the turn of the slot (m53,
        // m56: slots 22 and 23, S4 of channels 5 and 6, see the position of the NEXT round, slots 0..21 that of the same
        // round) and for the PM about 1 tick later (m53 with PM: neither channels 5 and 6 nor slot 0 look ahead): here
        // it is read at the turn, so for the AM slots 0, 22 and 23 look ahead by one step when the prescaler is about to
        // wrap, for the PM nobody does
        logic lfo_wrap;
        assign lfo_wrap  = (lfo_cnt == {1'b0, lfo_period(lfo_f) - 7'd1});
        assign lfo_pos_k = ((k == SW'(0) || k >= SW'(22)) && lfo_wrap) ? lfo_pos + 7'd1 : lfo_pos;
        assign lfo_pos_p = lfo_pos;
        assign lfo_tri = lfo_pos_k[6] ? {~lfo_pos_k[5:0], 1'b0} : {lfo_pos_k[5:0], 1'b0};   // 2*pos below 64, 2*(127-pos) above
        always_comb begin
            unique case (ams[ch_k])
                2'd0: lfo_am = '0;
                2'd1: lfo_am = {3'b0, lfo_tri[6:3]};
                2'd2: lfo_am = {1'b0, lfo_tri[6:1]};
                default: lfo_am = lfo_tri;
            endcase
        end
        always_ff @(posedge clk) if (sus == 6'd17) lfo_am_q <= lfo_am;
        initial begin lfo_pos = '0; lfo_cnt = 8'h00; end
        always_ff @(posedge clk) begin
            if (rst) begin
                // pan L and R on at reset (m30y3 on the YM2612 reference: the DAC sounds on both sides without writing $B6)
                for (int i = 0; i < NCH; i++) begin pan_l[i] <= 1'b1; pan_r[i] <= 1'b1; ams[i] <= 2'd0; pms[i] <= 3'd0; end
                lfo_en <= 1'b0; lfo_f <= 3'd0; dac_en <= 1'b0; dac_d <= 9'd0;
            end else if (ss_we_g4) begin
                for (int i = 0; i < NCH; i++) begin
                    pan_l[i] <= g4_new[SG4_PANL + i]; pan_r[i] <= g4_new[SG4_PANR + i]; ams[i] <= g4_new[SG4_AMS + 2*i +: 2]; pms[i] <= g4_new[SG4_PMS + 3*i +: 3];
                end
                lfo_en <= g4_new[SG4_LFO + 3]; lfo_f <= g4_new[SG4_LFO +: 3]; dac_en <= g4_new[SG4_DAC + 9]; dac_d <= g4_new[SG4_DAC +: 9];
            end else if (wr_i) begin
                if (wr_addr[7:2] == 6'h2D && wr_addr[1:0] != 2'd3) begin
                    pan_l[wr_ch] <= wr_data[7]; pan_r[wr_ch] <= wr_data[6]; ams[wr_ch] <= wr_data[5:4]; pms[wr_ch] <= wr_data[2:0];
                end
                if (!wr_part && wr_addr == 8'h22) begin lfo_en <= wr_data[3]; lfo_f <= wr_data[2:0]; end
                if (HAS_DAC && !wr_part && wr_addr == 8'h2A) dac_d <= {~wr_data[7], wr_data[6:0], 1'b1};
                if (HAS_DAC && !wr_part && wr_addr == 8'h2B) dac_en <= wr_data[7];
            end
        end
    end endgenerate

    generate if (!OPM) begin : g_no_opm
        always_comb begin
            lfo_phr = '0; lfo_pre = '0; lfo_xc = '0; lfrq_wc_q = '0; lfrq_wc = '0; lfo_x2 = 1'b0; lfo_clk_q = 1'b0; ne_q = 1'b0; lfo_sq0 = 1'b0; lfrq_r = '0; amd_r = '0; pmd_r = '0; lfo_w = '0; nfrq_r = '0; ne_r = 1'b0;
            nx = '0; nc = '0; ntl = '0; nts = '0; nfo = '0; nhp = 1'b0; nprun = 1'b0; nfirst = 1'b0; npend = 1'b0; nready = 1'b0; nprev_run = 1'b0; ncur_all = 1'b0; nprev_all = 1'b0;
            neo_inj = 1'b0; neo_r2 = 1'b0; noe_act = 1'b0; noe_cnt = 1'b0; nfe = 1'b0; nlh2 = 1'b0; nsign = 1'b0; nw1 = '0; nws = '0; nw0 = '0;
            am_prod = '0; pm_prod = '0; am_prod_n = '0; pm_prod_n = '0; am_w_q = '0; pm_w_q = '0; lfo_nz = '0; lfo_g = '0; lfrq_l = '0;
            for (int i = 0; i < NSLOT; i++) dt2_op[i] = 2'd0;
        end
    end endgenerate
    // AM and PM of the slot (docs/07 section 8): attenuation = (product >> 7) << (AMS - 1) in EG units (AMS 0 = off); offset of the
    // index = (magnitude of the product >> 7) scaled by PMS: >> (6 - PMS) for 1..5, << 1 for 6, << 2 for 7 (PMS 0 = 0), then the
    // sign of the wave (D27: truncation towards zero, sawtooth -127..0 in the second half). am_att_q snapshotted at sus 17
    logic [7:0] pm_r7; logic [9:0] pm_mag_k;
    always_comb begin
        am_att = (ams[ch_k] == 2'd0) ? 11'd0 : (11'(am_prod[14:7]) << (ams[ch_k] - 2'd1));   // measured (D17: 253/506 with AMD 7F, 127/254/508 with 40, 15/30/60 with 08)
        pm_r7  = pm_prod[14:7];
        unique case (pms[ch_k])
            3'd0:    pm_mag_k = 10'd0;
            3'd6:    pm_mag_k = {1'b0, pm_r7, 1'b0};
            3'd7:    pm_mag_k = {pm_r7, 2'b0};
            default: pm_mag_k = 10'(pm_r7 >> (3'd6 - pms[ch_k]));
        endcase
        pm_steps_k = pm_prod[15] ? -$signed({4'b0, pm_mag_k}) : $signed({4'b0, pm_mag_k});
    end
    always_ff @(posedge clk) if (sus == 6'd17) am_att_q <= OPM ? am_att : 11'd0;
    initial am_att_q = '0;
    // noise (docs/07 section 9): the slot of channel 7, block C2 (slot 31) with NE = 1 gives 2040 - 8 x (att >> 2) with the noise bit
    // at 0 and its one's complement with the bit at 1; att = TL x 8 + EG + AM in EG units, linear in steps of 4 units (measured D6:
    // +2040/-2041 at TL 0, +1912/-1913 at TL 8, 0/-1 with the channel silent; D24: with the AM the reading changes only at
    // multiples of 4); tleg_q is in quarters of a unit
    assign noise_k  = OPM && ne_q && (k == SW'(NSLOT - 1));   // ne_q: NE copied at tick 16 (measured latency, D40/D42)
    // sign of the noise: nsign (noise block, docs/07 section 9), fixed when tick 0 is processed; used by the output of tick 31
    assign nz = (tleg_q[13:4] >= 10'd255) ? 14'd0 : 14'd2040 - {1'b0, tleg_q[13:4], 3'b0};
    // ---------------------------------------------------------------- accumulator and limiter
    // Reset (probe rstout, 72 phases x 3 durations): accumulator and output are NOT cleared by reset; under reset the
    // operators do not contribute and the chain keeps flowing: the sample already closed comes out, then the one in
    // progress with the contributions accumulated before the reset, then zero.
    // The limiter is the same for mono and for each side of the stereo.
    function automatic logic [15:0] rm_limit(input logic signed [17:0] h, input logic op, input logic on);
        logic signed [17:0] xs, kcst;
        xs   = h >>> 4;
        kcst = op ? 18'sd26250 : (on ? (-18'sd26250 + $signed({17'b0, (h[3:0] != 4'd0)})) : 18'sd0);
        rm_limit = (op | on) ? 16'((xs + kcst)) : h[15:0];
    endfunction
    logic signed [ACW-1:0] acc, held;
    // 2151: output saturated to 16 bits (measured: peak 32768 with two or more channels, no wrap; docs/07 section 11)
    function automatic logic [15:0] rm_sat16(input logic signed [ACW-1:0] v);
        rm_sat16 = (v > $signed(ACW'(32767))) ? 16'h7FFF : (v < -$signed(ACW'(32768))) ? 16'h8000 : v[15:0];
    endfunction
    logic over_p, over_n;
    // contribution of the slot: the output of the operator if it is a carrier; with the DAC on channel 6 is replaced by
    // the DAC data (centred value, [TO MEASURE] the scale on the reference), added once per round at the turn of its S4
    logic signed [17:0] contrib;
    logic               contrib_on, dac_slot;
    assign dac_slot   = (NCH != 3) && dac_en && (ch_k == CW'(NCH - 1));
    assign contrib_on = dac_slot ? (op_k == 2'd3) : carrier_q;
    assign contrib    = dac_slot ? $signed({{4{dac_d[8]}}, dac_d[8:1], 6'b0}) : $signed({{4{op_out[13]}}, op_out});
    generate if (NCH == 3) begin : g_mono_acc
        always_ff @(posedge clk) begin
            if (ss_we_g2) begin acc <= $signed(g2_new[SG2_ACC +: ACW]); held <= $signed(g2_new[SG2_HELD +: ACW]); end
            else begin
                if (sus == 6'd25 && contrib_on) acc <= acc + contrib;
                if (sus == 6'd26 && k == SW'(NSLOT - 1)) begin held <= acc; acc <= '0; end
            end
            over_p <= (held >= 18'sd28000); over_n <= (held <= -18'sd28000);
        end
        always_ff @(posedge clk)
            if (ss_we_g2) fm_snd <= g2_new[SG2_FMSND +: 16];
            else if (emit_cen) fm_snd <= rm_limit(held, over_p, over_n);
    end else begin : g_stereo_acc
        assign over_p = 1'b0; assign over_n = 1'b0;
        // held = sum of the 9-bit terms (carriers and DAC) on the left (14 bits signed): 16 * floor(5 * held / 4),
        // without limiter ([TO MEASURE] beyond 16 bits: 24 full carriers do not fit)
        logic signed [16:0] v5l;
        assign v5l = $signed({held[13], held[13:0], 2'b0}) + $signed({{3{held[13]}}, held[13:0]});
        always_ff @(posedge clk)
            if (ss_we_g2) fm_snd <= g2_new[SG2_FMSND +: 16];
            else if (emit_cen) fm_snd <= OPM ? rm_sat16(held) : OUT_FULL ? held[15:0] : ({{1{v5l[16]}}, v5l[16:2]} << 4);
    end endgenerate
    // power-up: the bank starts at zero (attenuation 0, phase 0) and the three S4 give 25 each in the first round: it is
    // the 75 measured at the first sample (probes pu30/100/172/244 without the mask)
    initial begin acc = '0; held = '0; fm_snd = '0; end
    // Stereo (six channels), measured on the YM2612 reference (m7-m9): every channel sums its carriers (14 bits), the DAC
    // of the chip takes 9 bits of it (>>> 5) and brings them out as 16 * floor(5 * v9 / 4); channel 6 with the DAC on has
    // v9 = 2 * (data - 128) + 1; left and right sum the channels with the pan. No limiter.
    logic signed [ACW-1:0] acc_r, held_r;
    logic over_pr, over_nr;
    generate if (NCH == 3) begin : g_mono_out
        assign fm_l = fm_snd; assign fm_r = fm_snd;
        assign acc_r = '0; assign held_r = '0; assign over_pr = 1'b0; assign over_nr = 1'b0;
    end else begin : g_stereo_out
        // Sum of the channel at the turn of its S4 slot (tick 18+c) with the 9-bit values (output >>> 5: m29) of the
        // operators available at that moment: S1 and S3 of this round, S2 and S4 of the round before (m26/m28: publication
        // between 6 and 12 ticks after the turn); carrier mask (ALG) and pan read there (m38: deadline of ALG at tick 17+c).
        // The DAC of channel 6 is snapshotted at its S1 slot (tick 5: m30y3) and, when on, replaces the sum of the channel.
        // The six sums (ticks 18..23) accumulate per side and the sample comes out at tick 2 of the next round (m24).
        // 2610 (probe f3 on the YM2610 reference, 3 blocks, steady-state waveform): the term of every carrier is the 14-bit
        // value >>> 1 (13 bits), the sum of the channel and of the channels comes out as it is (no 9-bit DAC, no
        // 16 * floor(5 v / 4)); the output is at full resolution and is worth about 0.80 of that of the 2612 ([TO MEASURE]
        // the sum beyond 16 bits). TW = width of the term: 9 (2612) or 13 (2610).
        localparam int TW = OPM ? 14 : (OUT_FULL ? 13 : 9);
        logic signed [TW-1:0] term9;
        logic signed [TW-1:0] t1 [NCH], t3 [NCH], t2c [NCH], t2p [NCH], t4 [NCH];
        logic signed [TW-1:0] t3p [NCH];   // 2151: S3 of the round before (the carrier C1 enters the sum one round after M1, docs/07 section 11; D2/D10/D15 exact)
        logic signed [8:0]  dac_q; logic dac_on_q;
        logic               pan_lq [NCH], pan_rq [NCH];   // pan snapshotted at the turn of the S3 slot of the channel (m39: deadline tick 6+c)
        logic signed [TW+2:0] cs_a, cs_b, chsum;
        logic [2:0]         algm;
        assign term9 = $signed(op_out[13:14-TW]);          // 14 full bits (2151), >>> 1 (2610), >>> 5 (2612)
        assign algm  = sh_alg[ch_k];
        // sum in two stages (sus 24 and 25) before the accumulation at sus 26: in one clock it cost -1.25 ns of setup
        // (rmtest_2612 2ffafa8e: k -> acc). At sus 24 the values are the right ones: t4 is still that of the round before.
        always_ff @(posedge clk) begin
            if (sus == 6'd24) begin
                cs_a <= ((algm == 3'd7) ? $signed({{3{t1[ch_k][TW-1]}}, t1[ch_k]}) : '0)      // S1 a carrier only in ALG 7
                      + ((algm >= 3'd5) ? (OPM ? $signed({{3{t3p[ch_k][TW-1]}}, t3p[ch_k]}) : $signed({{3{t3[ch_k][TW-1]}}, t3[ch_k]})) : '0);     // S3 in ALG 5, 6, 7 (2151: round before)
                cs_b <= ((algm >= 3'd4) ? $signed({{3{t2p[ch_k][TW-1]}}, t2p[ch_k]}) : '0)    // S2 in ALG 4..7
                      + $signed({{3{t4[ch_k][TW-1]}}, t4[ch_k]});                                      // S4 always
            end
            if (sus == 6'd25) chsum <= (dac_on_q && ch_k == CW'(NCH - 1)) ? $signed({{(TW-6){dac_q[8]}}, dac_q}) : cs_a + cs_b;
        end
        initial begin cs_a = '0; cs_b = '0; chsum = '0; end
        // pan snapshotted at the cen of the turn of the S3 slot (m39: a write in the cen of the turn is already too late)
        always_ff @(posedge clk)
            if (ss_we_g4) begin for (int i = 0; i < NCH; i++) begin pan_lq[i] <= g4_new[SG4_PANLQ + i]; pan_rq[i] <= g4_new[SG4_PANRQ + i]; end end
            else if (at_turn && op_k == 2'd1) begin pan_lq[ch_k] <= pan_l[ch_k]; pan_rq[ch_k] <= pan_r[ch_k]; end
        always_ff @(posedge clk) begin
            if (ss_we_g4) begin dac_q <= $signed(g4_new[SG4_DACQ +: 9]); dac_on_q <= g4_new[SG4_DACON]; end
            if (ss_we_g5 || ss_we_g6 || ss_we_g7) for (int i = 0; i < NCH; i++) begin   // only the fields of the group written
                if (ss_we_gtv[sgt(i) / 256])         t1[i]  <= $signed(gt_new[sgt(i) +: TW]);
                if (ss_we_gtv[sgt(NCH + i) / 256])   t3[i]  <= $signed(gt_new[sgt(NCH + i) +: TW]);
                if (ss_we_gtv[sgt(2*NCH + i) / 256]) t2c[i] <= $signed(gt_new[sgt(2*NCH + i) +: TW]);
                if (ss_we_gtv[sgt(3*NCH + i) / 256]) t2p[i] <= $signed(gt_new[sgt(3*NCH + i) +: TW]);
                if (ss_we_gtv[sgt(4*NCH + i) / 256]) t4[i]  <= $signed(gt_new[sgt(4*NCH + i) +: TW]);
                if (OPM && ss_we_gtv[sgt(5*NCH + i) / 256]) t3p[i] <= $signed(gt_new[sgt(5*NCH + i) +: TW]);
            end
            if (sus == 6'd26 && !ss_we_g4 && !ss_we_g5 && !ss_we_g6) begin
                unique case (op_k)
                    2'd0: begin t1[ch_k] <= term9; if (ch_k == CW'(NCH - 1)) begin dac_on_q <= dac_en; dac_q <= $signed(dac_d); end end
                    2'd1: begin t3[ch_k] <= term9; t3p[ch_k] <= t3[ch_k]; end
                    2'd2: begin t2c[ch_k] <= term9; t2p[ch_k] <= t2c[ch_k]; end
                    default: t4[ch_k] <= term9;
                endcase
            end
            if (ss_we_g2) begin acc <= $signed(g2_new[SG2_ACC +: ACW]); held <= $signed(g2_new[SG2_HELD +: ACW]); end
            else if (ss_we_g4) begin acc_r <= $signed(g4_new[SG4_ACCR +: ACW]); held_r <= $signed(g4_new[SG4_HELDR +: ACW]); end
            else if (OPM && sus == 6'd26 && k == SW'(NSLOT - 1)) begin
                // 2151: tick of 26 clocks: the hold of the last slot is in the same clock as its sum (same adder)
                held   <= (pan_lq[ch_k] && CH_MASK[ch_k]) ? acc   + $signed({{(ACW-TW-3){chsum[TW+2]}}, chsum}) : acc;
                held_r <= (pan_rq[ch_k] && CH_MASK[ch_k]) ? acc_r + $signed({{(ACW-TW-3){chsum[TW+2]}}, chsum}) : acc_r;
                acc <= '0; acc_r <= '0;
            end else begin
                // channel mask (2610: only 1, 2, 4, 5 reach the output, manual; [ASSUMED] the other two exist but are not
                // heard: the reference plays them with three operators, here the manual is followed)
                if (sus == 6'd26 && op_k == 2'd3 && CH_MASK[ch_k]) begin
                    if (pan_lq[ch_k]) acc   <= acc   + $signed({{(ACW-TW-3){chsum[TW+2]}}, chsum});
                    if (pan_rq[ch_k]) acc_r <= acc_r + $signed({{(ACW-TW-3){chsum[TW+2]}}, chsum});
                end
                if (!OPM && sus == 6'd27 && k == SW'(NSLOT - 1)) begin held <= acc; held_r <= acc_r; acc <= '0; acc_r <= '0; end
            end
        end
        initial begin for (int i = 0; i < NCH; i++) begin t1[i] = '0; t3[i] = '0; t3p[i] = '0; t2c[i] = '0; t2p[i] = '0; t4[i] = '0; pan_lq[i] = 1'b1; pan_rq[i] = 1'b1; end dac_q = '0; dac_on_q = 1'b0; end
        assign over_pr = 1'b0; assign over_nr = 1'b0;
        logic signed [16:0] v5r;
        assign v5r = $signed({held_r[13], held_r[13:0], 2'b0}) + $signed({{3{held_r[13]}}, held_r[13:0]});
        always_ff @(posedge clk)
            if (ss_we_g4) fm_r <= g4_new[SG4_FMR +: 16];
            else if (emit_cen) fm_r <= OPM ? rm_sat16(held_r) : OUT_FULL ? held_r[15:0] : ({{1{v5r[16]}}, v5r[16:2]} << 4);
        initial begin acc_r = '0; held_r = '0; fm_r = '0; end
        assign fm_l = fm_snd;
    end endgenerate

    // ---------------------------------------------------------------- save state
    // Address [8:3] = word (0..NSLOT-1 A, BB.. B, GW G1, GW+1 G2, GW+2 G3, GW+3 fnum and latches), [2:0] = 32-bit piece.
    // Register groups: ordered lists of fields (width), positions derived with ss_at (no field straddles two pieces; a new
    // field at the end):
    //   G1: egcnt 15, egph 2, eg_missed 1, rst_q1 1, rh NSLOT+9, rst_turn 1, pu_tick 1, pu_cnt 4, k SW, kon NSLOT, kp_ch CW,
    //       kp_op 4, kv_op 4, mode_snap 3
    //   G2: acc 18, held 18, fm_snd 16, sh_alg 3*NCH, sh_algr 3*NCH, sh_fb 3*NCH (3 bits per channel, channel 0 lowest),
    //       then (six channels) acc_r 18, held_r 18, fm_r 16, pan_l NCH, pan_r NCH, ams 2*NCH, pms 3*NCH, lfo 4, dac 9
    //   G3: fv 4, fold 4, fkind 16, fslot 16, frem 24, fdt 32 (per entry of the table, entry 0 lowest)
    //   GW+3: fn_ch[0] 11, blk_ch[0] 3, lat_ch[0] 6, then the other channels, then fn_sp, blk_sp, lat_sp of the three CH3 indices
    // The groups are written at once, piece by piece. The bank words are written whole: pieces 0..3 fill the staging
    // word Wss, piece 4 completes it and carries it into the bank at the first free window of the port.
    // The window (ssq 1 read, 2 capture, 3 write) starts at sus 26 (the bank is free at 27..29) or with the stream idle
    // (sus 63); if the stream starts during the window, the window is abandoned and repeats. With the chip stopped (cen
    // at 0) one window every 4 clocks: ss_rdata is updated within 8 clocks, a bank write is carried out within 8.
    logic [255:0] g1, g2, g3, gfn, g4, g5, g6, g7, g8, g9;
    logic [767:0] gt;
    generate if (NCH != 3) begin : g_ss_stereo
        always_comb begin
            g4 = '0; gt = '0;
            g4[SG4_ACCR +: ACW] = acc_r; g4[SG4_HELDR +: ACW] = held_r; g4[SG4_FMR +: 16] = fm_r;
            for (int i = 0; i < NCH; i++) begin
                g4[SG4_PANL + i] = pan_l[i]; g4[SG4_PANR + i] = pan_r[i]; g4[SG4_AMS + 2*i +: 2] = ams[i]; g4[SG4_PMS + 3*i +: 3] = pms[i];
                g4[SG4_PANLQ + i] = g_stereo_out.pan_lq[i]; g4[SG4_PANRQ + i] = g_stereo_out.pan_rq[i];
                gt[sgt(i) +: TWS] = g_stereo_out.t1[i];        gt[sgt(NCH + i) +: TWS] = g_stereo_out.t3[i];  gt[sgt(2*NCH + i) +: TWS] = g_stereo_out.t2c[i];
                gt[sgt(3*NCH + i) +: TWS] = g_stereo_out.t2p[i]; gt[sgt(4*NCH + i) +: TWS] = g_stereo_out.t4[i];
                if (OPM) gt[sgt(5*NCH + i) +: TWS] = g_stereo_out.t3p[i];
            end
            g5 = gt[255:0]; g6 = gt[511:256]; g7 = gt[767:512];
            g4[SG4_LFO +: 4] = {lfo_en, lfo_f}; g4[SG4_DAC +: 10] = {dac_en, dac_d};
            g4[SG4_DACQ +: 9] = g_stereo_out.dac_q; g4[SG4_DACON] = g_stereo_out.dac_on_q;
            g4[SG4_LFOP +: 7] = lfo_pos; g4[SG4_LFOC +: 8] = lfo_cnt;
        end
    end else begin : g_ss_mono
        assign g4 = '0; assign g5 = '0; assign g6 = '0; assign g7 = '0; assign gt = '0;
    end endgenerate
    // 2151: G8 (LFO, noise, products) and G9 (DT2 of the operators, snapshots of KC/KF); zero in the other models
    always_comb begin
        g8 = '0; g9 = '0;
        if (OPM) begin
            g8[SG8_LPH +: 8] = lfo_phr; g8[SG8_LC +: 16] = lfo_pre; g8[SG8_X2] = lfo_x2; g8[SG8_CLK] = lfo_clk_q; g8[SG8_NEQ] = ne_q; g8[SG8_SQ0] = lfo_sq0; g8[SG8_XC +: 4] = lfo_xc; g8[SG8_LTOG +: 2] = lfrq_wc; g8[SG8_LTOGQ +: 2] = lfrq_wc_q; g8[SG8_LFRQ +: 8] = lfrq_r; g8[SG8_AMD +: 7] = amd_r; g8[SG8_PMD +: 7] = pmd_r; g8[SG8_W +: 2] = lfo_w;
            g8[SG8_NFRQ +: 5] = nfrq_r; g8[SG8_NE] = ne_r;
            g8[SG8_NX +: 17] = nx; g8[SG8_NC +: 5] = nc; g8[SG8_NTL +: 5] = ntl; g8[SG8_NTS +: 5] = nts; g8[SG8_NFO +: 5] = nfo; g8[SG8_NW0 +: 16] = nw0;
            g8[SG8_NFL +: 15] = {nready, nsign, nlh2, nfe, noe_cnt, noe_act, neo_r2, neo_inj, nprev_all, ncur_all, nprev_run, npend, nfirst, nprun, nhp};
            g8[SG8_AMP +: 15] = am_prod; g8[SG8_PMP +: 16] = pm_prod; g8[SG8_AMPN +: 15] = am_prod_n; g8[SG8_PMPN +: 16] = pm_prod_n;
            g8[SG8_AMW +: 8] = am_w_q; g8[SG8_PMW +: 9] = pm_w_q;
            g8[SG8_NZ +: 8] = lfo_nz; g8[SG8_LG +: 3] = lfo_g; g8[SG8_LFRQL +: 8] = lfrq_l;
            for (int i = 0; i < NSLOT; i++) g9[SG9_DT2 + 2*i +: 2] = dt2_op[i];
            for (int i = 0; i < NCH; i++) begin g9[SG9_FNF + 11*i +: 11] = fnf_ch[i]; g9[SG9_BLKF + 3*i +: 3] = blkf_ch[i]; end
            g9[SG9_NW1 +: 16] = nw1; g9[SG9_NWS +: 16] = nws;
        end
    end
    always_comb begin
        g1 = '0;
        g1[SG1_EGCNT +: 15] = egcnt; g1[SG1_EGPH +: 2] = egph; g1[SG1_EGMIS] = eg_missed; g1[SG1_RSTQ] = rst_q1;
        g1[SG1_RH +: RHW] = rh; g1[SG1_RSTT] = rst_turn; g1[SG1_PUT] = pu_tick; g1[SG1_PUC +: 4] = pu_cnt; g1[SG1_K +: SW] = k;
        g1[SG1_KON +: NSLOT] = kon; g1[SG1_KPCH +: CW] = kp_ch; g1[SG1_KPOP +: 4] = kp_op; g1[SG1_KVOP +: 4] = kv_op;
        g1[SG1_MODE +: 3] = mode_snap; g1[SG1_KPW +: 2] = kp_wait;
        g2 = '0;
        g2[SG2_ACC +: ACW] = acc; g2[SG2_HELD +: ACW] = held; g2[SG2_FMSND +: 16] = fm_snd;
        for (int i = 0; i < NCH; i++) begin g2[SG2_ALG + 3*i +: 3] = sh_alg[i]; g2[SG2_ALGR + 3*i +: 3] = sh_algr[i]; g2[SG2_FB + 3*i +: 3] = sh_fb[i]; end
        g3 = '0;
        for (int i = 0; i < NF; i++) begin
            g3[SG3_FV + i] = fv[i]; g3[SG3_FOLD + i] = fold[i]; g3[SG3_FKIND + 4*i +: 4] = fkind[i]; g3[SG3_FSLOT + SW*i +: SW] = fslot[i];
            g3[SG3_FREM + FW*i +: FW] = frem[i]; g3[SG3_FDT + 8*i +: 8] = fdt[i];
        end
        gfn = '0;
        for (int i = 0; i < NCH; i++) begin gfn[sgf_fn(i) +: 11] = fn_ch[i]; gfn[sgf_bl(i) +: 3] = blk_ch[i]; gfn[sgf_lt(i) +: 6] = lat_ch[i]; end
        for (int i = 0; i < 3; i++) begin gfn[sgf_sn(i) +: 11] = fn_sp[i]; gfn[sgf_sb(i) +: 3] = blk_sp[i]; gfn[sgf_sl(i) +: 6] = lat_sp[i]; end
    end
    // save-state word inside the FM section and groups (the last four words of the bank: GW .. GW+3)
    logic [AW-1:0] ss_w;
    logic          ss_is_g, ss_is_h;
    assign ss_w    = ss_addr[3 +: AW];
    // 2151: the bank (64 words) fills the region [9] = 0; the groups are in [9] = 1 at words [6:3] 0..3 (G1, G2, G3, fnum) and
    // 4..6 (G4, G5, G6); the other models have them in words GW.. and GW-4.. of the bank
    assign ss_is_g = OPM ? (ss_addr[9] && ss_addr[6:5] == 2'b00) : (int'(ss_w) >= GW);
    assign ss_is_h = OPM ? (ss_addr[9] && ss_addr[6:5] == 2'b01) : ((NCH == 6) && (int'(ss_w) >= GW - 4) && (int'(ss_w) < GW - 1));   // G4..G6 (56..58); 2151 also G7 (word 7)
    function automatic logic [255:0] ss_merge(input logic [255:0] g, input logic [2:0] p, input logic [31:0] d);
        ss_merge = g;
        ss_merge[32 * int'(p) +: 32] = d;
    endfunction
    assign g1_new  = ss_merge(g1,  ss_addr[2:0], ss_wdata);
    assign g2_new  = ss_merge(g2,  ss_addr[2:0], ss_wdata);
    assign g3_new  = ss_merge(g3,  ss_addr[2:0], ss_wdata);
    assign gfn_new = ss_merge(gfn, ss_addr[2:0], ss_wdata);
    assign ss_we_g1  = ss_we && ss_is_g && (ss_w[1:0] == 2'd0);
    assign ss_we_g2  = ss_we && ss_is_g && (ss_w[1:0] == 2'd1);
    assign ss_we_g3  = ss_we && ss_is_g && (ss_w[1:0] == 2'd2);
    assign ss_we_gfn = ss_we && ss_is_g && (ss_w[1:0] == 2'd3);
    assign g4_new = ss_merge(g4, ss_addr[2:0], ss_wdata);
    assign g5_new = ss_merge(g5, ss_addr[2:0], ss_wdata);
    assign g6_new = ss_merge(g6, ss_addr[2:0], ss_wdata);
    assign g7_new = ss_merge(g7, ss_addr[2:0], ss_wdata);
    assign g8_new = ss_merge(g8, ss_addr[2:0], ss_wdata);
    assign g9_new = ss_merge(g9, ss_addr[2:0], ss_wdata);
    assign gt_new = {g7_new, g6_new, g5_new};
    assign ss_we_g4  = ss_we && ss_is_h && (ss_w[1:0] == 2'd0);
    assign ss_we_g5  = ss_we && ss_is_h && (ss_w[1:0] == 2'd1);
    assign ss_we_g6  = ss_we && ss_is_h && (ss_w[1:0] == 2'd2);
    // 2151: G7 = word 7, G8 and G9 = words 8 and 9 of the region of the groups
    logic ss_is_o;
    assign ss_is_o   = OPM && ss_addr[9] && (ss_addr[6:3] == 4'd8 || ss_addr[6:3] == 4'd9);
    assign ss_we_g7  = OPM && ss_we && ss_addr[9] && (ss_addr[6:3] == 4'd7);
    assign ss_we_g8  = OPM && ss_we && ss_addr[9] && (ss_addr[6:3] == 4'd8);
    assign ss_we_g9  = OPM && ss_we && ss_addr[9] && (ss_addr[6:3] == 4'd9);
    logic [2:0] ss_we_gtv;
    assign ss_we_gtv = {ss_we_g7, ss_we_g6, ss_we_g5};
    // bank word being written: staging and request
    logic [W_WORD-1:0] Wss;
    logic          ss_pend;
    logic [AW-1:0] ss_a_q;
    logic [1:0]  ssq;
    logic        ss_go, ss_wr_now;
    // 2151: with the tick of 26 clocks the window starts at sus 20 (bank free at 20..24: the reads end at 18, word A is written
    // at 19 and B at 25)
    assign ss_go = (ssq == 2'd0) && (sus == (OPM ? 6'd20 : 6'd26) || (sus == 6'd63 && !cutoff_raw));
    assign ss_wr_now = (ssq == 2'd3) && ss_pend;
    always_ff @(posedge clk) begin
        unique case (ssq)
            2'd0:        ssq <= ss_go ? 2'd1 : 2'd0;
            2'd1, 2'd2:  ssq <= cutoff_raw ? 2'd0 : ssq + 2'd1;
            default:     ssq <= 2'd0;
        endcase
        if (rst) ss_pend <= 1'b0;
        else if (ss_we && !ss_is_g && !ss_is_h && !ss_is_o) begin
            unique case (ss_addr[2:0])
                3'd0: Wss[31:0]   <= ss_wdata;
                3'd1: Wss[63:32]  <= ss_wdata;
                3'd2: Wss[95:64]  <= ss_wdata;
                3'd3: Wss[127:96] <= ss_wdata;
                default: begin Wss[W_WORD-1:128] <= ss_wdata[W_WORD-129:0]; ss_pend <= 1'b1; ss_a_q <= ss_w; end
            endcase
        end
        else if (ss_wr_now) ss_pend <= 1'b0;
    end
    initial begin ssq = 2'd0; ss_pend = 1'b0; end
    // read: at ssq 1 the address and the piece of the group are snapshotted, at ssq 2 the piece comes out (group or bank word)
    logic [31:0] ss_gsl, ss_gsl_q, ss_bsl;
    logic        ss_isg_q;
    logic [2:0]  ss_p_q;
    always_comb begin
        // all eight pieces of every group: those beyond the end of the group are zero and the synthesis prunes them
        unique case (ss_w[1:0])
            2'd0: ss_gsl = ss_is_o ? g8[32 * int'(ss_addr[2:0]) +: 32] : ss_is_h ? g4[32 * int'(ss_addr[2:0]) +: 32] : g1[32 * int'(ss_addr[2:0]) +: 32];
            2'd1: ss_gsl = ss_is_o ? g9[32 * int'(ss_addr[2:0]) +: 32] : ss_is_h ? g5[32 * int'(ss_addr[2:0]) +: 32] : g2[32 * int'(ss_addr[2:0]) +: 32];
            2'd2: ss_gsl = ss_is_h ? g6[32 * int'(ss_addr[2:0]) +: 32] : g3[32 * int'(ss_addr[2:0]) +: 32];
            default: ss_gsl = ss_is_h ? g7[32 * int'(ss_addr[2:0]) +: 32] : gfn[32 * int'(ss_addr[2:0]) +: 32];
        endcase
        unique case (ss_p_q)
            3'd0: ss_bsl = rdata[31:0];
            3'd1: ss_bsl = rdata[63:32];
            3'd2: ss_bsl = rdata[95:64];
            3'd3: ss_bsl = rdata[127:96];
            default: ss_bsl = {{(160-W_WORD){1'b0}}, rdata[W_WORD-1:128]};
        endcase
    end
    always_ff @(posedge clk) begin
        if (ssq == 2'd1) begin ss_gsl_q <= ss_gsl; ss_isg_q <= ss_is_g | ss_is_h | ss_is_o; ss_p_q <= ss_addr[2:0]; end
        if (ssq == 2'd2) ss_rdata <= ss_isg_q ? ss_gsl_q : ss_bsl;
    end

    // ---------------------------------------------------------------- bank accesses per clock of the stream
    always_comb begin
        raddr = '0; we = 1'b0; waddr = '0; wdata = '0;
        begin
            unique case (sus)
                6'd2, 6'd4, 6'd6:  raddr = fuse_tgt;
                6'd3, 6'd5, 6'd7:  begin if (fuse_v_q && !fuse_blk_q) begin we = 1'b1; waddr = fuse_tgt_q; wdata = fused; end end
                6'd8:  raddr = {1'b1, k};
                6'd9:  raddr = {1'b1, mA_slot};
                6'd10: raddr = {1'b1, mB_slot};
                6'd11, 6'd12, 6'd13, 6'd14, 6'd15, 6'd16, 6'd17, 6'd18: raddr = {1'b0, k};
                6'd19: begin we = 1'b1; waddr = {1'b0, k}; wdata = reset_wr ? Ak_rst : Ak_new; end
                6'd25: begin we = 1'b1; waddr = {1'b1, k}; wdata = Bk_new; end
                default: ;
            endcase
            if (ssq == 2'd1) raddr = ss_w;
            if (ss_wr_now) begin we = 1'b1; waddr = ss_a_q; wdata = Wss; end
        end
    end
endmodule
