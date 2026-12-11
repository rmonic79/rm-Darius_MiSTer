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
// rtl/rmOKIADPCM_ss.svh  -  the MAP of the save state, declared once
//
// Included INSIDE the package rmOKIADPCM_pkg (so that the ss_addr width of the
// shells is derived in the parameter list, before the ports). It builds the ordered
// list of the widths of the state fields of the variant (SPECIFICATION section 3.6,
// docs/11 section 7.1.2, docs/12 sections 1.13 and 2.13, docs/13 section 4.10.2) and
// from it, with the functions of the package, the positions and the number of words.
//
// RULES (SPECIFICATION section 3.6.1):
//  1. EVERY flip-flop enters the save state, with the sole exception of the constants
//     decoded from the frequency pins (T_END, T_FALL, T_CAP, T_OUT);
//  2. order: CORE first, then the SURROUNDING logic; in the core the packing is PER
//     CHANNEL (pred0, idx0, s_cur0, pcm_r0, pred1, ...), then acc, lc_r, ch_r, st;
//  3. no field split across two words, spare bits at zero; SS_WORDS is counted from
//     the packing; a register added later goes AT THE END.
//  4. the map is that of the maximum configuration of the variant and does not
//     change when a detail parameter changes: a field not synthesised stays
//     RESERVED (reads zero, ignores the write). ONLY P_SER_EN, P_ENC_EN and P6258_SA
//     change the map (configurations listed apart in SPECIFICATION section 3.6.4).
//
// Every field has a fixed index in the list; every module receives the whole list
// (P_SS_W) and the index of its first field (P_SS_F0), and derives with ss_pos() the
// fixed slice of ss_di it loads from and its position in ss_do.
//
// Fields ADDED AT THE END with respect to the inventories of the specification
// (declared in the delivery, SPECIFICATION section 3.6.1 rule 3):
//   6258: recm_r 1 (the RECM monitor rises/falls at the FALLING edge of VCK: it is a
//         register, docs/12 sections 1.7.4-1.7.5); with P6258_SA = 1: d15_q 2 (D1 and D5
//         sampled at cen for the edge of the internal RAM); with P_ENC_EN = 1: dn 13,
//         q_code 4, q_st 3 (the quantiser was not in the inventory of the 6258);
//   6295: att_bit_r 1 (the coefficient bit, registered to keep the cone to one
//         level), stop_pend 4 (the stop applies at the next sample), tab_ch 2 (the
//         channel whose voice is being read), act 4 (channel decoding: distinct from
//         busy, which rises 15 n earlier), start_pend 4 (voice to read from the
//         table); turn_ph is 3 bits wide (was 2): four phases plus the rest.
// ---------------------------------------------------------------------------

// ---- number of fields of each group (order = packing order) ----
// core: per channel c: 4c+0 pred, 4c+1 idx, 4c+2 s_cur, 4c+3 pcm_r; then acc, lc_r, ch_r, st
function automatic int ssf_core_n(input int nch); return 4 * nch + 4; endfunction
// tick 5205: t, vck, win_ok, irst, rst_pend, pin_d, res_q(2)
// tick 6585: t, vck, win_ok, irst, dis_pend, res_q(2)
// tick 5218: t, vck, irst, rst_lat, res_q(2)
localparam int SSF_TICK5205_N = 7;
localparam int SSF_TICK6585_N = 6;
localparam int SSF_TICK5218_N = 5;
// ser: sr_in, sick_sync(2), sick_d, sick_cnt(reserved), pcm_in(12|0), sr_out, sock_div, sock, sock_bit, scon(1|0)
localparam int SSF_SER_N    = 10;
// enc: dn, q_code, q_st
localparam int SSF_ENC_N    = 3;
// 5218 shell: ana_syn, d_out_nib
localparam int SSF_5218SH_N = 2;
// 6258 bus: fs_cnt, vck, mck, mck_half, nib_sel, mode, mck_phase_cnt,
//           cs_sync(2), rd_sync(2), wr_sync(2), wr_q3, rd_q3, d_in_lat, d_out, cmd(3), ptr, ac_sync(2), dc_lat,
//           at the end of the group: recm_r
localparam int SSF_6258BUS_N = 19;
// 6258 mem: iram[16] (16 whole words), cnt_hi, cnt_lo, sfr, sfr_cnt, fst, ca_lat, a_out,
//           stsp_sync(3), pause_sync(3), frst_sync(3), pause_state, hz2_cnt, hz2, vds_cnt, vds_prev, vds_lag, mem_fsm,
//           at the end of the group: d15_q (D1 and D5 sampled at cen, for the edge of the internal RAM)
localparam int SSF_6258MEM_N = 16 + 18;
// 6295 voice: per channel c (7 fields): cur_addr, end_addr, byte_buf, nib_sel, att, busy, start_dly;
//             mix_acc, att_acc, att_cnt, turn_ph, turn_ch, snd_out; smp_cnt, irst;
//             slot_fsm, rom_lat_cnt, a_out, fetch_ch; tab_state, phrase_lat, seq_state;
//             cs_sync(2), rd_sync(2), wr_sync(2), wr_q3, rd_q3, i_lat, d_out, res_sync(2);
//             at the end: att_bit_r, stop_pend, tab_ch, act, start_pend
localparam int SSF_6295_N   = 7 * 4 + 6 + 2 + 4 + 3 + 8 + 5;

// ---- construction of the list of widths ----------------------------------------
// v: variant; nch: channels of the core; w_acc: width of the accumulator;
// tw: width of the phase counter of the surrounding logic (5205/5218/6585);
// ser/enc/sa: P_SER_EN, P_ENC_EN, P6258_SA (the only three that change the map).
function automatic ss_w_t ss_build(input variant_e v, input int nch, input int w_acc,
                                   input int tw, input bit ser, input bit enc, input bit sa);
    ss_w_t w;
    int k;
    w = '0;
    k = 0;
    // core
    for (int c = 0; c < nch; c++) begin
        w = ss_w_set(w, k, 12); k++;            // pred
        w = ss_w_set(w, k, 6); k++;             // idx (IXW = 6)
        w = ss_w_set(w, k, 11); k++;            // s_cur (P_STEP_W = 11), P_D_REG = 1
        w = ss_w_set(w, k, 12); k++;            // pcm_r
    end
    w = ss_w_set(w, k, w_acc); k++;             // acc (13 / 12)
    w = ss_w_set(w, k, 4); k++;                 // lc_r
    w = ss_w_set(w, k, chw_of(nch)); k++;       // ch_r (0 with one channel: it does not exist)
    w = ss_w_set(w, k, 4); k++;                 // st: FOUR bits since 2026-09-29 (nine micro-steps)
    // surrounding logic
    case (v)
        V5205: begin
            w = ss_w_set(w, k, tw); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 2); k++;
        end
        V6585: begin
            w = ss_w_set(w, k, tw); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 2); k++;
        end
        V5218: begin
            w = ss_w_set(w, k, tw); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 2); k++;                 // timing and reset (12)
            if (ser) begin
                w = ss_w_set(w, k, 12); k++; w = ss_w_set(w, k, 2); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 0); k++; w = ss_w_set(w, k, 0); k++;                // sr_in, sick_sync, sick_d, sick_cnt(reserved), pcm_in absent
                w = ss_w_set(w, k, 12); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 4); k++; w = ss_w_set(w, k, 1); k++;                // sr_out, sock_div(1), sock, sock_bit, scon
            end
            if (enc) begin
                w = ss_w_set(w, k, 13); k++; w = ss_w_set(w, k, 4); k++; w = ss_w_set(w, k, 3); k++;                                        // dn, q_code, q_st
            end
            w = ss_w_set(w, k, 1); k++;  w = ss_w_set(w, k, 4); k++;                                                    // ana_syn, d_out_nib
        end
        V6258: begin
            w = ss_w_set(w, k, 10); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 2); k++; w = ss_w_set(w, k, 3); k++;   // A (19)
            w = ss_w_set(w, k, 2); k++; w = ss_w_set(w, k, 2); k++; w = ss_w_set(w, k, 2); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 8); k++; w = ss_w_set(w, k, 8); k++;     // B (35, map 94)
            w = ss_w_set(w, k, 3); k++; w = ss_w_set(w, k, 5); k++; w = ss_w_set(w, k, 2); k++; w = ss_w_set(w, k, 1); k++;
            w = ss_w_set(w, k, 1); k++;                                                                                  // recm_r (end of group B)
            if (ser) begin                                                                                               // C (48)
                w = ss_w_set(w, k, 12); k++; w = ss_w_set(w, k, 2); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 0); k++; w = ss_w_set(w, k, 12); k++;               // adsi_sr, sick_sync, sick_d, (sick_cnt absent), pcm_in
                w = ss_w_set(w, k, 12); k++; w = ss_w_set(w, k, 4); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 4); k++; w = ss_w_set(w, k, 0); k++;                // daso_sr, sock_div(4), sock, sock_bit, (scon absent)
            end
            if (sa) begin                                                                                                // D (337 useful)
                for (int i = 0; i < 16; i++) begin w = ss_w_set(w, k, 32); k++; end                                     // iram: one word per word, 13 bits used
                w = ss_w_set(w, k, 13); k++; w = ss_w_set(w, k, 8); k++; w = ss_w_set(w, k, 18); k++; w = ss_w_set(w, k, 5); k++; w = ss_w_set(w, k, 8); k++; w = ss_w_set(w, k, 3); k++; w = ss_w_set(w, k, 19); k++;
                w = ss_w_set(w, k, 3); k++; w = ss_w_set(w, k, 3); k++; w = ss_w_set(w, k, 3); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 12); k++; w = ss_w_set(w, k, 1); k++;
                w = ss_w_set(w, k, 8); k++; w = ss_w_set(w, k, 12); k++; w = ss_w_set(w, k, 10); k++; w = ss_w_set(w, k, 2); k++;
                w = ss_w_set(w, k, 2); k++;                                                                              // d15_q (end of group D)
            end
            if (enc) begin                                                                                               // at the end: quantiser
                w = ss_w_set(w, k, 13); k++; w = ss_w_set(w, k, 4); k++; w = ss_w_set(w, k, 3); k++;
            end
        end
        V6295: begin
            for (int c = 0; c < 4; c++) begin
                w = ss_w_set(w, k, 18); k++; w = ss_w_set(w, k, 18); k++; w = ss_w_set(w, k, 8); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 4); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 7); k++; // 57 per channel
            end
            w = ss_w_set(w, k, 14); k++; w = ss_w_set(w, k, 14); k++; w = ss_w_set(w, k, 4); k++; w = ss_w_set(w, k, 3); k++; w = ss_w_set(w, k, 2); k++; w = ss_w_set(w, k, 12); k++;   // turn (turn_ph at 3 bits)
            w = ss_w_set(w, k, 8); k++;  w = ss_w_set(w, k, 1); k++;                                                     // timing
            w = ss_w_set(w, k, 4); k++;  w = ss_w_set(w, k, 3); k++; w = ss_w_set(w, k, 18); k++; w = ss_w_set(w, k, 2); k++;                            // fetch
            w = ss_w_set(w, k, 3); k++;  w = ss_w_set(w, k, 7); k++; w = ss_w_set(w, k, 1); k++;                                         // table and commands
            w = ss_w_set(w, k, 2); k++; w = ss_w_set(w, k, 2); k++; w = ss_w_set(w, k, 2); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 1); k++; w = ss_w_set(w, k, 8); k++; w = ss_w_set(w, k, 4); k++; w = ss_w_set(w, k, 2); k++; // bus
            w = ss_w_set(w, k, 1); k++;  w = ss_w_set(w, k, 4); k++; w = ss_w_set(w, k, 2); k++; w = ss_w_set(w, k, 4); k++; w = ss_w_set(w, k, 4); k++;   // at the end: att_bit_r, stop_pend, tab_ch, act, start_pend
        end
        default: ;
    endcase
    return w;
endfunction
