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
// rtl/rmOKIADPCM_pkg.sv  -  package of the OKI/MSM ADPCM family
//
// Variant codes, parameter enumerations, ALL the localparams derived from the
// variant (widths, dividers, pin maps, instants), pure functions without state.
// No logic. No '*' operator on signals.
//
// Source of every number: docs/SPECIFICATION.md (the entry point, it takes
// precedence), docs/10 (core), docs/11 (5205/5218/6585), docs/12 (6258/6295), docs/13.
// Tags: [READ] data book with the page, [COMPUTED] with the formula, [MEASURED]
// docs/06 or a gate, [INTERPRETATION], [ASSUMED], [UNKNOWN] parameter with a default.
//
// Naming rule (SPECIFICATION section 3.1): P_ = parameter of the RTL (it enters the
// synthesis); RM_ = constant or macro of the bench ONLY (RM_BANCO, RM_CHK).
//
// Some names of enumerated values of the specification collide with each other in
// the same package (FLOOR, ZERO, WRAP, NONE recur in different enums). Where there
// was a collision the value carries a prefix, and the alias is written beside it:
//   P_Q_RULE : Q_FLOOR / Q_ROUND_HALF_UP   (spec: FLOOR / ROUND_HALF_UP)
//   P_Q_SAT  : Q_CLIP7 / Q_WRAP            (spec: CLIP7 / WRAP)
//   P5218_D0_OUT_3B : D0_ZERO / D0_COPY_B1 (spec: ZERO / COPY_B1)
//   P6258_PTR_LAW   : PTR_DIRECT / PTR_ZERO / PTR_TABLE (spec: DIRECT/ZERO/TABLE)
//   P6258_MEM       : MEM_NONE / MEM_SRAM_ROM / MEM_DRAM (spec: NONE/SRAM_ROM/DRAM)
// ---------------------------------------------------------------------------
package rmOKIADPCM_pkg;

    // --- variant ----------------------------------------------------------
    typedef enum int { V5205 = 0, V5218 = 1, V6258 = 2, V6295 = 3, V6585 = 4 } variant_e;

    // --- core (SPECIFICATION section 3.2) -----------------------------------
    typedef enum int { M4 = 0, M3 = 1, M_PIN = 2 }            mode_e;        // P_MODE
    typedef enum int { HIGH = 0, LOW = 1 }                    mode3_map_e;   // P_MODE3_MAP
    typedef enum int { WRAP = 0, SAT = 1, MSB_INJECT = 2 }    ovf_e;         // P_OVF
    typedef enum int { TBL_MEAS = 0, TBL_FLAT = 1 }           tbl_src_e;     // P_TBL_SRC
    typedef enum int { MIDSCALE = 0, HOLD_LAST = 1 }          out_rst_e;     // P_OUT_RST
    typedef enum int { PROSEGUE = 0, CENTRO = 1, CENTRO_E_INDICE = 2 } phrase_reset_e; // P6295_PHRASE_RESET (continue / centre / centre and index)

    // --- timing wrapper (SPECIFICATION section 3.3, docs/11 section 5) --------
    typedef enum int { STOP = 0, DIV_MIN = 1 }                sel_hh_e;      // P_SEL_HH
    typedef enum int { FIXED = 0, PROP = 1 }                  cap_law_e;     // P5205_CAP_LAW / P5205_OUT_LAW
    typedef enum int { FLOOR = 0, CEIL = 1 }                  rnd_e;         // P6585_CAP_RND
    typedef enum int { OFF = 0 }                              lpf_e;         // P6585_LPF: OFF only

    // --- 5218 / analysis (SPECIFICATION section 3.4) --------------------------
    typedef enum int { LATCH_SYM = 0, PIN_DIRECT = 1 }        rst_reassert_e; // P5218_RST_REASSERT
    typedef enum int { RISING = 0, FALLING = 1 }              edge_e;        // P5218_SICK_EDGE
    typedef enum int { MSB_FIRST = 0, LSB_FIRST = 1 }         order_e;       // P5218_ADSI_ORDER
    typedef enum int { H_IS_BIN = 0, H_IS_TOC = 1 }           bintoc_pol_e;  // P5218_BINTOC_POL
    typedef enum int { LOW_FIRST = 0, HIGH_FIRST = 1 }        sock_phase_e;  // P5218_SOCK_PHASE
    typedef enum int { D0_ZERO = 0, D0_COPY_B1 = 1 }          d0_out_e;      // P5218_D0_OUT_3B
    typedef enum int { Q_FLOOR = 0, Q_ROUND_HALF_UP = 1 }     q_rule_e;      // P_Q_RULE
    typedef enum int { Q_CLIP7 = 0, Q_WRAP = 1 }              q_sat_e;       // P_Q_SAT
    typedef enum int { CODE_0000 = 0, CODE_1000 = 1 }         q_zero_e;      // P_Q_ZERO

    // --- 6258 (docs/12 section 4.2) ------------------------------------------
    typedef enum int { PTR_DIRECT = 0, PTR_ZERO = 1, PTR_TABLE = 2 } ptr_law_e; // P6258_PTR_LAW
    typedef enum int { MEM_NONE = 0, MEM_SRAM_ROM = 1, MEM_DRAM = 2 } mem_e;   // P6258_MEM

    // --- fixed widths of the project ------------------------------------------
    localparam int PRED_W = 12;   // [READ] on the 5205 only ([87] p. 30), [COMPUTED] elsewhere. It is NOT a parameter.
    localparam logic [PRED_W-1:0] P_RST_PRED_DFLT = 12'd2048; // [COMPUTED] rest at 1/2 VDD, read on 3 variants

    // --- defaults derived from the variant (SPECIFICATION section 3.2, docs/10 section 4.1) ---
    function automatic mode_e dflt_mode(input variant_e v);
        // [READ] the 4B/3B pin exists on 5205 / 5218 / 6258; not on the 6295 ([94] p. 64) and the 6585 ([94] p. 55)
        return (v == V6295 || v == V6585) ? M4 : M_PIN;
    endfunction
    function automatic mode3_map_e dflt_mode3_map(input variant_e v);
        // [READ] 5205: D0 to ground -> HIGH bits ([94] p. 44); 6258: {B2,B1,B0} -> LOW bits ([94] p. 467); 5218 [ASSUMED] as the 5205
        return (v == V6258) ? LOW : HIGH;
    endfunction
    function automatic ovf_e dflt_ovf(input variant_e v);
        // WRAP on the 5205 [READ] [87] p. 30; MSB_INJECT on 5218/6258/6585 [INTERPRETATION]; WRAP on the 6295 [UNKNOWN]
        return (v == V5205 || v == V6295) ? WRAP : MSB_INJECT;
    endfunction
    function automatic int dflt_nch(input variant_e v);
        return (v == V6295) ? 4 : 1;
    endfunction
    function automatic bit dflt_ch_init(input variant_e v);
        return (v == V6258 || v == V6295);   // P_CH_INIT derived
    endfunction
    function automatic bit dflt_enc_en(input variant_e v);
        return (v == V5218);                 // P_ENC_EN: 1 on the 5218, 0 on the 6258 (P6258_ANALYZER)
    endfunction
    function automatic bit dflt_ser_en(input variant_e v);
        return (v == V5218 || v == V6258);   // P_SER_EN: serial paths on 5218 and 6258
    endfunction
    function automatic bit dflt_nib_hi_first(input variant_e v);
        // [READ] 6258: D0-D3 first ([94] p. 467); 6295: D4-D7 first ([94] p. 74)
        return (v == V6295);
    endfunction

    // Derived internal widths (SPECIFICATION section 0.3):
    //   |q| max at 4 bits = 1552+776+388+194 = 2910 -> 12 bits
    //   |q| max at 3 bits (HIGH map) = 3104+1552+388 = 5044 -> 13 bits  [COMPUTED, acceptance test 2 X2]
    //   W_SUM = W_ACC + 2 (sign + growth): 4095 + 5044 = 9139 -> 15 bits signed
    function automatic int w_acc_of(input mode_e m);
        return (m == M4) ? 12 : 13;
    endfunction
    function automatic int w_sum_of(input mode_e m);
        return w_acc_of(m) + 2;
    endfunction
    function automatic int chw_of(input int nch);
        return (nch > 1) ? $clog2(nch) : 0;
    endfunction

    // --- sampling clock dividers, per variant ----------------------------------
    // sel[1] = S1 / SAM1, sel[0] = S2 / SAM2 on ALL variants (SPECIFICATION section 3.3).
    // TRAP: the mixed combinations of 5205/5218 and 6585 are SWAPPED.
    // 5205/5218 [READ] [87] p. 29, [94] p. 45, p. 425: 00->96, 01->64, 10->48, 11 forbidden
    // 6585      [COMPUTED] from [94] p. 59 and fosc 640 kHz: 00->160, 01->40, 10->80, 11->20
    // 6258      [READ] [94] p. 466 Table 1: 00->1024, 01->512, 10->768, 11 forbidden
    function automatic int div_5205(input logic [1:0] sel, input sel_hh_e hh);
        case (sel)
            2'b00:   return 96;
            2'b01:   return 64;
            2'b10:   return 48;
            default: return (hh == DIV_MIN) ? 48 : 0;   // 0 = counter stopped (STOP)
        endcase
    endfunction
    function automatic int div_6585(input logic [1:0] sel);
        case (sel)
            2'b00:   return 160;
            2'b01:   return 40;
            2'b10:   return 80;
            default: return 20;
        endcase
    endfunction
    function automatic int div_6258(input logic [1:0] sel, input int hh);
        case (sel)
            2'b00:   return 1024;
            2'b01:   return 512;
            2'b10:   return 768;
            default: return (hh == 1) ? 512 : 0;        // P6258_SAM_HH: 0 = VCK stopped [ASSUMED], 1 = as /512
        endcase
    endfunction

    // --- 6295: table of the attenuator coefficients (docs/12 section 2.6.3) ---
    // Integers over 256 [ASSUMED] from the printed dB alone ([94] p. 72); the even
    // codes are exact powers of two, the 1/16 of 8h is printed; entries 9..15
    // repeat entry 8 ([READ] as an absence). Default NOT at gap 0 (+-1.2 %).
    // The parameter tables are PACKED VECTORS (9 bits per entry): a packed
    // parameter crosses every tool without surprises; the functions
    // att_get/slot_get/ptr_get read entry i.
    localparam int ATT_VW = 9;                          // 0..256 fits in 9 bits
    typedef logic [16*ATT_VW-1:0] att_tbl_t;
    function automatic int att_get(input att_tbl_t t, input int i);
        return int'(t[i*ATT_VW +: ATT_VW]);
    endfunction
    function automatic att_tbl_t att_set(input att_tbl_t t, input int i, input int v);
        att_tbl_t r; r = t; r[i*ATT_VW +: ATT_VW] = ATT_VW'(v); return r;
    endfunction
    function automatic att_tbl_t att_dflt();
        att_tbl_t r; r = '0;
        r = att_set(r, 0, 256); r = att_set(r, 1, 177); r = att_set(r, 2, 128); r = att_set(r, 3, 89);
        r = att_set(r, 4, 64);  r = att_set(r, 5, 48);  r = att_set(r, 6, 32);  r = att_set(r, 7, 24);
        for (int i = 8; i < 16; i++) r = att_set(r, i, 16);      // 8h printed; 9h..Fh = as 8h [UNKNOWN]
        return r;
    endfunction
    localparam att_tbl_t P6295_ATT_NUM_DFLT = att_dflt();

    // 6295: fetch instants per channel, in periods of fosc from the start of the sample
    // [ASSUMED] docs/12 section 2.8.3: {0, 8, 16, 24}, 8 bits per entry
    typedef logic [4*8-1:0] slot_t;
    function automatic int slot_get(input slot_t t, input int i);
        return int'(t[i*8 +: 8]);
    endfunction
    localparam slot_t P6295_SLOT_OFS_DFLT = {8'd24, 8'd16, 8'd8, 8'd0};

    // 6258: optional map of the pointers (P6258_PTR_LAW = PTR_TABLE), 6 bits per entry, identity by default
    typedef logic [32*6-1:0] ptr_map_t;
    function automatic int ptr_get(input ptr_map_t t, input int i);
        return int'(t[i*6 +: 6]);
    endfunction
    function automatic ptr_map_t ptr_map_identity();
        ptr_map_t m; m = '0;
        for (int i = 0; i < 32; i++) m[i*6 +: 6] = 6'(i);
        return m;
    endfunction
    localparam ptr_map_t P6258_PTR_MAP_DFLT = ptr_map_identity();

    // --- save state: packing into 32-bit words (SPECIFICATION section 3.6) ---
    // The fields are packed from bit 0 upwards, in the declared order, NO field
    // split across two words, the spare bits at zero. A field of width 0 does not
    // exist (e.g. ch_r with P_NCH = 1). A field of width 32 takes a whole word (the
    // words of the internal RAM of the 6258).
    // SS_WORDS is counted FROM THE PACKING, never as (SSW+31)/32 (acceptance test 2 N4).
    // The list of widths is a PACKED VECTOR (6 bits per field, values 0..32): a
    // packed parameter passes through every tool without surprises.
    localparam int SS_MAXF = 128;
    localparam int SS_FW   = 6;
    typedef logic [SS_MAXF*SS_FW-1:0] ss_w_t;

    function automatic int ss_w_get(input ss_w_t w, input int i);
        return int'(w[i*SS_FW +: SS_FW]);
    endfunction
    function automatic ss_w_t ss_w_set(input ss_w_t w, input int i, input int n);
        ss_w_t r;
        r = w;
        r[i*SS_FW +: SS_FW] = SS_FW'(n);
        return r;
    endfunction

    // absolute position (bit) of field k in the packed vector
    function automatic int ss_pos(input ss_w_t w, input int k);
        int p, n;
        p = 0;
        for (int i = 0; i <= k && i < SS_MAXF; i++) begin
            n = ss_w_get(w, i);
            if (n > 0) begin
                if ((p % 32) + n > 32) p = ((p / 32) + 1) * 32;
                if (i == k) return p;
                p = p + n;
            end
        end
        return p;
    endfunction
    // number of packed bits (end of the last field)
    function automatic int ss_nbits(input ss_w_t w);
        int p, n;
        p = 0;
        for (int i = 0; i < SS_MAXF; i++) begin
            n = ss_w_get(w, i);
            if (n > 0) begin
                if ((p % 32) + n > 32) p = ((p / 32) + 1) * 32;
                p = p + n;
            end
        end
        return p;
    endfunction
    // number of 32-bit words
    function automatic int ss_nwords(input ss_w_t w);
        return (ss_nbits(w) + 31) / 32;
    endfunction
    // sum of the useful bits (SSW), to compare with the inventory of SPECIFICATION section 3.6.4
    function automatic int ss_nuseful(input ss_w_t w);
        int s;
        s = 0;
        for (int i = 0; i < SS_MAXF; i++) s = s + ss_w_get(w, i);
        return s;
    endfunction
    // width of ss_addr: at least 1 bit
    function automatic int ss_aw(input int nwords);
        return (nwords > 1) ? $clog2(nwords) : 1;
    endfunction

    // --- the MAP of the save state, declared once (rtl/rmOKIADPCM_ss.svh) ---
    `include "rmOKIADPCM_ss.svh"

endpackage
