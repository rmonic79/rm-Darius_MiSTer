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

// rmYM2203_pkg - constants and layout of the per-slot state in the bank (docs/01-architecture.md §2).
// The bank is an MLAB of 32 x 140: word A (address = slot) holds the registers, the PG and the EG; word B
// (address = 16 + slot) holds the modulation memory (the outputs of the last two rounds).
// The measured latencies (docs/02-behaviour.md, "Latencies") are reproduced by the delay with which a write is
// merged into the word (rm_fm), not by copies of state.
// Slot order: ch0S1 ch1S1 ch2S1 ch0S3 ch1S3 ch2S3 ch0S2 ch1S2 ch2S2 ch0S4 ch1S4 ch2S4
// (slot = 3*op + ch, op: 0 S1, 1 S3, 2 S2, 3 S4).
package rmYM2203_pkg;
    localparam int W_WORD  = 140;
    // ---------------- word A ----------------
    // operator registers ($30-$9F)
    localparam int F_MUL   = 0;    // 4
    localparam int F_DT    = 4;    // 3
    localparam int F_TL    = 7;    // 7
    localparam int F_AR    = 14;   // 5
    localparam int F_KS    = 19;   // 2
    localparam int F_DR    = 21;   // 5
    localparam int F_SR    = 26;   // 5
    localparam int F_RR    = 31;   // 4
    localparam int F_SL    = 35;   // 4
    localparam int F_SSG   = 39;   // 4
    // channel registers ($A0-$B2) in the S4 word of the channel; the special CH3 fnums ($A8-$AE) in the
    // S1/S3/S2 words of ch2; the latch of the high byte ($A4-$A6, $AC-$AE) in the same word
    localparam int F_FNUM  = 43;   // 11
    localparam int F_BLK   = 54;   // 3
    localparam int F_FB    = 57;   // 3
    localparam int F_ALG   = 60;   // 3
    localparam int F_HILAT = 63;   // 6  {blk[2:0], fnum[10:8]} waiting for the low byte
    // phase generator
    localparam int F_PH    = 69;   // 20
    localparam int F_PGCNT = 89;   // 3   phase cleared at the PG step where it equals 1
    // envelope generator
    localparam int F_ATT   = 92;   // 10
    localparam int F_EPH   = 102;  // 2   0 ATT 1 DEC 2 SUS 3 REL
    localparam int F_KEYED = 104;  // 1
    localparam int F_SEL   = 105;  // 1   selected bit (the engine, docs/02)
    localparam int F_INV   = 106;  // 1   SSG-EG inversion
    localparam int F_HOLD  = 107;  // 1   SSG-EG hold
    localparam int F_HIPRV = 108;  // 1   att >= 512 in the previous round
    localparam int F_KONP  = 109;  // 2   rounds until the key-on takes effect (0 = none)
    localparam int F_KOFFP = 111;  // 2   rounds until the key-off takes effect
    localparam int F_IDLE  = 113;  // 2   rounds of waiting without a step
    localparam int F_RCNT  = 115;  // 3   rounds until the SSG event (0 = none)
    localparam int F_RKIND = 118;  // 2   1 restart, 2 hold, 3 entry restart
    localparam int F_SIL   = 120;  // 1   silence in the next round
    localparam int F_ENTRY = 121;  // 1   entry check in the next round
    localparam int F_FNUM2 = 122;  // 11  copy of the special CH3 fnum (slots 2, 5, 8), taken at the turn
    localparam int F_BLK2  = 133;  // 3   copy of the special CH3 block
    localparam int F_AM    = 136;  // 1   LFO AM on the operator (bit 7 of $60..$6E; six-channel models only)
    localparam int W_A     = 122;
    // ---------------- word B ----------------
    localparam int F_MOD0  = 0;    // 14  output of the last round
    localparam int F_MOD1  = 14;   // 14  output of the round before
    localparam int F_MOD2  = 28;   // 14  output of two rounds before (six channels: S1 -> S3 in ALG 5, m33)
    localparam int W_B     = 42;
    // envelope phases
    localparam logic [1:0] PH_ATT = 2'd0, PH_DEC = 2'd1, PH_SUS = 2'd2, PH_REL = 2'd3;
    // pending SSG-EG events
    localparam logic [1:0] RK_NONE = 2'd0, RK_RST = 2'd1, RK_HOLD = 2'd2, RK_ENTRY = 2'd3;
    // save state: start of a field of width w that follows a field ending at prev_end (excluded); a field never
    // straddles two 32-bit pieces: if it does not fit in the current piece it starts at the next one
    function automatic int ss_at(input int prev_end, input int w);
        ss_at = ((prev_end % 32) + w > 32) ? ((prev_end / 32) + 1) * 32 : prev_end;
    endfunction
    // word A after reset: envelope at rest (att 1023, phase REL), everything else zero
    function automatic logic [W_WORD-1:0] init_word_a();
        init_word_a = '0;
        init_word_a[F_ATT +: 10] = 10'd1023;
        init_word_a[F_EPH +: 2]  = PH_REL;
        init_word_a[F_HIPRV]     = 1'b1;
    endfunction
endpackage
