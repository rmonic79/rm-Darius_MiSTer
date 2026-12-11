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

// rm_adpcma - ADPCM-A section of the OPNB/OPNA models (YM2610, YM2610B, YM2608, YMF288): six 4-bit voices at 18.5 kHz
// from an external ROM. Written from the behaviour measured at the pins of the YM2610 reference (docs/04-adpcm.md,
// probes a1-a33):
//  - one ROM access per voice every 432 cen (= 3 samples), each 12 cen wide (2 ticks); every byte is read twice, high
//    nibble first; byte address = {bank[23:20], address[19:0]} with start and end in units of 256 bytes (end
//    included); the sequencer advances in steps of 12 cen (pairs of FM ticks), 36 steps per round, with the count
//    cleared by reset: voice slots at steps v5 1, v4 6, v3 11, v2 16, v1 21, v0 26 (+ ST_OFS);
//  - decoder: table of 49 steps (identical to the one measured on an OKI ADPCM part), increment floor(S * (2n+1) / 8),
//    sign from bit 3, index jump -1 -1 -1 -1 +2 +5 +7 +9 clamped at 0 and 48, 12-bit accumulator that wraps; the
//    nibble is picked up (decoded, with the levels read at that moment) at the first sample strobe at least PICK_D
//    steps after its access (a21);
//  - levels: k = (63 - ATL) + (31 - ACL), acc' = (acc * m[k & 7]) >>> (9 + (k >> 3)), m = {512, 470, 431, 395, 362,
//    332, 305, 280}, muted with k > 63;
//  - group sum: every voice adds its contribution (with the L/R bits read at that moment, a29) 67 steps and 1 cen after
//    the access of the nibble; the total is latched at step 31 (after the last addition, v1 at 26, before that of v0 at
//    31 + 1 cen) and the sum restarts from zero. The interpolator (ONE per side) works at every sample in the last cen
//    before the strobe (tick 23, cen 5; the strobe runs free): if the current step is in [18, 30) it takes the total
//    and emits prev + step, with step = ((new - prev) * 43) >>> 7; at the two following samples prev + 2 step and new.
//    The value goes through a register latched at tick 4 of the strobe and reaches the output register at tick 1 of
//    the next strobe: output (x * 29) >>> 2 truncated to 16 bits (the wrap-around is the measured one). Reset clears
//    total, prev, new and step but not the chain: the two values already produced still come out, a strobe without a
//    production repeats the last one, then 0 (a30-a33). Reset acts on the section with a 10-cen delay (rst_d: a30/a31,
//    10-cen resets starting at 2 and at 138 cen from the strobe): until then voices, step counter and interpolator go
//    on; a slot that falls in the first 10 cen of the reset requests the access, which is carried out at the first
//    step boundary after the release at the (cleared) address of the voice, data unused (a30: 0000 at 12 cen from the
//    release); the access engine (roe_n) is stopped by reset at once;
//  - key-on (a25-a28): three service points per voice in turns of 72 cen (P, M, Q; v0 at 150/145/73 cen from the slot,
//    the others 12 cen more per voice). At Q the voice is active and its slot reads from the start address; the nibble
//    in flight is dropped (the voice counts 0 in that group) only if the key-on was already pending at M; the decoder
//    restarts (acc, index, high nibble) only if it was already pending at P, otherwise the slot's read is a dummy, the
//    key-on stays pending and completes at the Q of the next round. DUMP: at Q the voice stops and the nibble in flight
//    is dropped;
//  - end flag FLAG_D steps after the last access (the low nibble of the last byte does not sound), mask and clear from
//    bits 5-0 of $1C (part 0).
// Alignment constants (ST_OFS, PICK_D, FLAG_D, KON_D) at the top: fixed with the exact gate.
`default_nettype none
(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name AUTO_ROM_RECOGNITION OFF; -name AUTO_SHIFT_REGISTER_RECOGNITION OFF" *)
module rm_adpcma #(
    parameter int ST_OFS  = 10,    // offset of the slot steps from the counter cleared by reset (gate a1)
    parameter int PICK_D  = 23,    // minimum steps between the access and the strobe that picks up the nibble (a21: 23..34 on all voices)
    parameter int FLAG_D  = 13,    // steps between the last access and the end flag (a16: 157 cen, before the decode that drops it)
    parameter int KON_D   = 6,     // steps before the slot (plus one per voice) of the point Q where key-on and dump are taken (a26)
    parameter bit RHYTHM  = 0      // 1 = rhythm section of the 2608 (docs/05 §2.2, 5): registers in part 0 $10/$11/$18-$1D, start and
                                   // end of the six instruments from the rhy_* ports, no flags; engine, decoder and levels of the 2610
                                   // [ASSUMED: the OPNA manual does not describe them]
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        cen_i,        // internal cen of the core (the clock after the bus cen)
    input  logic [4:0]  tick,         // FM tick (0..23), 6 cen each
    input  logic [3:0]  cit,          // cen within the tick (0..5)
    // data writes (registered): part 1 = $00..$2D of the ADPCM-A; part 0 = $1C (flags)
    input  logic        wr_i,
    input  logic [7:0]  wr_addr,
    input  logic [7:0]  wr_data,
    input  logic        wr_part,
    // external ROM
    output logic [19:0] rom_addr,
    output logic [3:0]  rom_bank,
    output logic        rom_roe_n,
    input  logic [7:0]  rom_data,
    // contribution to the output (already scaled x29/4, 16 bits) and end flags (status 1, bits 5-0)
    output logic signed [15:0] out_l,
    output logic signed [15:0] out_r,
    output logic [5:0]  flags,
    // 2608 (RHYTHM): byte addresses of the first and of the last byte (included) of the six instruments in the rhythm ROM,
    // instrument v at [24*v +: 24] (BD, SD, TOP, HH, TOM, RIM); supplied by the integrator with the ROM (docs/03 §6, docs/05 §10)
    input  logic [143:0] rhy_start,
    input  logic [143:0] rhy_end,
    // save state (docs/06-save-state.md): 43 words of 32 bits, immediate write, two-stage registered read (2 clocks)
    input  logic [5:0]  ss_addr,
    input  logic [31:0] ss_wdata,
    input  logic        ss_we,
    output logic [31:0] ss_rdata
);
    function automatic logic ss_hit(input int n); ss_hit = ss_we && (ss_addr == 6'(n)); endfunction
    // ---------------------------------------------------------------- registers
    logic [5:0]  atl;
    logic [4:0]  acl [6];
    logic        pan_l [6], pan_r [6];
    logic [15:0] start_u [6], end_u [6];
    logic [5:0]  flag_mask;
    logic [5:0]  kon_req, dump_req;            // requests waiting for the point Q of the voice
    logic [5:0]  kill_q, early_q;              // key-on already pending at the points M and P (below)
    always_ff @(posedge clk) begin
        if (rst) begin
            atl <= '0; flag_mask <= '0; kon_req <= '0; dump_req <= '0;
            for (int v = 0; v < 6; v++) begin acl[v] <= '0; pan_l[v] <= 1'b0; pan_r[v] <= 1'b0; start_u[v] <= '0; end_u[v] <= '0; end
        end else begin
            // the requests are taken at the point Q of the voice (acc_take, below); the taking comes BEFORE the write in
            // the same clock, so that a write landing on the boundary waits for the next round (a14 series D, a26: at
            // 72 cen the reference takes the following slot, it does not lose the key-on). The key-on is consumed only
            // if it was already pending at the point P (early_q): otherwise it stays pending and completes at the Q of
            // the next round (a25-a28)
            for (int v = 0; v < 6; v++) if (acc_take[v]) begin if (early_q[v]) kon_req[v] <= 1'b0; dump_req[v] <= 1'b0; end
            if (!RHYTHM && wr_i && wr_part) begin
                case (wr_addr[5:3])
                    3'd0: begin
                        if (wr_addr[2:0] == 3'd0) begin
                            for (int v = 0; v < 6; v++) if (wr_data[v]) begin if (wr_data[7]) dump_req[v] <= 1'b1; else kon_req[v] <= 1'b1; end
                        end
                        if (wr_addr[2:0] == 3'd1) atl <= wr_data[5:0];
                    end
                    3'd1: if (wr_addr[2:0] < 3'd6) begin pan_l[wr_addr[2:0]] <= wr_data[7]; pan_r[wr_addr[2:0]] <= wr_data[6]; acl[wr_addr[2:0]] <= wr_data[4:0]; end
                    3'd2: if (wr_addr[2:0] < 3'd6) start_u[wr_addr[2:0]][7:0]  <= wr_data;
                    3'd3: if (wr_addr[2:0] < 3'd6) start_u[wr_addr[2:0]][15:8] <= wr_data;
                    3'd4: if (wr_addr[2:0] < 3'd6) end_u[wr_addr[2:0]][7:0]    <= wr_data;
                    3'd5: if (wr_addr[2:0] < 3'd6) end_u[wr_addr[2:0]][15:8]   <= wr_data;
                    default: ;
                endcase
            end
            if (!RHYTHM && wr_i && !wr_part && wr_addr == 8'h1C) flag_mask <= wr_data[5:0];
            // 2608 (docs/05 §2.2, 5.2, 5.3): $10 key-on (D7 = DM: dump) of the instruments D5-D0, $11 RTL on 6 bits, $18-$1D L (D7),
            // R (D6) and IL on 5 bits; same bit format as the 2610 (part 1 $00, $01, $08-$0D)
            if (RHYTHM && wr_i && !wr_part && wr_addr[7:4] == 4'h1) begin
                if (wr_addr[3:0] == 4'h0) for (int v = 0; v < 6; v++) if (wr_data[v]) begin if (wr_data[7]) dump_req[v] <= 1'b1; else kon_req[v] <= 1'b1; end
                if (wr_addr[3:0] == 4'h1) atl <= wr_data[5:0];
                if (wr_addr[3] && wr_addr[2:0] < 3'd6) begin pan_l[wr_addr[2:0]] <= wr_data[7]; pan_r[wr_addr[2:0]] <= wr_data[6]; acl[wr_addr[2:0]] <= wr_data[4:0]; end
            end
        end
        for (int v = 0; v < 6; v++) begin
            if (ss_hit(4*v))     begin start_u[v] <= ss_wdata[15:0]; end_u[v] <= ss_wdata[31:16]; end
            if (ss_hit(4*v + 1)) begin acl[v] <= ss_wdata[28:24]; pan_l[v] <= ss_wdata[29]; pan_r[v] <= ss_wdata[30]; end
        end
        if (ss_hit(24)) begin atl <= ss_wdata[5:0]; flag_mask <= ss_wdata[11:6]; kon_req <= ss_wdata[17:12]; dump_req <= ss_wdata[23:18]; end
    end

    // ---------------------------------------------------------------- delayed reset of the section (a30-a33)
    // The section sees the reset from the 10th cen (a30/a31: 10-cen resets starting at 2 and at 138 cen from the
    // strobe): rst_d rises after the 10th bus cen with rst high and stays high until the second cen with rst low.
    // Voices, sum and interpolator are cleared by rst_d; the access engine is stopped with rst and with rst_dn (the
    // value rst_d is about to take): the slot that falls in the reset requests the access and carries it out at the
    // first step after the release; the step counter is cleared at the release (a13/a15); the production of the
    // interpolator is blocked only while rst is high (a33: release at 143 cen from the strobe)
    // the count is on BUS cen (rst_q = rst at the previous clock, i.e. at the bus cen): a reset of 10 bus cen always
    // gives 10, whatever the clock in which rst rises (a6 (5) and a30 start in different clocks relative to the cen)
    logic [3:0] rst_cnt; logic rst_d, rst_dn, rst_q;
    always_ff @(posedge clk) rst_q <= rst;
    always_ff @(posedge clk) begin
        if (cen_i) begin rst_cnt <= rst_q ? ((rst_cnt == 4'd15) ? 4'd15 : rst_cnt + 4'd1) : 4'd0; rst_d <= (rst_cnt >= 4'd9); end
        if (ss_hit(25)) begin rst_cnt <= ss_wdata[21:18]; rst_d <= ss_wdata[22]; end
    end
    assign rst_dn = cen_i ? (rst_cnt >= 4'd9) : rst_d;

    // ---------------------------------------------------------------- steps: 12 cen, 36 per round, cleared by reset
    logic        step_i;                        // cen_i that starts a step (even tick, cit 0)
    logic        step_end;                      // last cen of a step (odd tick, cit 5)
    logic [5:0]  st, st_n;                      // st = current step; st_n = step that starts at this step_i
    assign step_i   = cen_i && (cit == 4'd0) && !tick[0];
    assign step_end = cen_i && (cit == 4'd5) &&  tick[0];
    assign st_n     = (st == 6'd35) ? 6'd0 : st + 6'd1;
    // the step boundary that coincides with the release of reset does NOT count (a15: with the release on a boundary the
    // reference has the slots 12 cen later): the clearing of the counter is registered by one clock
    // the counter runs during the reset too (the slot that falls in it requests the access) and is cleared at the release
    always_ff @(posedge clk)
        if (ss_hit(25)) st <= ss_wdata[17:12];
        else if (rst_q && !rst) st <= '0;
        else if (step_i) st <= st_n;
    function automatic logic [5:0] stw(input int s);
        int t; begin t = s; if (t < 0) t += 36; if (t < 0) t += 36; if (t < 0) t += 36; if (t >= 36) t -= 36; if (t >= 36) t -= 36; stw = 6'(t); end   // no divider (rmtest_2610: an lpm_divide of 96 ALUTs)
    endfunction
    // slots of the voices (step of the access)
    localparam int SLOT [6] = '{26, 21, 16, 11, 6, 1};     // v0, v1, v2, v3, v4, v5
    // service points of voice v, in turns of 6 steps (72 cen) per voice (a26, a28: v0 at 74/146/151 cen from the slot,
    // every following voice 12 cen earlier): Q = taking of the key-on/dump (kon_st), M = Q - 6 steps (kill_st: if the
    // key-on is already pending the nibble in flight is dropped), P = M - 5 cen (early_st, odd tick, cen 1: if the key-on
    // is already pending the decoder restarts at Q, otherwise the slot reads a dummy and the voice restarts next round)
    logic [5:0] slot_st [6], flag_st [6], kon_st [6], kill_st [6], early_st [6];
    always_comb for (int v = 0; v < 6; v++) begin
        slot_st[v]  = stw(SLOT[v] + ST_OFS);
        flag_st[v]  = stw(SLOT[v] + ST_OFS + FLAG_D);
        kon_st[v]   = stw(SLOT[v] + ST_OFS - KON_D - v);
        kill_st[v]  = stw(SLOT[v] + ST_OFS - KON_D - v - 6);
        early_st[v] = stw(SLOT[v] + ST_OFS - KON_D - v - 7);
    end
    always_ff @(posedge clk)
        if (ss_hit(24)) kill_q <= ss_wdata[29:24];
        else if (ss_hit(25)) early_q <= ss_wdata[5:0];
        else if (rst_d) begin kill_q <= '0; early_q <= '0; end
        else for (int v = 0; v < 6; v++) begin
            if (step_i && st_n == kill_st[v]) kill_q[v] <= kon_req[v];
            if (cen_i && tick[0] && cit == 4'd1 && st == early_st[v]) early_q[v] <= kon_req[v];
        end
    // group sum: voice v adds its contribution 67 steps and 1 cen after the access of the nibble (a29: 31 steps after the
    // following access, even tick, cen 1); the last addition of the group is that of v1 (step 26): the total is latched
    // at the step_i of step 31 (lat_hit), before the addition of v0 (31 + 1 cen), and the interpolator takes it at steps [18, 30)
    logic [5:0] add_st [6];
    always_comb for (int v = 0; v < 6; v++) add_st[v] = stw(SLOT[v] + ST_OFS + 31);

    // ---------------------------------------------------------------- state of the voices
    logic        active [6], hi [6];
    logic [23:0] addr [6];
    logic [3:0]  nib [6]; logic nib_v [6];                  // nibble read, waiting to be picked up
    logic        last [6];                                   // the nibble read is the last of the region
    logic signed [11:0] acc [6];
    logic [5:0]  idx [6];
    logic [5:0]  age [6];                                    // steps since the access of the pending nibble (saturating)
    // picked-up contributions waiting for the sum: two per voice, indexed by the parity of the access (sp toggles at
    // every access of the voice); at the sum the one due is that with parity ~sp (the access before the last)
    logic        sp [6];
    logic signed [13:0] accp [6][2]; logic val [6][2];
    logic [5:0]  acc_take, add_hit, kill_now;
    logic [2:0]  cur_v, nxt_v; logic cur_hit, nxt_hit;
    // voice of the current step (for the end of the access) and of the step that starts (for the start of the access)
    always_comb begin
        cur_v = 3'd7; cur_hit = 1'b0; nxt_v = 3'd7; nxt_hit = 1'b0;
        for (int v = 0; v < 6; v++) begin
            if (st   == slot_st[v]) begin cur_v = 3'(v); cur_hit = 1'b1; end
            if (st_n == slot_st[v]) begin nxt_v = 3'(v); nxt_hit = 1'b1; end
        end
    end
    // access: roe_n low from the clock after the step_i of the slot to the clock after the next step_i (12 cen), address = current byte
    // The access engine is stopped with rst_dn; the slot request that fell in the reset stays pending and is carried out
    // at the first step boundary after the release, at the (cleared) address of the voice, data unused (a30)
    logic acc_on, acc_frc; logic [23:0] acc_addr;
    // last byte of voice v at the address of the current access: 2610 last byte of the 256-byte unit of the end; 2608 the given end
    function automatic logic end_at(input logic [2:0] v);
        end_at = RHYTHM ? (acc_addr == rhy_end[24 * int'(v) +: 24]) : ((acc_addr[23:8] == end_u[v]) && (acc_addr[7:0] == 8'hFF));
    endfunction
    logic acc_req; logic [2:0] acc_req_v;
    always_ff @(posedge clk) begin
        if (rst || rst_dn) begin
            acc_on <= 1'b0; acc_frc <= 1'b0;
            if (step_i && nxt_hit && active[nxt_v]) begin acc_req <= 1'b1; acc_req_v <= nxt_v; end
        end
        else if (step_i && acc_req) begin acc_on <= 1'b1; acc_frc <= 1'b1; acc_addr <= addr[acc_req_v]; acc_req <= 1'b0; end
        else if (step_i && nxt_hit && active[nxt_v]) begin acc_on <= 1'b1; acc_frc <= 1'b0; acc_addr <= addr[nxt_v]; end
        else if (step_i) begin acc_on <= 1'b0; acc_frc <= 1'b0; end   // roe_n low for exactly 12 cen (a10): until the next step_i
        if (ss_hit(25)) begin acc_on <= ss_wdata[23]; acc_frc <= ss_wdata[24]; acc_req <= ss_wdata[25]; acc_req_v <= ss_wdata[28:26]; end
        if (ss_hit(26)) acc_addr <= ss_wdata[23:0];
    end
    assign rom_roe_n = ~acc_on;
    assign rom_addr  = acc_on ? acc_addr[19:0] : 20'd0;
    assign rom_bank  = acc_on ? acc_addr[23:20] : 4'd0;

    // ---------------------------------------------------------------- step table (49 entries, in logic)
    function automatic logic [10:0] step_tab(input logic [5:0] i);
        case (i)
            6'd0: step_tab = 11'd16;   6'd1: step_tab = 11'd17;   6'd2: step_tab = 11'd19;   6'd3: step_tab = 11'd21;
            6'd4: step_tab = 11'd23;   6'd5: step_tab = 11'd25;   6'd6: step_tab = 11'd28;   6'd7: step_tab = 11'd31;
            6'd8: step_tab = 11'd34;   6'd9: step_tab = 11'd37;   6'd10: step_tab = 11'd41;  6'd11: step_tab = 11'd45;
            6'd12: step_tab = 11'd50;  6'd13: step_tab = 11'd55;  6'd14: step_tab = 11'd60;  6'd15: step_tab = 11'd66;
            6'd16: step_tab = 11'd73;  6'd17: step_tab = 11'd80;  6'd18: step_tab = 11'd88;  6'd19: step_tab = 11'd97;
            6'd20: step_tab = 11'd107; 6'd21: step_tab = 11'd118; 6'd22: step_tab = 11'd130; 6'd23: step_tab = 11'd143;
            6'd24: step_tab = 11'd157; 6'd25: step_tab = 11'd173; 6'd26: step_tab = 11'd190; 6'd27: step_tab = 11'd209;
            6'd28: step_tab = 11'd230; 6'd29: step_tab = 11'd253; 6'd30: step_tab = 11'd279; 6'd31: step_tab = 11'd307;
            6'd32: step_tab = 11'd337; 6'd33: step_tab = 11'd371; 6'd34: step_tab = 11'd408; 6'd35: step_tab = 11'd449;
            6'd36: step_tab = 11'd494; 6'd37: step_tab = 11'd544; 6'd38: step_tab = 11'd598; 6'd39: step_tab = 11'd658;
            6'd40: step_tab = 11'd724; 6'd41: step_tab = 11'd796; 6'd42: step_tab = 11'd876; 6'd43: step_tab = 11'd963;
            6'd44: step_tab = 11'd1060; 6'd45: step_tab = 11'd1166; 6'd46: step_tab = 11'd1282; 6'd47: step_tab = 11'd1411;
            default: step_tab = 11'd1552;
        endcase
    endfunction
    function automatic logic [5:0] idx_next(input logic [5:0] i, input logic [2:0] mag);
        int t; begin
            case (mag) 3'd4: t = int'(i) + 2; 3'd5: t = int'(i) + 5; 3'd6: t = int'(i) + 7; 3'd7: t = int'(i) + 9; default: t = int'(i) - 1; endcase
            if (t < 0) t = 0; if (t > 48) t = 48; idx_next = 6'(t);
        end
    endfunction
    function automatic logic [9:0] lev_m(input logic [2:0] k);
        case (k) 3'd0: lev_m = 10'd512; 3'd1: lev_m = 10'd470; 3'd2: lev_m = 10'd431; 3'd3: lev_m = 10'd395;
                 3'd4: lev_m = 10'd362; 3'd5: lev_m = 10'd332; 3'd6: lev_m = 10'd305; default: lev_m = 10'd280; endcase
    endfunction

    // pick-up at the strobe (tick 0): voice v is served at cen v of tick 0 (one per cen), if its nibble is at least
    // PICK_D steps old; the level is read at that moment (a7, a21). If in the same cen voice 0 is dropped at Q (kill_now)
    // the drop wins (a25, phase with the strobe on the step of Q); the other voices already see nib_v cleared
    logic [2:0] dec_v; logic dec_hit;
    always_comb begin
        for (int v = 0; v < 6; v++) begin
            acc_take[v] = step_i && (st_n == kon_st[v]);
            add_hit[v]  = cen_i && !tick[0] && (cit == 4'd1) && (st == add_st[v]);
            kill_now[v] = acc_take[v] && ((kon_req[v] && kill_q[v]) || (!kon_req[v] && dump_req[v]));
        end
        dec_v = cit[2:0];
        dec_hit = cen_i && (tick == 5'd0) && (cit < 4'd6) && nib_v[dec_v] && (age[dec_v] >= 6'(PICK_D)) && !kill_now[dec_v];
    end
    // Decoder in three stages registered at every clock (the voice cit and its fields change only at the cen: at the cen
    // of the pick-up the result is that of the current fields). In one clock the chain table -> x(2n+1) -> sum -> x level
    // -> shift measured 19.3 ns (rmtest_2610 fbe03efd: setup -9.1 ns at 96 MHz).
    logic [10:0] d_step; (* multstyle = "logic" *) logic [14:0] d_mul; logic [11:0] d_delta; logic signed [12:0] d_acc; logic signed [11:0] d_accw;
    logic [6:0]  d_k; logic signed [21:0] d_att; logic signed [13:0] d_accp;
    logic [3:0]  p1_nib; logic signed [11:0] p1_acc; (* romstyle = "logic" *) logic [10:0] p1_step; logic [6:0] p1_k;   // stage 1; p1_step: step table (49 x 11), in logic by the module attribute AUTO_ROM_RECOGNITION OFF
    logic signed [11:0] p2_accw; logic [6:0] p2_k; logic [9:0] p2_lev;                                  // stage 2
    always_ff @(posedge clk) begin
        p1_nib <= nib[dec_v]; p1_acc <= acc[dec_v]; p1_step <= step_tab(idx[dec_v]); p1_k <= 7'(6'd63 - atl) + 7'(5'd31 - acl[dec_v]);
        p2_accw <= d_acc[11:0]; p2_k <= p1_k; p2_lev <= lev_m(p1_k[2:0]);
        d_accw <= p2_accw;                                                      // aligned with d_accp (stage 3)
        d_accp <= (p2_k > 7'd63) ? 14'sd0 : 14'(d_att >>> (5'd9 + 5'(p2_k[6:3])));
    end
    always_comb begin
        d_mul   = p1_step * {2'b0, p1_nib[2:0], 1'b1};                     // S * (2n + 1)
        d_delta = d_mul[14:3];
        d_acc   = p1_nib[3] ? (13'(p1_acc) - 13'(d_delta)) : (13'(p1_acc) + 13'(d_delta));
        d_k     = p1_k;
        d_att   = $signed(p2_accw) * $signed({1'b0, p2_lev});
    end
    // group sum per side (L/R bits read at the addition, a29)
    logic signed [16:0] grp_l, grp_r, tot_l, tot_r;
    logic lat_hit; assign lat_hit = step_i && (st_n == add_st[0]);
    always_ff @(posedge clk) begin
        if (rst_d) begin
            for (int v = 0; v < 6; v++) begin active[v] <= 1'b0; hi[v] <= 1'b1; addr[v] <= '0; nib[v] <= '0; nib_v[v] <= 1'b0; last[v] <= 1'b0; acc[v] <= '0; idx[v] <= '0; age[v] <= '0; sp[v] <= 1'b0; for (int t = 0; t < 2; t++) begin accp[v][t] <= '0; val[v][t] <= 1'b0; end end
            flags <= '0; grp_l <= '0; grp_r <= '0; tot_l <= '0; tot_r <= '0;
        end else begin
            // age of the pending nibbles
            for (int v = 0; v < 6; v++) if (step_i && age[v] != 6'd63) age[v] <= age[v] + 6'd1;
            // point Q (a12/a14/a26). Key-on: the voice is active and its slot reads the start address anyway; the nibble
            // in flight (parity sp: the last access) is dropped only if the request was pending at M (a28); the decoder
            // restarts (acc, index, high nibble) only if it was pending at P: otherwise the slot's read is a dummy, the
            // request stays and everything completes at the following Q (a25-a27). Dump: the voice stops and the nibble
            // in flight is dropped (a5, a6)
            for (int v = 0; v < 6; v++) if (acc_take[v]) begin
                if (kon_req[v]) begin
                    active[v] <= 1'b1; addr[v] <= RHYTHM ? rhy_start[24 * v +: 24] : {start_u[v], 8'h00};
                    if (kill_q[v])  begin val[v][sp[v]] <= 1'b0; nib_v[v] <= 1'b0; end
                    if (early_q[v]) begin acc[v] <= '0; idx[v] <= '0; hi[v] <= 1'b1; last[v] <= 1'b0; end
                end else if (dump_req[v]) begin
                    val[v][sp[v]] <= 1'b0; nib_v[v] <= 1'b0; acc[v] <= '0; idx[v] <= '0; last[v] <= 1'b0; active[v] <= 1'b0;
                end
            end
            // end of the access: pending nibble, address advance, end of the region
            if (step_end && acc_on && !acc_frc) begin
                nib[cur_v]   <= hi[cur_v] ? rom_data[7:4] : rom_data[3:0];
                nib_v[cur_v] <= 1'b1; age[cur_v] <= '0; sp[cur_v] <= ~sp[cur_v];
                // end of the region: last byte (xxFF) of the end unit, low nibble included (a1, a5)
                last[cur_v]  <= !hi[cur_v] && end_at(cur_v);
                if (hi[cur_v]) hi[cur_v] <= 1'b0;
                else begin hi[cur_v] <= 1'b1; addr[cur_v] <= acc_addr + 24'd1; if (end_at(cur_v)) active[cur_v] <= 1'b0; end
            end
            // pick-up at the strobe: decode with the level of now, contribution into the box of the access parity; the
            // low nibble of the last byte does NOT sound (a2: tail)
            if (dec_hit) begin
                nib_v[dec_v] <= 1'b0;
                if (last[dec_v]) begin acc[dec_v] <= '0; idx[dec_v] <= '0; last[dec_v] <= 1'b0; end
                else begin acc[dec_v] <= d_accw; idx[dec_v] <= idx_next(idx[dec_v], nib[dec_v][2:0]); accp[dec_v][sp[dec_v]] <= d_accp; val[dec_v][sp[dec_v]] <= 1'b1; end
            end
            // addition to the group: the contribution due (parity ~sp), if any; one voice per cen, never in the same cen as the pick-up of the same box
            for (int v = 0; v < 6; v++) if (add_hit[v] && val[v][~sp[v]]) begin
                val[v][~sp[v]] <= 1'b0;
                if (pan_l[v]) grp_l <= grp_l + 17'(accp[v][~sp[v]]);
                if (pan_r[v]) grp_r <= grp_r + 17'(accp[v][~sp[v]]);
            end
            // total of the group latched at step 31, before the addition of v0; the sum restarts from zero
            if (lat_hit) begin tot_l <= grp_l; tot_r <= grp_r; grp_l <= '0; grp_r <= '0; end
            // end flag: FLAG_D steps after the last access (the final nibble is still pending: last[v] says so)
            for (int v = 0; v < 6; v++) begin
                if (step_i && st_n == flag_st[v] && last[v] && nib_v[v]) begin if (!flag_mask[v]) flags[v] <= 1'b1; end
                if (!RHYTHM && wr_i && !wr_part && wr_addr == 8'h1C && wr_data[v]) flags[v] <= 1'b0;
            end
        end
        // save state: immediate write, with priority (the chip is stopped)
        for (int v = 0; v < 6; v++) begin
            if (ss_hit(4*v + 1)) begin addr[v] <= ss_wdata[23:0]; active[v] <= ss_wdata[31]; end
            if (ss_hit(4*v + 2)) begin acc[v] <= $signed(ss_wdata[11:0]); idx[v] <= ss_wdata[17:12]; age[v] <= ss_wdata[23:18]; nib[v] <= ss_wdata[27:24];
                                       nib_v[v] <= ss_wdata[28]; last[v] <= ss_wdata[29]; hi[v] <= ss_wdata[30]; sp[v] <= ss_wdata[31]; end
            if (ss_hit(4*v + 3)) begin accp[v][0] <= $signed(ss_wdata[13:0]); val[v][0] <= ss_wdata[14]; accp[v][1] <= $signed(ss_wdata[29:16]); val[v][1] <= ss_wdata[30]; end
        end
        if (ss_hit(25)) flags <= ss_wdata[11:6];
        if (ss_hit(27)) grp_l <= $signed(ss_wdata[16:0]);
        if (ss_hit(28)) grp_r <= $signed(ss_wdata[16:0]);
        if (ss_hit(29)) tot_l <= $signed(ss_wdata[16:0]);
        if (ss_hit(30)) tot_r <= $signed(ss_wdata[16:0]);
    end

    // ---------------------------------------------------------------- interpolator (one per side)
    // At every sample, in the last cen before the strobe (t_hit: tick 23, cen 5; the strobe runs free and is not cleared
    // by reset; a33: the release boundary is at 143 cen from the strobe) it produces a value y: if the current step is
    // in [18, 30) (from the slot of v0) it takes the total (new, latched at step 31 of the previous round) and emits
    // prev + step, step = ((new - prev) * 43) >>> 7, prev = previous target; at the two following samples prev + 2 step
    // and new. The value goes through a register latched at tick 4 of the strobe and reaches the output register at
    // tick 1 of the next strobe (a11: the output changes 6 cen after the strobe; a24/a25: 139.5..150.5 steps from the
    // access depending on the phase of the strobe; a30-a32: two values still come out after a reset, then the hold).
    // During the reset it does not produce; the reset clears prev, new and step (the first value produced afterwards is
    // 0) but not y and the chain: the values already produced come out, a strobe without a production repeats the last
    // one (a30-a32). Registers without reset: explicit power-up values.
    logic t_hit, t_win, cap_i, out_i;
    assign t_hit = cen_i && (cit == 4'd5) && (tick == 5'd23);
    assign t_win = (stw(int'(st) - (SLOT[0] + ST_OFS + 18)) < 6'd12);
    assign cap_i = cen_i && (cit == 4'd0) && (tick == 5'd4);
    assign out_i = cen_i && (cit == 4'd0) && (tick == 5'd1);
    logic [1:0] ip;
    logic signed [16:0] prev_l, prev_r, tgt_l, tgt_r, stp_l, stp_r;
    logic signed [16:0] y_l = '0, y_r = '0, d1_l = '0, d1_r = '0, cur_l = '0, cur_r = '0;
    // step of the new target: ((new - prev) * 43) >>> 7, by a constant in logic, REGISTERED at every clock: tot and tgt
    // change only in the clock after a cen and are consumed at a cen (t_hit), i.e. at least 2 clocks later; in one clock
    // the chain difference -> x43 -> sum measured 11.2 ns (rmtest_2610 f1516b5d: setup -0.97 ns at 96 MHz)
    (* multstyle = "logic" *) logic signed [16:0] nst_lc, nst_rc;
    logic signed [16:0] nst_l, nst_r;
    assign nst_lc = 17'((23'(tot_l - tgt_l) * 23'sd43) >>> 7);
    assign nst_rc = 17'((23'(tot_r - tgt_r) * 23'sd43) >>> 7);
    always_ff @(posedge clk) begin nst_l <= nst_lc; nst_r <= nst_rc; end
    always_ff @(posedge clk) begin
        if (rst_d) begin ip <= 2'd2; prev_l <= '0; prev_r <= '0; tgt_l <= '0; tgt_r <= '0; stp_l <= '0; stp_r <= '0; end
        else if (t_hit && !(rst && rst_d)) begin
            if (t_win) begin
                tgt_l <= tot_l; tgt_r <= tot_r; prev_l <= tgt_l; prev_r <= tgt_r; stp_l <= nst_l; stp_r <= nst_r;
                y_l <= tgt_l + nst_l; y_r <= tgt_r + nst_r; ip <= 2'd1;
            end else if (ip == 2'd1) begin y_l <= prev_l + (stp_l <<< 1); y_r <= prev_r + (stp_r <<< 1); ip <= 2'd2; end
            else begin y_l <= tgt_l; y_r <= tgt_r; end
        end
        if (cap_i) begin d1_l <= y_l; d1_r <= y_r; end
        if (out_i) begin cur_l <= d1_l; cur_r <= d1_r; end
        if (ss_hit(25)) ip <= ss_wdata[30:29];
        if (ss_hit(31)) prev_l <= $signed(ss_wdata[16:0]);   if (ss_hit(32)) prev_r <= $signed(ss_wdata[16:0]);
        if (ss_hit(33)) tgt_l  <= $signed(ss_wdata[16:0]);   if (ss_hit(34)) tgt_r  <= $signed(ss_wdata[16:0]);
        if (ss_hit(35)) stp_l  <= $signed(ss_wdata[16:0]);   if (ss_hit(36)) stp_r  <= $signed(ss_wdata[16:0]);
        if (ss_hit(37)) y_l    <= $signed(ss_wdata[16:0]);   if (ss_hit(38)) y_r    <= $signed(ss_wdata[16:0]);
        if (ss_hit(39)) d1_l   <= $signed(ss_wdata[16:0]);   if (ss_hit(40)) d1_r   <= $signed(ss_wdata[16:0]);
        if (ss_hit(41)) cur_l  <= $signed(ss_wdata[16:0]);   if (ss_hit(42)) cur_r  <= $signed(ss_wdata[16:0]);
    end
    (* multstyle = "logic" *) logic signed [21:0] o29l, o29r;   // by a constant: in logic, not in the DSPs
    assign o29l = cur_l * 22'sd29; assign o29r = cur_r * 22'sd29;
    assign out_l = o29l[17:2]; assign out_r = o29r[17:2];

    // ---------------------------------------------------------------- save state: words (docs/06-save-state.md) and two-stage read
    // The registers that run at every clock from the saved fields (rst_q, nst, the three stages of the decoder) are not
    // saved: with the chip stopped they rebuild themselves within 3 clocks.
    logic [31:0] ss_w [64];
    always_comb begin
        for (int n = 0; n < 64; n++) ss_w[n] = '0;
        for (int v = 0; v < 6; v++) begin
            ss_w[4*v]     = {end_u[v], start_u[v]};
            ss_w[4*v + 1] = {active[v], pan_r[v], pan_l[v], acl[v], addr[v]};
            ss_w[4*v + 2] = {sp[v], hi[v], last[v], nib_v[v], nib[v], age[v], idx[v], acc[v]};
            ss_w[4*v + 3] = {1'b0, val[v][1], accp[v][1], 1'b0, val[v][0], accp[v][0]};
        end
        ss_w[24] = {2'b0, kill_q, dump_req, kon_req, flag_mask, atl};
        ss_w[25] = {1'b0, ip, acc_req_v, acc_req, acc_frc, acc_on, rst_d, rst_cnt, st, flags, early_q};
        ss_w[26] = {8'b0, acc_addr};
        ss_w[27] = {15'b0, grp_l};  ss_w[28] = {15'b0, grp_r};  ss_w[29] = {15'b0, tot_l};  ss_w[30] = {15'b0, tot_r};
        ss_w[31] = {15'b0, prev_l}; ss_w[32] = {15'b0, prev_r}; ss_w[33] = {15'b0, tgt_l};  ss_w[34] = {15'b0, tgt_r};
        ss_w[35] = {15'b0, stp_l};  ss_w[36] = {15'b0, stp_r};  ss_w[37] = {15'b0, y_l};    ss_w[38] = {15'b0, y_r};
        ss_w[39] = {15'b0, d1_l};   ss_w[40] = {15'b0, d1_r};   ss_w[41] = {15'b0, cur_l};  ss_w[42] = {15'b0, cur_r};
    end
    logic [31:0] ss_r1 [8]; logic [2:0] ss_g_q;
    always_ff @(posedge clk) begin
        for (int g = 0; g < 8; g++) ss_r1[g] <= ss_w[8*g + int'(ss_addr[2:0])];
        ss_g_q   <= ss_addr[5:3];
        ss_rdata <= ss_r1[ss_g_q];
    end
endmodule
`default_nettype wire
