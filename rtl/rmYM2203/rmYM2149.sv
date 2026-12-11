// This file is part of rmYamahaSSG_PSG, a Yamaha YM2149 / AY-3-8910 sound generator in SystemVerilog.
// Copyright (c) 2026 Umberto Parisi (rmonic79)
//
// rmYamahaSSG_PSG is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
// License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
// later version. It is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details: LICENSE in the root of the repository, or <https://www.gnu.org/licenses/>.
//
// A commercial license, for use without the obligations of the GPL (for example in closed-source products), is
// available from the author, who can also be contacted for other licensing needs.

// rmYM2149 - the SSG (Yamaha YM2149, AY-3-8910 compatible), written from the YM2149 datasheet (docs/00-sources.md)
// and from behaviour measured at the pins of a reference used as a black box (docs/01-behaviour.md).
// Clean room: no third-party source read. One clock; everything advances on `clk_en`.
//
// Measured structure (n = clock enables since the release of reset; unit U = 8 = standalone with sel = 1):
//   - tone X: up-counter c; at the tick (A: n = 4 mod 8, B: 5, C: 6): c' = c + 1; if c' >= TP_l then c = 0 and the
//     output flip-flop becomes ~ff if TP_l != 0, 0 if TP_l = 0 (period 0 = silent). TP_l is the period taken from the
//     register at the sample edge (n = 0 mod 8; with sel = 0 n = 0 mod 16, measured with the fuzz): a write counts from
//     the tick after that edge, even when it lands on that very edge.
//   - noise: the same kind of counter, with NP taken at the sample edge (n = 0 mod 8, a write on that edge is seen) and
//     handed to the counter at the next tick (n = 4), in use from the tick after that; on every match the flip-flop
//     becomes ~ff (0 if NP_l = 0); on the rising edge of the flip-flop the LFSR (17 bits, x^17 + x^14 + 1, reset state 1
//     in the top bit) shifts; the noise bit is the complement of the LFSR's oldest bit, registered at the tick AFTER
//     the shift (value 1 at reset). Hence one shift every 2*NP ticks, i.e. every 16*NP enables. NP = 0: counter and
//     flip-flop at zero.
//   - envelope: fine tick at n = 1 mod 4; period counter EP with a flip-flop, one step at the tick after the rising
//     edge of the flip-flop (see below).
//   - outputs: the channel level (D/A step, 5 bits) is taken at n = 0/1/2 mod 4 (A/B/C), the channel output (mixer: the
//     step or 0 on `lvl_*`; the voltage from the table on `a/b/c`) at the edge after (1/2/3), sound = a + b + c
//     registered at n = 0 mod 4; sample at n = 0 mod 8. Steps and table come from the datasheet (Fig. 1, docs/00 §12),
//     not from the reference.
// With U = 4 (inside rmYM2203 with the /2 and /3 prescalers) and U = 16 (sel = 0) the same phases, scaled.
(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA" *)
module rmYM2149 #(parameter bit STANDALONE = 1) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        clk_en,      // SSG clock enable (one per step of the dividers)
    input  logic        bus_en,      // bus clock enable: capture of the register writes (used if !STANDALONE)
    input  logic        reg_en,      // SSG clock enable at the bus clock: application of the writes (used if !STANDALONE)
    input  logic        pend_en,     // (!STANDALONE only) clock (cen_i) at which the pending write is re-applied to the current address
    input  logic        pend_clr,    // (!STANDALONE only) with pend_en: last clock of application of the pending write
    input  logic        pend_ok,     // (!STANDALONE only) the current address is in the SSG page: re-application allowed
    input  logic        pend_addr_v, // (!STANDALONE only) address write in progress on the bus (SSG page): see-through on the live address
    input  logic [3:0]  pend_addr,   // (!STANDALONE only) the live address
    input  logic        pend_keep,   // (!STANDALONE only) bus write in progress (address or data, any page): the window does not close in this cen
    input  logic        pend_ld,     // (!STANDALONE only) at the bus cen: data write outside the SSG page; with the window open it becomes the pending data
    input  logic [3:0]  addr,
    input  logic        cs_n,
    input  logic        wr_n,
    input  logic [7:0]  din,
    input  logic        sel,         // 1: U = 8, 0: U = 16 (STANDALONE only); inside the YM2203 `unit` applies
    input  logic [1:0]  unit,        // 0: U = 4, 1: U = 8, 2: U = 16 (used if !STANDALONE)
    output logic [7:0]  dout,
    output logic [11:0] sound,       // a + b + c (DAC_W + 2 bits)
    output logic [9:0]  a, b, c,     // output voltage per channel: table of the 32 steps (DAC_W bits, PROVISIONAL, docs/00 §12)
    output logic [4:0]  lvl_a, lvl_b, lvl_c,   // D/A step per channel, exact (0..31; 0 = mixer low; fixed L -> 2L + 1)
    output logic        sample,
    input  logic [7:0]  ioa_in,
    output logic [7:0]  ioa_out,
    output logic        ioa_oe,
    input  logic [7:0]  iob_in,
    output logic [7:0]  iob_out,
    output logic        iob_oe,
    // save state: read/write of the internal state in 32-bit words (address 0..14; registered read)
    input  logic [3:0]  ss_addr,
    input  logic [31:0] ss_wdata,
    input  logic        ss_we,
    output logic [31:0] ss_rdata
);
    // ------------------------------------------------------------------ registers
    logic [11:0] tp_a, tp_b, tp_c;
    logic [4:0]  np;
    logic [7:0]  r7;
    logic [4:0]  amp_a, amp_b, amp_c;
    logic [15:0] ep;
    logic [3:0]  shape;
    logic [7:0]  r14, r15;
    logic        wr_stb, wr_prev;
    logic        bus_en_i, reg_en_i;
    assign bus_en_i = STANDALONE ? clk_en : bus_en;
    assign reg_en_i = STANDALONE ? clk_en : reg_en;
    assign wr_stb = bus_en_i & ~cs_n & ~wr_n;
    // inside rmYM2203 (measured, probes io2/io3/io4): a data write is applied at the bus cen to the addressed register
    // and stays pending: at every pend_en clock it is re-applied to the register addressed at that moment (an address
    // written in the same cen counts), up to and including the pend_clr clock (start of the FM tick)
    logic        pend_arm, pend_v; logic [7:0] pend_d;
    logic        pend_en_i, pend_clr_i, pend_ok_i;
    assign pend_en_i  = STANDALONE ? 1'b0 : pend_en;
    assign pend_clr_i = STANDALONE ? 1'b0 : pend_clr;
    assign pend_ok_i  = STANDALONE ? 1'b0 : pend_ok;
    logic        pend_addr_v_i; logic [3:0] pa_e; logic pok_e;
    assign pend_addr_v_i = STANDALONE ? 1'b0 : pend_addr_v;
    assign pa_e  = pend_addr_v_i ? pend_addr : addr;
    assign pok_e = pend_addr_v_i ? 1'b1 : pend_ok_i;
    logic        do_wr; logic [3:0] wa; logic [7:0] wd;
    always_comb begin
        do_wr = 1'b0; wa = addr; wd = din;
        if (reg_en_i && wr_stb) do_wr = 1'b1;
        else if (pend_en_i && pend_v && pend_ok_i) begin do_wr = 1'b1; wd = pend_d; end
    end
    // measured (probe r13x): the window does not close in a cen that carries a bus write (an address, or data for
    // another page); data written outside the SSG page while the window is open becomes the pending data
    logic        pend_keep_i, pend_ld_i, pend_v_nx;
    assign pend_keep_i = STANDALONE ? 1'b0 : pend_keep;
    assign pend_ld_i   = STANDALONE ? 1'b0 : pend_ld;
    assign pend_v_nx   = pend_arm ? 1'b1 : ((pend_clr_i && !pend_keep_i) ? 1'b0 : pend_v);   // state after the pend_en clock
    always_ff @(posedge clk)
        if (!rst_n) begin pend_arm <= 1'b0; pend_v <= 1'b0; end
        else if (ss_we && ss_addr == 4'd12) begin pend_d <= ss_wdata[23:16]; pend_arm <= ss_wdata[24]; pend_v <= ss_wdata[25]; end
        else begin
            if (wr_stb && reg_en_i) begin pend_arm <= 1'b1; pend_d <= din; end
            else begin
                if (pend_en_i) pend_arm <= 1'b0;
                if (pend_ld_i && pend_v) pend_d <= din;
            end
            if (pend_en_i) pend_v <= pend_v_nx;
        end
    logic        env_restart;        // pending restart request (taken at the fine tick)
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            tp_a <= '0; tp_b <= '0; tp_c <= '0; np <= '0; r7 <= '0; amp_a <= '0; amp_b <= '0; amp_c <= '0;
            ep <= '0; shape <= '0; r14 <= '0; r15 <= '0;
        end else if (ss_we) begin
            unique case (ss_addr)
                4'd0: begin tp_a <= ss_wdata[11:0]; tp_b <= ss_wdata[27:16]; end
                4'd1: begin tp_c <= ss_wdata[11:0]; np <= ss_wdata[20:16]; r7 <= ss_wdata[31:24]; end
                4'd2: begin amp_a <= ss_wdata[4:0]; amp_b <= ss_wdata[12:8]; amp_c <= ss_wdata[20:16]; shape <= ss_wdata[27:24]; end
                4'd3: begin ep <= ss_wdata[15:0]; r14 <= ss_wdata[23:16]; r15 <= ss_wdata[31:24]; end
                default: ;
            endcase
        end else if (do_wr) begin
            unique case (wa)
                4'd0:  tp_a[7:0]  <= wd;
                4'd1:  tp_a[11:8] <= wd[3:0];
                4'd2:  tp_b[7:0]  <= wd;
                4'd3:  tp_b[11:8] <= wd[3:0];
                4'd4:  tp_c[7:0]  <= wd;
                4'd5:  tp_c[11:8] <= wd[3:0];
                4'd6:  np         <= wd[4:0];
                4'd7:  r7         <= wd;
                4'd8:  amp_a      <= wd[4:0];
                4'd9:  amp_b      <= wd[4:0];
                4'd10: amp_c      <= wd[4:0];
                4'd11: ep[7:0]    <= wd;
                4'd12: ep[15:8]   <= wd;
                4'd13: shape      <= wd[3:0];
                4'd14: r14        <= wd;
                4'd15: r15        <= wd;
            endcase
        end
    end
    // I/O ports and "effective" values (see-through during the write cycle, measured on the ports and on the
    // amplitude: a level taken on the same edge as the write sees the written value)
    logic        wr_now;
    assign wr_now = ~cs_n & ~wr_n;
    logic [11:0] tp_a_e, tp_b_e, tp_c_e;
    logic [4:0]  np_e;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [7:0]  r7_e, r14_e, r15_e;     // r7_e: only the direction bits are read here (the mixer reads r7_p)
    /* verilator lint_on UNUSEDSIGNAL */
    // write in progress: data and address from the bus; otherwise the pending data on the addressed register
    // (the live address if an address write is in progress)
    logic [7:0]  ef_d;
    logic [3:0]  ef_a;
    logic        ef_v;
    assign ef_d = wr_now ? din  : pend_d;
    assign ef_a = wr_now ? addr : pa_e;
    assign ef_v = wr_now | (pend_v & pok_e);
    always_comb begin
        tp_a_e = tp_a; tp_b_e = tp_b; tp_c_e = tp_c; np_e = np; r7_e = r7; r14_e = r14; r15_e = r15;
        if (ef_v) unique case (ef_a)
            4'd0:  tp_a_e[7:0] = ef_d;   4'd1:  tp_a_e[11:8] = ef_d[3:0];
            4'd2:  tp_b_e[7:0] = ef_d;   4'd3:  tp_b_e[11:8] = ef_d[3:0];
            4'd4:  tp_c_e[7:0] = ef_d;   4'd5:  tp_c_e[11:8] = ef_d[3:0];
            4'd6:  np_e = ef_d[4:0];     4'd7:  r7_e = ef_d;
            4'd14: r14_e = ef_d;         4'd15: r15_e = ef_d;
            default: ;
        endcase
    end
    // inside the YM2203 (probe r13x): the pending data is already seen at the SSG clock by the amplitudes, the envelope
    // period, the shape and the mixer too (only the pending data: the real write is in the register since the bus cen)
    logic [4:0]  amp_a_p, amp_b_p, amp_c_p;
    logic [15:0] ep_p;
    logic [3:0]  shape_pp;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [7:0]  r7_p;                   // r7_p: only the mixer bits are read here (the ports read r7_e)
    /* verilator lint_on UNUSEDSIGNAL */
    always_comb begin
        amp_a_p = amp_a; amp_b_p = amp_b; amp_c_p = amp_c; ep_p = ep; shape_pp = shape; r7_p = r7;
        if (pend_v && pok_e) unique case (pa_e)
            4'd7:  r7_p = pend_d;
            4'd8:  amp_a_p = pend_d[4:0];
            4'd9:  amp_b_p = pend_d[4:0];
            4'd10: amp_c_p = pend_d[4:0];
            4'd11: ep_p[7:0] = pend_d;
            4'd12: ep_p[15:8] = pend_d;
            4'd13: shape_pp = pend_d[3:0];
            default: ;
        endcase
    end
    assign ioa_out = r14_e; assign iob_out = r15_e;
    assign ioa_oe = r7_e[6]; assign iob_oe = r7_e[7];
    // read-back (combinational): a port set to input returns the pin
    always_comb unique case (addr)
        4'd0:  dout = tp_a[7:0];
        4'd1:  dout = {4'b0, tp_a[11:8]};
        4'd2:  dout = tp_b[7:0];
        4'd3:  dout = {4'b0, tp_b[11:8]};
        4'd4:  dout = tp_c[7:0];
        4'd5:  dout = {4'b0, tp_c[11:8]};
        4'd6:  dout = {3'b0, np};
        4'd7:  dout = r7;
        4'd8:  dout = {3'b0, amp_a};
        4'd9:  dout = {3'b0, amp_b};
        4'd10: dout = {3'b0, amp_c};
        4'd11: dout = ep[7:0];
        4'd12: dout = ep[15:8];
        4'd13: dout = {4'b0, shape};
        4'd14: dout = r7[6] ? r14 : ioa_in;
        default: dout = r7[7] ? r15 : iob_in;
    endcase

    // ------------------------------------------------------------------ phases
    // k = clock enables since the release of reset. Measured: with sel = 0 (U = 16) the output stage (levels,
    // mixer, sound) keeps the phases of U = 8; the tone/noise ticks run one 8-cen frame in two and the fine tick one
    // 4-cen frame in two. The enable of a frame is decided at its start (n = 0 mod 8 for tone/noise, n = 0 mod 4 for
    // the envelope) with the value of sel at that moment and holds for the whole frame (measured with the fuzz on
    // changes of sel while running); the sample follows sel immediately.
    // U = 4 (inside rmYM2203 with the /2 and /3 prescalers): a tick every 4 enables, calibrated on the YM2203 bench.
    logic [1:0] u;
    assign u = STANDALONE ? (sel ? 2'd1 : 2'd2) : unit;
    logic [4:0] k;
    always_ff @(posedge clk)
        if (!rst_n) k <= '0;
        else if (ss_we && ss_addr == 4'd10) k <= ss_wdata[30:26];
        else if (clk_en) k <= k + 5'd1;
    logic fen_t, fen_e;                                // enable of the current frame (tone/noise, envelope)
    always_ff @(posedge clk)
        if (!rst_n) begin fen_t <= 1'b1; fen_e <= 1'b1; end
        else if (ss_we && ss_addr == 4'd10) begin fen_t <= ss_wdata[0]; fen_e <= ss_wdata[1]; end
        else if (clk_en) begin
            if (k[2:0] == 3'd0) fen_t <= (u == 2'd2) ? ~k[3] : 1'b1;
            if (k[1:0] == 2'd0) fen_e <= (u == 2'd2) ? ~k[2] : 1'b1;
        end
    logic tk_ta, tk_tb, tk_tc, tk_env, lt_ta, lt_tb, lt_tc, lt_n, ld_a, ld_b, ld_c, ld_d, smp, snd_edge;
    always_comb begin
        unique case (u)
            2'd0: begin   // U = 4 (inside rmYM2203): tone tick every 4 enables, fine tick every 2,
                          // output stage with the phases of U = 8; calibrated on the YM2203 bench
                tk_ta = (k[1:0] == 2'd0); tk_tb = (k[1:0] == 2'd1); tk_tc = (k[1:0] == 2'd2);
                tk_env = (k[0] == 1'b0);      // measured (probe ssgx): envelope tick on the even enables
                // inside the YM2203 (probes ssgtpw/ssgw): the period is taken AT the channel's tick, after the compare
                // (the tick uses the period taken at the previous tick): TP 0 -> 1 raises the tone at the second tick, not the first
                lt_ta = (k[1:0] == 2'd0); lt_tb = (k[1:0] == 2'd1); lt_tc = (k[1:0] == 2'd2); lt_n = (k[1:0] == 2'd0);
                ld_a = (k[1:0] == 2'd0); ld_b = (k[1:0] == 2'd1); ld_c = (k[1:0] == 2'd2); ld_d = (k[1:0] == 2'd3);
                smp = (k[1:0] == 2'd1); snd_edge = (k[1:0] == 2'd0);
            end
            default: begin   // U = 8 (standalone, sel = 1) and U = 16 (sel = 0)
                tk_ta = (k[2:0] == 3'd4) & fen_t; tk_tb = (k[2:0] == 3'd5) & fen_t; tk_tc = (k[2:0] == 3'd6) & fen_t;
                tk_env = (k[1:0] == 2'd1) & fen_e;
                lt_ta = (k[2:0] == 3'd0) & ((u == 2'd2) ? ~k[3] : 1'b1); lt_tb = lt_ta; lt_tc = lt_ta; lt_n = lt_ta;
                ld_a = (k[1:0] == 2'd0); ld_b = (k[1:0] == 2'd1); ld_c = (k[1:0] == 2'd2); ld_d = (k[1:0] == 2'd3);
                smp = (k[2:0] == 3'd1) & ((u == 2'd2) ? ~k[3] : 1'b1); snd_edge = (k[1:0] == 2'd0);
            end
        endcase
    end
    assign sample = clk_en & smp;

    // ------------------------------------------------------------------ tone (3 channels)
    logic [11:0] tp_a_l, tp_b_l, tp_c_l, tc_a, tc_b, tc_c, tp_b_s, tp_c_s;
    logic        ff_a, ff_b, ff_c;
    // one increment and one compare: the channel is the one of the tick (the three ticks never coincide)
    logic [11:0] tc_x, tp_x, tc_x1;
    logic        mt_x, tpnz_x;
    always_comb begin
        tc_x = tc_a; tp_x = tp_a_l;
        if (tk_tb) begin tc_x = tc_b; tp_x = tp_b_l; end
        if (tk_tc) begin tc_x = tc_c; tp_x = tp_c_l; end
    end
    assign tc_x1  = tc_x + 12'd1;
    assign mt_x   = (tc_x1 >= tp_x);
    assign tpnz_x = (tp_x != 12'd0);
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            tp_a_l <= '0; tp_b_l <= '0; tp_c_l <= '0; tc_a <= '0; tc_b <= '0; tc_c <= '0; tp_b_s <= '0; tp_c_s <= '0;
            ff_a <= 1'b0; ff_b <= 1'b0; ff_c <= 1'b0;
        end else if (ss_we) begin
            unique case (ss_addr)
                4'd4: begin tc_a <= ss_wdata[11:0]; tc_b <= ss_wdata[27:16]; ff_a <= ss_wdata[12]; ff_b <= ss_wdata[28]; end
                4'd5: begin tc_c <= ss_wdata[11:0]; ff_c <= ss_wdata[12]; tp_a_l <= ss_wdata[27:16]; end
                4'd6: begin tp_b_l <= ss_wdata[11:0]; tp_c_l <= ss_wdata[27:16]; end
                4'd13: begin tp_b_s <= ss_wdata[11:0]; tp_c_s <= ss_wdata[27:16]; end
                default: ;
            endcase
        end else if (clk_en) begin
            // inside the YM2203 (u = 0; probe ssgtpw2): the periods of B and C are snapshotted at A's tick (k = 0) and
            // taken by each channel at its own tick (after the compare); A takes the register at its own tick
            if (u == 2'd0 && k[1:0] == 2'd0) begin tp_b_s <= tp_b_e; tp_c_s <= tp_c_e; end
            if (lt_ta) tp_a_l <= tp_a_e;
            if (lt_tb) tp_b_l <= (u == 2'd0) ? tp_b_s : tp_b_e;
            if (lt_tc) tp_c_l <= (u == 2'd0) ? tp_c_s : tp_c_e;
            if (tk_ta) begin
                if (mt_x) begin tc_a <= '0; ff_a <= tpnz_x & ~ff_a; end
                else tc_a <= tc_x1;
            end
            if (tk_tb) begin
                if (mt_x) begin tc_b <= '0; ff_b <= tpnz_x & ~ff_b; end
                else tc_b <= tc_x1;
            end
            if (tk_tc) begin
                if (mt_x) begin tc_c <= '0; ff_c <= tpnz_x & ~ff_c; end
                else tc_c <= tc_x1;
            end
        end
    end

    // ------------------------------------------------------------------ noise
    logic [4:0]  np_l1, np_l, nc;
    logic        nff, nupd, nout;
    logic [16:0] lfsr;          // lfsr[16] = the oldest bit; reset state 1 in bit 16
    logic        mt_n, nshift;
    assign mt_n   = ((nc + 5'd1) >= np_l);
    assign nshift = mt_n & ~nff & (np_l != 5'd0);
    always_ff @(posedge clk) begin
        if (!rst_n) begin np_l1 <= '0; np_l <= '0; nc <= '0; nff <= 1'b0; nupd <= 1'b0; nout <= 1'b1; lfsr <= 17'h10000; end
        else if (ss_we) begin
            unique case (ss_addr)
                4'd7: begin lfsr <= ss_wdata[16:0]; nout <= ss_wdata[17]; nupd <= ss_wdata[18]; nff <= ss_wdata[19]; nc <= ss_wdata[24:20]; np_l <= ss_wdata[29:25]; end
                4'd9: np_l1 <= ss_wdata[20:16];
                default: ;
            endcase
        end else if (clk_en) begin
          if (lt_n) np_l1 <= np_e;
          if (tk_ta) begin
            np_l <= np_l1;
            nupd <= nshift;
            if (nupd) nout <= ~lfsr[16];
            if (mt_n) begin nc <= '0; nff <= (np_l != 5'd0) & ~nff; end
            else nc <= nc + 5'd1;
            if (nshift) lfsr <= {lfsr[15:0], lfsr[16] ^ lfsr[13]};
          end
        end
    end

    // ------------------------------------------------------------------ envelope
    // Measured (probe epstart): up-counter c with period EP_l (c' >= EP_l -> c = 0 and the flip-flop toggles, cleared
    // if EP_l = 0); the step happens at the fine tick AFTER the rising edge of the flip-flop (so every 2*EP ticks);
    // with EP_l = 0 one step at every tick. EP_l is the period taken at the fine tick (it does not see a write on the
    // same edge) and holds from the next tick. The restart (R13) is taken at the fine tick and applied at the tick
    // after; it touches neither counter nor flip-flop; the shape is taken when the restart is applied. A write of R13
    // in the cen right after another write is lost.
    logic [15:0] ec;
    logic        eff, epend;
    logic [4:0]  estep;
    logic        ehold, ealt_ph;
    logic [3:0]  shape_l;       // shape in use (taken with the restart, applied together with it)
    logic [3:0]  shape_p;       // shape taken at the fine tick that takes the restart
    // measured (probe shape): the base direction of the ramp is the att taken with the restart; at the end of the
    // cycle (estep = 31) the cont/alt/hold bits are read LIVE from the register (even without a restart), and with
    // cont = 0 the inversion happens if the live att is 1; in hold the counter stays at 31.
    logic        att, cont_v, alt_v, hold_v, att_v;
    assign att = shape_l[2];
    // inside the YM2203 (probes r13e, r13y): the end-of-cycle bits are those of the register at the previous fine tick
    logic [3:0]  shape_d, shape_eoc;
    assign shape_eoc = STANDALONE ? shape : shape_d;
    assign cont_v = shape_eoc[3]; assign att_v = shape_eoc[2]; assign alt_v = shape_eoc[1]; assign hold_v = shape_eoc[0];
    logic [15:0] ep_l;
    logic        rst_l;
    // inside the YM2203 (probe r13x): p13 = the open window comes from the R13 write that posted the request
    logic        p13, hold13;
    assign hold13 = (STANDALONE ? 1'b0 : 1'b1) & rst_l & p13 & pend_v_nx;
    always_ff @(posedge clk) begin
        if (!rst_n) begin wr_prev <= 1'b0; env_restart <= 1'b0; p13 <= 1'b0; end
        else if (ss_we) begin
            if (ss_addr == 4'd9) begin wr_prev <= ss_wdata[22]; env_restart <= ss_wdata[23]; end
            if (ss_addr == 4'd12) p13 <= ss_wdata[26];
        end else begin
            if (bus_en_i) wr_prev <= wr_now;
            // restart request (measured, probes r13*): posted by a write of R13 if the previous cen had no writes;
            // from the fine tick that takes it until its application it is cleared only in a cen WITHOUT bus writes;
            // if the writes go on until the next tick it is taken again (second application with the current shape
            // of the register).
            // the request comes from the real bus write: the re-applications of the pending data inside the YM2203
            // do not renew it (probe ssgx, envelope shape: otherwise a second restart 16 cen later)
            // inside the YM2203: with the window open a write of R13 does not post the request; at the application
            // tick the request is consumed anyway; the hold ends when the window closes
            if (pend_en_i && !pend_v_nx) p13 <= 1'b0;
            if (reg_en_i && wr_stb && wa == 4'd13 && !wr_prev && !pend_v) begin
                env_restart <= 1'b1;
                if (!STANDALONE) p13 <= 1'b1;
            end
            else if (clk_en && (tk_acq || rst_l) && !wr_now) env_restart <= 1'b0;
            else if (!STANDALONE && clk_en && tk_acq && rst_l) env_restart <= 1'b0;
        end
    end
    // taking the restart request (rst_l): at the fine tick (standalone and YM2203), or, inside the chip with U = 8
    // (YM2610, probe x8: 32 phases of the R13 write), at the enable BEFORE the fine tick (k = 0 mod 4), with the
    // application at the tick that follows: the jump comes out 48 cen after the limit cen of the write, not 60
    logic        tk_acq;
    assign tk_acq = (!STANDALONE && u != 2'd0) ? (k[1:0] == 2'd0) : tk_env;
    logic        emt, estep_now;
    assign emt = ((ec + 16'd1) >= ep_l);
    assign estep_now = epend | (ep_l == 16'd0);
    // measured (probe rst6): reset takes a pending restart request as a fine tick would (rst_l <= request, with the
    // shape cleared by the reset) and applies it at the first tick after the release; a request already taken
    // (rst_l) at the moment of reset is dropped, even when the request had been kept alive by a write in the tick's
    // cen (fuzz_long 1210140). The rest of the state is cleared.
    logic rst_q;
    always_ff @(posedge clk) rst_q <= rst_n;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            ep_l <= '0; ec <= '0; eff <= 1'b0; epend <= 1'b0; estep <= 5'd0; ehold <= 1'b0; ealt_ph <= 1'b0; shape_l <= '0; shape_p <= '0; shape_d <= '0;
            if (!STANDALONE) rst_l <= 1'b1;            // inside the YM2203 (probe ssgenv0): restart at the first tick after reset
            else if (rst_q) rst_l <= env_restart & ~rst_l;
        end
        else if (ss_we) begin
            unique case (ss_addr)
                4'd8: begin ec <= ss_wdata[15:0]; estep <= ss_wdata[20:16]; ehold <= ss_wdata[21]; ealt_ph <= ss_wdata[22]; shape_l <= ss_wdata[27:24]; rst_l <= ss_wdata[28]; eff <= ss_wdata[29]; epend <= ss_wdata[30]; end
                4'd9: begin ep_l <= ss_wdata[15:0]; shape_p <= ss_wdata[27:24]; end
                4'd12: shape_d <= ss_wdata[30:27];
                default: ;
            endcase
        end else if (clk_en && (tk_env || tk_acq)) begin
            if (tk_acq) begin
                // inside the YM2203: at the application tick the request is not taken again; the restart repeats at the
                // next tick only if the window of the R13 write stays open, and then takes the shape of now
                if (!STANDALONE && rst_l) rst_l <= hold13;
                else rst_l <= env_restart;
                if (env_restart || hold13) shape_p <= shape_pp;
            end
            if (tk_env) begin
            ep_l <= ep_p; shape_d <= shape_pp;
            if (emt) begin ec <= '0; eff <= (ep_l != 16'd0) & ~eff; end
            else ec <= ec + 16'd1;
            epend <= emt & ~eff & (ep_l != 16'd0);
            if (rst_l) begin estep <= 5'd0; ehold <= 1'b0; ealt_ph <= 1'b0; shape_l <= shape_p; end
            else if (estep_now && !ehold) begin
                if (estep == 5'd31) begin
                    if (!cont_v)      begin ehold <= 1'b1; if (att_v) ealt_ph <= ~ealt_ph; end
                    else if (hold_v)  begin ehold <= 1'b1; if (alt_v) ealt_ph <= ~ealt_ph; end
                    else begin estep <= 5'd0; if (alt_v) ealt_ph <= ~ealt_ph; end
                end else estep <= estep + 5'd1;
            end
            end
        end
    end
    logic up;
    logic [4:0] eidx, eidx_q, eidx_l;
    assign up = att ^ ealt_ph;
    assign eidx = up ? estep : ~estep;
    // inside the chip with U = 8 (YM2610, probe x7: envelope steps and restarts come out one fine tick, 16 cen, later
    // than standalone, with the same values and cadence): the level takes the envelope index of the PREVIOUS fine tick
    always_ff @(posedge clk)
        if (!rst_n) eidx_q <= 5'd31;
        else if (ss_we && ss_addr == 4'd10) eidx_q <= ss_wdata[6:2];
        else if (clk_en && tk_env) eidx_q <= eidx;
    assign eidx_l = (!STANDALONE && u != 2'd0) ? eidx_q : eidx;

    // ------------------------------------------------------------------ levels, mixer, outputs
    // The level of a channel is the STEP (0..31) of the 32-step D/A converter [SOURCE: datasheet §(4) p. 7 and Fig. 1
    // p. 8, docs/00 §9 and §12]. Fixed volume L (bit 4 = 0): step 2L + 1 - in Fig. 1 the labels L15..L9 sit on the odd
    // steps 31, 29, ..., 19 (read on the native scan with the contrast raised); L8..L0 are illegible and follow the
    // same law, L = 0 -> step 1 [NO GREEN SOURCE: to be measured on a real chip]. Envelope mode (bit 4 = 1): step =
    // E4..E0 of the envelope. Mixer low: step 0. It is NOT the mapping measured on the reference, which is used for
    // cycles only.
    function automatic logic [4:0] amp_idx(input logic [4:0] amp, input logic [4:0] env);
        amp_idx = amp[4] ? env : {amp[3:0], 1'b1};
    endfunction
    // Table of the voltages of the 32 steps, ONE for the three channels, applied at the output. PROVISIONAL: it is the
    // law of the datasheet (Fig. 1, Y axis 1.0 .841 .707 .595 .5 .42 .354 .297 .25 .21 .177 .149 .125 = 2^(-k/4),
    // -1.505 dB per step; step 0 on the baseline = 0) in DAC_W bits rounded to nearest: from 10 bits up all 32 steps
    // are distinct. To be replaced with voltages measured on a real chip: changing the values touches only this
    // function (changing the width: DAC_W, the ports a/b/c and sound, words 10, 11 and 14 of the save state).
    localparam int DAC_W = 10;
    function automatic logic [DAC_W-1:0] dac_tbl(input logic [4:0] i);
        unique case (i)
            5'd0:  dac_tbl = 10'd0;    5'd1:  dac_tbl = 10'd6;    5'd2:  dac_tbl = 10'd7;    5'd3:  dac_tbl = 10'd8;
            5'd4:  dac_tbl = 10'd10;   5'd5:  dac_tbl = 10'd11;   5'd6:  dac_tbl = 10'd13;   5'd7:  dac_tbl = 10'd16;
            5'd8:  dac_tbl = 10'd19;   5'd9:  dac_tbl = 10'd23;   5'd10: dac_tbl = 10'd27;   5'd11: dac_tbl = 10'd32;
            5'd12: dac_tbl = 10'd38;   5'd13: dac_tbl = 10'd45;   5'd14: dac_tbl = 10'd54;   5'd15: dac_tbl = 10'd64;
            5'd16: dac_tbl = 10'd76;   5'd17: dac_tbl = 10'd90;   5'd18: dac_tbl = 10'd108;  5'd19: dac_tbl = 10'd128;
            5'd20: dac_tbl = 10'd152;  5'd21: dac_tbl = 10'd181;  5'd22: dac_tbl = 10'd215;  5'd23: dac_tbl = 10'd256;
            5'd24: dac_tbl = 10'd304;  5'd25: dac_tbl = 10'd362;  5'd26: dac_tbl = 10'd430;  5'd27: dac_tbl = 10'd512;
            5'd28: dac_tbl = 10'd608;  5'd29: dac_tbl = 10'd723;  5'd30: dac_tbl = 10'd860;  default: dac_tbl = 10'd1023;
        endcase
    endfunction
    function automatic logic mixch(input logic tone, input logic tone_dis, input logic noise, input logic noise_dis);
        mixch = (tone | tone_dis) & (noise | noise_dis);
    endfunction
    logic [4:0] lv_a, lv_b, lv_c;        // step taken per channel
    // mixer enables per channel (tone, noise), taken two enables before the load of the channel's output
    // (A: n = 3, B: n = 0, C: n = 1 mod 4), without seeing a write on the same edge (measured with probe mix on
    // 32 phases, the same for sel = 1 and sel = 0)
    logic [1:0] mix_a, mix_b, mix_c;
    // the three levels are taken on different enables: one selector
    logic       ll_a, ll_b, ll_c;
    logic [4:0] amp_x, lv_x;
    // inside the OPN chip (YM2203 with U = 4, probe ssgx; YM2610 with U = 8, probe x4: a volume write must precede the
    // update of sound by 5 enables, not 4) level and mixer are taken one enable earlier than standalone: the rule is
    // "inside the chip", not "U = 4"
    assign ll_a = !STANDALONE ? ld_d : ld_a;
    assign ll_b = !STANDALONE ? ld_a : ld_b;
    assign ll_c = !STANDALONE ? ld_b : ld_c;
    always_comb begin
        amp_x = amp_a_p;
        if (ll_b) amp_x = amp_b_p;
        if (ll_c) amp_x = amp_c_p;
    end
    assign lv_x = amp_idx(amp_x, eidx_l);
    always_ff @(posedge clk)
        if (!rst_n) begin lv_a <= '0; lv_b <= '0; lv_c <= '0; mix_a <= '0; mix_b <= '0; mix_c <= '0; end
        else if (ss_we) begin
            unique case (ss_addr)
                4'd10: begin mix_a <= ss_wdata[19:18]; mix_b <= ss_wdata[21:20]; mix_c <= ss_wdata[23:22]; end
                4'd11: begin lv_a <= ss_wdata[4:0]; lv_b <= ss_wdata[9:5]; end
                4'd12: lv_c <= ss_wdata[12:8];
                default: ;
            endcase
        end
        else if (clk_en) begin
            // inside the YM2203 (u = 0) level and mixer are taken one enable earlier (probe ssgx)
            if (ll_a) lv_a <= lv_x;
            if (ll_b) lv_b <= lv_x;
            if (ll_c) lv_c <= lv_x;
            if (!STANDALONE ? ld_c : ld_d) mix_a <= {r7_p[3], r7_p[0]};
            if (!STANDALONE ? ld_d : ld_a) mix_b <= {r7_p[4], r7_p[1]};
            if (!STANDALONE ? ld_a : ld_b) mix_c <= {r7_p[5], r7_p[2]};
        end
    logic ma, mb, mc;
    assign ma = mixch(ff_a, mix_a[0], nout, mix_a[1]);
    assign mb = mixch(ff_b, mix_b[0], nout, mix_b[1]);
    assign mc = mixch(ff_c, mix_c[0], nout, mix_c[1]);
    // channel output: the step passed by the mixer (A at ld_b, B at ld_c, C at ld_d: never together, hence one table)
    logic [4:0]       gx;
    logic [DAC_W-1:0] vx;
    always_comb begin
        gx = mc ? lv_c : 5'd0;
        if (ld_b) gx = ma ? lv_a : 5'd0;
        if (ld_c) gx = mb ? lv_b : 5'd0;
    end
    assign vx = dac_tbl(gx);
    always_ff @(posedge clk)
        if (!rst_n) begin a <= '0; b <= '0; c <= '0; lvl_a <= '0; lvl_b <= '0; lvl_c <= '0; end
        else if (ss_we) begin
            unique case (ss_addr)
                4'd10: a <= ss_wdata[17:8];
                4'd11: begin b <= ss_wdata[19:10]; c <= ss_wdata[29:20]; end
                4'd14: begin lvl_a <= ss_wdata[4:0]; lvl_b <= ss_wdata[9:5]; lvl_c <= ss_wdata[14:10]; end
                default: ;
            endcase
        end
        else if (clk_en) begin
            if (ld_b) begin a <= vx; lvl_a <= gx; end
            if (ld_c) begin b <= vx; lvl_b <= gx; end
            if (ld_d) begin c <= vx; lvl_c <= gx; end
        end
    always_ff @(posedge clk)
        if (!rst_n) sound <= '0;
        else if (ss_we && ss_addr == 4'd14) sound <= ss_wdata[27:16];
        else if (clk_en && snd_edge) sound <= {2'b0, a} + {2'b0, b} + {2'b0, c};

    // ------------------------------------------------------------------ save state: read (registered, one clock)
    logic [31:0] ss_rd;
    always_ff @(posedge clk) ss_rdata <= ss_rd;
    always_comb unique case (ss_addr)
        4'd0:  ss_rd = {4'b0, tp_b, 4'b0, tp_a};
        4'd1:  ss_rd = {r7, 3'b0, np, 4'b0, tp_c};
        4'd2:  ss_rd = {4'b0, shape, 3'b0, amp_c, 3'b0, amp_b, 3'b0, amp_a};
        4'd3:  ss_rd = {r15, r14, ep};
        4'd4:  ss_rd = {3'b0, ff_b, tc_b, 3'b0, ff_a, tc_a};
        4'd5:  ss_rd = {4'b0, tp_a_l, 3'b0, ff_c, tc_c};
        4'd6:  ss_rd = {4'b0, tp_c_l, 4'b0, tp_b_l};
        4'd7:  ss_rd = {2'b0, np_l, nc, nff, nupd, nout, lfsr};
        4'd8:  ss_rd = {1'b0, epend, eff, rst_l, shape_l, 1'b0, ealt_ph, ehold, estep, ec};
        4'd9:  ss_rd = {4'b0, shape_p, env_restart, wr_prev, 1'b0, np_l1, ep_l};
        4'd10: ss_rd = {1'b0, k, 2'b0, mix_c, mix_b, mix_a, a, 1'b0, eidx_q, fen_e, fen_t};
        4'd11: ss_rd = {2'b0, c, b, lv_b, lv_a};
        4'd12: ss_rd = {1'b0, shape_d, p13, pend_v, pend_arm, pend_d, 3'b0, lv_c, 8'b0};
        4'd13: ss_rd = {4'b0, tp_c_s, 4'b0, tp_b_s};
        4'd14: ss_rd = {4'b0, sound, 1'b0, lvl_c, lvl_b, lvl_a};
        default: ss_rd = '0;
    endcase
endmodule
