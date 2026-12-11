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

// rmYM2203 - the Yamaha OPN family, top level: bus, busy, status, prescaler, tick sequence, timers A/B, FM section
// (rm_fm), SSG (rmYM2149, a chip of its own) and, on the models that have them, ADPCM-A and ADPCM-B. Written from the
// behaviour measured at the pins of the reference (docs/02-behaviour.md, probes clk*).
//
// Clock and cen: one clock; `cen` is the bus/chip clock enable (the chip's clock, e.g. 4 MHz). Measured: all internal
// state advances on the clock AFTER the cen (cen_i); busy and the flag resets act on the cen itself; `dout` is a
// registered copy (one clock) of the status or of the SSG register, cleared with cs_n.
// Sequence: T cen per tick (6/3/2 from the prescaler, cit on 4 bits: the tick ends with cit == T-1 or cit == 15),
// 12 ticks per round; the counters are NOT cleared by reset (measured: the phase after a reset depends on when the
// reset happened). c = 0 (tick 0, cit 0) = rising edge of snd_sample; c = T (tick 1, cit 0) = falling edge, emission
// of fm_snd and step of the timers; the turn of slot k is (tick k, cit 1).
`default_nettype none
(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name AUTO_ROM_RECOGNITION OFF; -name AUTO_SHIFT_REGISTER_RECOGNITION OFF" *)
// Compile-time variants (the logic of the other models is not synthesised):
//   MODEL   = member of the family (docs/03-family.md): "YM2203", "YM2612", "YM2610", "YM2608" implemented and verified;
//             "YM2151" (OPM, docs/07-opm-2151.md): eight channels, no SSG/ADPCM/prescaler, timers in $10-$14, its own LFO
//             and noise; "YM3812" (OPL2) and "YM3526" (OPL): a section of their own, rm_opl in rmYM2203_opl.sv
//             (docs/08-opl-sources.md, 09-opl-behaviour.md, 10-opl-design.md), nine two-operator channels, rhythm mode,
//             timers, no SSG/ADPCM/prescaler; "YM2610B", "YM3438", "YMF288" declared with their features
//   HAS_SSG = 0: FM section only (Quartus measurement "FM without SSG"); meaningful only where the model has an SSG
//   HAS_VOL = 1: OPL models only, per-voice volume from the port ch_vol (docs/10-opl-design.md section 8); 0: no logic
//   HAS_SS  = 0: without save state (ss_* ports inert, ss_rdata zero; measurement of the cost of the save state)
module rmYM2203 #(parameter string MODEL = "YM2203", parameter bit HAS_SSG = 1, parameter bit HAS_SS = 1, parameter bit HAS_VOL = 0) (
    input  wire         clk,
    input  wire         rst,
    input  wire         cen,
    input  wire  [7:0]  din,
    input  wire  [1:0]  addr,          // A0 (address/data) and A1 (second part of the registers on the six-channel models)
    input  wire         cs_n,
    input  wire         wr_n,
    output logic [7:0]  dout,
    output logic        irq_n,
    output logic        ct1,           // YM2151: $1B bit 6 (CT1) and bit 7 (CT2), docs/07 section 4; zero in the other models
    output logic        ct2,
    input  wire  [7:0]  ioa_in,
    input  wire  [7:0]  iob_in,
    output logic [7:0]  ioa_out,
    output logic [7:0]  iob_out,
    output logic        ioa_oe,
    output logic        iob_oe,
    output logic [9:0]  psg_a,         // SSG: channel voltage (10 bits, PROVISIONAL table from the datasheet: rmYM2149, DAC_W)
    output logic [9:0]  psg_b,
    output logic [9:0]  psg_c,
    output logic [4:0]  psg_lvl_a,     // SSG: D/A step of the channel, exact (0..31; 0 = mixer low; fixed L -> 2L + 1)
    output logic [4:0]  psg_lvl_b,
    output logic [4:0]  psg_lvl_c,
    output logic [11:0] psg_snd,       // SSG: a + b + c
    output logic [15:0] fm_snd,
    output logic [15:0] snd,
    output logic [15:0] snd_left,      // stereo outputs: on the mono models both equal snd
    output logic [15:0] snd_right,
    output logic        snd_sample,
    // external ADPCM memories (YM2610/2610B/2608): ROM A with a bank, ROM/RAM B; on the models without ADPCM the outputs
    // stay at zero and roe_n at 1 (no logic)
    output logic [19:0] adpcma_addr,
    output logic [3:0]  adpcma_bank,
    output logic        adpcma_roe_n,
    input  wire  [7:0]  adpcma_data,
    // 2608: table of the six instruments in the rhythm ROM (first and last byte, instrument v at [24*v +: 24]: BD, SD, TOP, HH, TOM, RIM),
    // supplied by the integrator together with the ROM (docs/03 §6, docs/05 §10); unused on the other models
    input  wire  [143:0] rhy_start,
    input  wire  [143:0] rhy_end,
    output logic [23:0] adpcmb_addr,
    output logic        adpcmb_roe_n,
    input  wire  [7:0]  adpcmb_data,
    // save state: [9] = 0 FM section ([8:3] bank word or register group, [2:0] 32-bit piece);
    // [9] = 1: [8:4] = 0 SSG ([3:0] word), [8:4] = 2 registers of the top ([1:0] word). Map in docs/06-save-state.md.
    // Reads: ss_rdata is valid 2 clocks after ss_addr (SSG, top), at the bank window for the FM (with cen at 0, within
    // 8 clocks). Writes: one every 12 clocks with the chip stopped.
    input  wire  [9:0]  ss_addr,
    input  wire  [31:0] ss_wdata,
    input  wire         ss_we,
    output logic [31:0] ss_rdata,
    // OPL models with HAS_VOL = 1: per-voice volume, 8 bits unsigned, 8'h10 = 1 (docs/10-opl-design.md); [8*c +: 8] channel c
    // (0..8), then the rhythm voices: [72 +: 8] bass drum, [80 +: 8] snare drum, [88 +: 8] tom, [96 +: 8] cymbal, [104 +: 8]
    // hi-hat. With HAS_VOL = 0 (the default) and in the other models the port is not read
    input  wire  [111:0] ch_vol
);
    // ---------------------------------------------------------------- the OPN family: features from the model
    // Sources: YM2203 application manual (1989); YM2608 datasheet (JP) and its translation; YM2610 application manual;
    // YM2612 from published measurements; YM2610B, YM3438, YMF288 from the 1989 Yamaha catalogue only: their fields are
    // [UNKNOWN] in docs/03 and do not enter here.
    localparam bit IS_2203   = (MODEL == "YM2203");
    localparam bit IS_2151   = (MODEL == "YM2151");   // OPM: docs/07-opm-2151.md
    localparam bit IS_OPL    = (MODEL == "YM3812") || (MODEL == "YM3526");   // OPL2 and OPL: a section of their own (rmYM2203_opl.sv, docs/08-10)
    localparam int NCH_FM    = IS_2151 ? 8 : (IS_2203 ? 3 : 6);   // FM channels of the stream (the 2610 uses 4 of 6: channel mask [TO MEASURE])
    localparam bit F_SSG     = IS_2203 || (MODEL == "YM2608") || (MODEL == "YM2610") || (MODEL == "YM2610B") || (MODEL == "YMF288");
    localparam bit F_IO      = IS_2203 || (MODEL == "YM2608");                 // SSG I/O ports to the outside
    localparam bit F_PRESC   = IS_2203 || (MODEL == "YM2608");                 // programmable prescaler ($2D-$2F)
    localparam bit F_LFO     = !IS_2203;                                       // LFO (AM/PM)
    localparam bit F_STEREO  = !IS_2203;                                       // stereo output with per-channel pan
    localparam bit F_ADPCM_A = (MODEL == "YM2608") || (MODEL == "YM2610") || (MODEL == "YM2610B") || (MODEL == "YMF288");
    localparam bit F_ADPCM_B = (MODEL == "YM2608") || (MODEL == "YM2610") || (MODEL == "YM2610B");
    localparam bit F_DAC     = (MODEL == "YM2612") || (MODEL == "YM3438");    // DAC on channel 6
    localparam bit F_OPNA    = (MODEL == "YM2608");                            // 2608: rhythm, ADPCM-B of part 1, $29, $110, status 1 (docs/05)
    localparam bit F_FMFULL  = (MODEL == "YM2610") || (MODEL == "YM2610B") || F_OPNA;   // full-resolution FM output (14-bit sum >>> 1, probe f3 on the YM2610); [ASSUMED] 2608: same YM3016 serial DAC as the 2610
    localparam bit [7:0] FM_CH_MASK = (MODEL == "YM2610") ? 8'b00110110 : 8'b11111111;   // 2610: four channels (2 and 3 of each part, manual)
    localparam bit SSG_ON    = HAS_SSG && F_SSG;
    localparam int NSLOT     = 4 * NCH_FM;

    // ---------------------------------------------------------------- save state: decoding of the regions
    logic ss_we_i, ss_fm_we, ss_ssg_we, ss_top_we, ss_w0, ss_w1, ss_w2, ss_w3, ss_w4;
    generate if (!IS_OPL) begin : g_s_sswe
    assign ss_we_i   = HAS_SS ? ss_we : 1'b0;
    end endgenerate
    assign ss_fm_we  = ss_we_i & (~ss_addr[9] | (IS_2151 & (ss_addr[8:7] == 2'b01)));
    assign ss_ssg_we = ss_we_i & ss_addr[9] & (ss_addr[8:4] == 5'd0);
    assign ss_top_we = ss_we_i & ss_addr[9] & (ss_addr[8:4] == 5'd2) & ~ss_addr[3];
    // ADPCM regions (docs/06-save-state.md): B at words $230..$23B ([8:4] = 3), A at words $240..$26A ([8:6] = 1)
    logic ss_pb_we, ss_pa_we; logic [31:0] ss_rd_pa, ss_rd_pb;
    assign ss_pb_we  = ss_we_i & ss_addr[9] & (ss_addr[8:4] == 5'd3);
    assign ss_pa_we  = ss_we_i & ss_addr[9] & (ss_addr[8:6] == 3'd1);
    assign ss_w0 = ss_top_we & (ss_addr[2:0] == 3'd0);
    assign ss_w1 = ss_top_we & (ss_addr[2:0] == 3'd1);
    assign ss_w2 = ss_top_we & (ss_addr[2:0] == 3'd2);
    assign ss_w3 = ss_top_we & (ss_addr[2:0] == 3'd3);
    assign ss_w4 = ss_top_we & (ss_addr[2:0] == 3'd4);   // 2608: sch [0], irq_en [5:1], fmask [10:6] (docs/06-save-state.md)

    // ---------------------------------------------------------------- registered bus, internal cen
    logic cs_q, wr_q, addr_q, part_q, cen_i;
    logic [7:0] din_q;
    always_ff @(posedge clk) begin
        if (ss_w2) begin cs_q <= ss_wdata[24]; wr_q <= ss_wdata[25]; addr_q <= ss_wdata[26]; cen_i <= ss_wdata[27]; part_q <= ss_wdata[31]; end
        else begin cs_q <= cs_n; wr_q <= wr_n; addr_q <= addr[0]; part_q <= (NCH_FM == 3 || IS_2151) ? 1'b0 : addr[1]; cen_i <= cen; end
        din_q <= ss_w3 ? ss_wdata[7:0] : din;
    end
    logic bus_wr, wr_raw, wr_i;
    assign bus_wr = ~cs_q & ~wr_q;
    assign wr_raw = cen & bus_wr;          // at the cen: busy, flags, address
    assign wr_i   = cen_i & bus_wr;        // at the clock after: the chip's registers
    logic [7:0] reg_latch;
    logic pre_a, pre_b;                     // prescaler: A=1,B=0 /6; A=1,B=1 /3; A=0 /2 (docs/02)
    always_ff @(posedge clk) begin
        if (rst) begin reg_latch <= '0; pre_a <= 1'b1; pre_b <= 1'b0; end
        else if (ss_w0) begin pre_a <= ss_wdata[30]; pre_b <= ss_wdata[31]; end
        else if (ss_w1) reg_latch <= ss_wdata[15:8];
        else begin
            if (wr_raw && !addr_q) begin
                reg_latch <= din_q;
                // measured (probe clk2): the new prescaler already counts in the compare of the cen of the write
                // on the 2151 $2D-$2F are the KC of channels 5-7: no prescaler (T fixed at 2, one operator every 2 phiM: docs/07 section 2)
                if (!IS_2151 && din_q == 8'h2D) pre_a <= 1'b1;
                if (!IS_2151 && din_q == 8'h2E) pre_b <= 1'b1;
                if (!IS_2151 && din_q == 8'h2F) begin pre_a <= 1'b0; pre_b <= 1'b0; end
            end
        end
    end
    logic [3:0] T;
    assign T = IS_2151 ? 4'd2 : (pre_a ? (pre_b ? 4'd3 : 4'd6) : 4'd2);
    // 2151: the timers are in $10 (CLKA1), $11 (CLKA2), $12 (CLKB), $14 (LOAD, IRQEN, F RESET, CSM) with the same layout as
    // $24-$27 of the OPN (measured, docs/07 section 4): the timer machine sees the remapped address; nothing else changes
    logic [7:0] rt;
    assign rt = IS_2151 ? ((reg_latch == 8'h10) ? 8'h24 : (reg_latch == 8'h11) ? 8'h25 : (reg_latch == 8'h12) ? 8'h26 : (reg_latch == 8'h14) ? 8'h27 : 8'h00) : reg_latch;
    logic wr_data_raw, wr_data_i;
    assign wr_data_raw = wr_raw & addr_q;
    assign wr_data_i   = wr_i & addr_q;
    // 2608 (docs/05 §2.3): with SCH = 0 ($29 D7, 0 after reset) the key-on of channels 4-6 ($28 with D2 = 1) is ignored [SOURCE];
    // the rest of SCH = 0 is [UNKNOWN] and does nothing else here
    logic sch; logic [4:0] irq_en, fmask; logic fclr_a, fclr_b, fclr_e;   // $29 and $110 of the 2608 (block further down, with the timers)
    logic wr_fm_i;
    // 2151: a data write enters the FM section once only (at the first cen of the bus cycle): with a cycle three cen long the
    // same write entered the table of pending writes three times, and with the fusing delay of the 2151 the table filled up
    // and lost the writes that followed (probe D12: AR lost, silent slots). The other models keep the measured behaviour.
    logic wr_seen;
    always_ff @(posedge clk)
        if (rst || !bus_wr) wr_seen <= 1'b0;
        else if (wr_data_i) wr_seen <= 1'b1;
    assign wr_fm_i = wr_data_i & ~(F_OPNA & ~sch & (reg_latch == 8'h28) & din_q[2]) & ~(IS_2151 & wr_seen);

    // ---------------------------------------------------------------- tick sequence (free-running, not cleared)
    logic [3:0] cit; logic [4:0] tick;
    logic tick_end;
    assign tick_end = (cit == T - 4'd1) || (cit == 4'd15);
    // 2151: the sequence restarts from reset (the reference anchors the sample to reset: probe D8, latencies per phase scattered
    // with free-running counters); the sample pulse is aligned to the one of the reference (probe D1)
    // 2151: the chip runs at phiM/2 and the sample after reset starts 63 or 64 cen after the release according to the parity of
    // the divider (probe D1, three resets at different times); q1 is the free-running divider (never cleared), valid for the next cen
    logic q1;
    initial q1 = 1'b0;
    always_ff @(posedge clk) if (IS_2151 && ss_w4) q1 <= ss_wdata[3]; else if (cen_i) q1 <= ~q1;
    logic rst_d;                                      // reset of the clock before: the release is rst_d & ~rst
    always_ff @(posedge clk) rst_d <= rst;
    always_ff @(posedge clk)
        if (ss_w2) begin cit <= ss_wdata[7:4]; tick <= {ss_wdata[30], ss_wdata[11:8]}; end
        // anchored AT THE RELEASE of reset (rst_q & ~rst): during reset the counters run as in the other models, because the reset
        // history of the FM section (rh, rst_turn) advances at the cen of cit 0; with cit stuck at 1 the bank was not cleared
        // (probe D11: old words, unwanted operators at TL 0). Parity measured (D1: three resets)
        // measured (D1, six resets): the reference starts 64 cen after the release when q1 = 1 and 63 when q1 = 0; with the preset
        // at the release, (tick 0, cit 1) starts at 64 and (tick 1, cit 0) at 63
        else if (IS_2151 && rst_d && !rst) begin cit <= {3'b0, q1}; tick <= q1 ? 5'd0 : 5'd1; end
        else if (cen_i) begin
            if (tick_end) begin cit <= 4'd0; tick <= (tick == 5'(NSLOT - 1)) ? 5'd0 : tick + 5'd1; end
            else cit <= cit + 4'd1;
        end
    logic pulse_cen, fall_cen, cutoff_raw, cutoff_i;
    assign pulse_cen  = cen_i & (tick == 5'd0) & (cit == 4'd0);
    assign fall_cen   = cen_i & (tick == 5'd1) & (cit == 4'd0);
    // emission of the FM sample: with three channels at the falling edge of the pulse; with six one tick later (probe
    // m24 on the YM2612 reference: the output changes at phase 12 of the sample, not at 6)
    logic emit_cen;
    // on the 2610 the FM sample comes out at tick 1 (probe f4: the output changes at cen 6 of the strobe, with the ADPCM), on the 2612 at tick 2
    // 2151: the output changes in the same clock in which the sample pulse rises (measured at the pins, probe D1)
    assign emit_cen   = IS_2151 ? pulse_cen : (NCH_FM == 3) ? fall_cen : (cen_i & (tick == (F_FMFULL ? 5'd1 : 5'd2)) & (cit == 4'd0));
    // round boundary of the EG (clock of the counter): with six channels at tick 12 (absolute phase measured on slots
    // 12..23, probes m23/m34); slots 0..11 of the same window see the state AFTER the following pulse (in rm_fm)
    logic eg_pulse, eg_fall;
    // 2151: the EG count changes at tick 30 (NSLOT - 2): slots 30 and 31 (C2 of channels 6 and 7) belong to the next round
    // (probe D10: with the boundary at half round channels 6 and 7 differed, with the boundary at tick 31 channel 6 alone)
    assign eg_pulse   = (NCH_FM == 3) ? pulse_cen : (cen_i & (tick == 5'(IS_2151 ? NSLOT - 2 : NSLOT / 2)) & (cit == 4'd0));
    assign eg_fall    = (NCH_FM == 3) ? fall_cen  : (cen_i & (tick == 5'(IS_2151 ? NSLOT - 1 : NSLOT / 2 + 1)) & (cit == 4'd0));
    // step of the LFO prescaler (six channels): at tick 1, cen 1 (probe m57: a write of $22 is taken in the same round
    // up to 4 cen after the strobe, which sits at tick 0; with cen 0 the boundary fell at 3); the S4 slots of channels
    // 5 and 6 (ticks 22, 23) see the new AM position one sample before channels 1..4 (m53, m56: in the core slots 0,
    // 22 and 23 look ahead); with three channels there is no LFO
    logic lfo_cen;
    assign lfo_cen    = (NCH_FM == 3) ? 1'b0 : (cen_i & (tick == 5'd1) & (cit == 4'd1));
    assign cutoff_raw = cen   & (cit == 4'd1);
    assign cutoff_i   = cen_i & (cit == 4'd1);
    logic smp_r, pu_done;
    always_ff @(posedge clk)
        if (ss_w2) smp_r <= ss_wdata[15];
        else if (pulse_cen && pu_done) smp_r <= 1'b1;   // not cleared by reset (probe rstwin): the sequence runs free
        else if (fall_cen) smp_r <= 1'b0;
    // power-up: the first cen gives no pulse (measured without the reset mask)
    always_ff @(posedge clk)
        if (ss_w2) pu_done <= ss_wdata[16];
        else if (cen_i) pu_done <= 1'b1;
    initial begin smp_r = 1'b0; pu_done = 1'b0; end
    generate if (!IS_OPL) begin : g_s_smp
    assign snd_sample = smp_r;
    end endgenerate

    // ---------------------------------------------------------------- busy: 32 ticks from a data write
    // 2151: fixed count of cen from the write (measured constant, not aligned to the tick: docs/07 section 2)
    localparam int BUSY2151 = 62;
    logic busy; logic [5:0] bt;
    always_ff @(posedge clk) begin
        if (rst) begin busy <= 1'b0; bt <= '0; end
        else if (ss_w1) begin busy <= ss_wdata[21]; bt[4:0] <= ss_wdata[20:16]; end
        else if (IS_2151 && ss_w4) bt[5] <= ss_wdata[2];
        else if (wr_data_raw) begin busy <= 1'b1; bt <= '0; end
        else if (IS_2151) begin
            if (cen_i && busy) begin bt <= bt + 6'd1; if (bt == 6'(BUSY2151 - 1)) busy <= 1'b0; end
        end else begin
            if (cutoff_i && !wr_data_i && bt[4:0] != 5'd31) bt[4:0] <= bt[4:0] + 5'd1;
            if (cen_i && cit == 4'd0 && bt[4:0] == 5'd31 && busy) busy <= 1'b0;
        end
    end

    // ---------------------------------------------------------------- timers A and B, $27
    logic [9:0] na; logic [7:0] nb;
    logic [10:0] ca; logic [8:0] cb;
    logic load_a, load_b, en_a, en_b, flag_a, flag_b, pend_a, pend_b;
    logic [1:0] mode;
    logic [3:0] tb16; logic rst_q;
    // timer A: load and increment in the same step; 1024 = overflow (flag and reload)
    logic [10:0] ca_n;
    // 2151: the step of the load does not count (probe D7: with the load counting, the first IRQ came 64 cen early)
    assign ca_n = pend_a ? ({1'b0, na} + (IS_2151 ? 11'd0 : 11'd1)) : (ca + 11'd1);
    logic clr_a_now, clr_b_now, p27_arm, p27_v, p27_clr; logic [1:0] p27_d;
    assign p27_clr = (cit == 4'd1);
    always_ff @(posedge clk)
        if (rst) begin p27_arm <= 1'b0; p27_v <= 1'b0; end
        else if (ss_w2) begin p27_arm <= ss_wdata[17]; p27_v <= ss_wdata[18]; p27_d <= ss_wdata[20:19]; end
        else begin
            if (wr_data_raw && rt == 8'h27) begin p27_arm <= 1'b1; p27_d <= din_q[5:4]; end
            else if (cen_i) p27_arm <= 1'b0;
            if (cen_i) begin if (p27_arm) p27_v <= 1'b1; else if (p27_clr) p27_v <= 1'b0; end
        end
    assign clr_a_now = (~cs_q & ~wr_q & addr_q & (rt == 8'h27) & din_q[4]) | ((p27_arm | p27_v) & p27_d[0]);
    assign clr_b_now = (~cs_q & ~wr_q & addr_q & (rt == 8'h27) & din_q[5]) | ((p27_arm | p27_v) & p27_d[1]);
    // measured (probes pu, clk4/5): the /16 is held at zero during reset and counts the steps after the release (first
    // step of B at the 16th step); no write of $27 and no overflow of A moves it
    logic tim_cen;   // step of the timers: at the fall of the pulse; on the 2151 one cen earlier (probe D7)
    assign tim_cen = IS_2151 ? (cen_i & (tick == 5'd0) & (cit == 4'd1)) : fall_cen;
    always_ff @(posedge clk) begin
        if (ss_w2) begin rst_q <= ss_wdata[23]; tb16 <= ss_wdata[3:0]; end
        else begin
            rst_q <= rst;
            if (rst) tb16 <= '0;
            else if (tim_cen) tb16 <= tb16 + 4'd1;
        end
    end
    always_ff @(posedge clk) begin
        if (rst) begin
            na <= '0; nb <= '0; ca <= '0; cb <= '0; load_a <= 1'b0; load_b <= 1'b0; en_a <= 1'b0; en_b <= 1'b0;
            flag_a <= 1'b0; flag_b <= 1'b0; pend_a <= 1'b0; pend_b <= 1'b0; mode <= '0;
        end else if (ss_w0 | ss_w1) begin
            if (ss_w0) begin ca <= ss_wdata[10:0]; cb <= ss_wdata[19:11]; na <= ss_wdata[29:20]; end
            if (ss_w1) begin
                nb <= ss_wdata[7:0]; load_a <= ss_wdata[22]; load_b <= ss_wdata[23]; en_a <= ss_wdata[24]; en_b <= ss_wdata[25];
                flag_a <= ss_wdata[26]; flag_b <= ss_wdata[27]; pend_a <= ss_wdata[28]; pend_b <= ss_wdata[29]; mode <= ss_wdata[31:30];
            end
        end else begin
            if (wr_data_raw) begin
                unique case (rt)
                    8'h24: na[9:2] <= din_q;
                    8'h25: na[1:0] <= din_q[1:0];
                    8'h26: nb <= din_q;
                    8'h27: begin
                        mode <= IS_2151 ? {din_q[7], 1'b0} : din_q[7:6];   // 2151: $14 bit 7 = CSM, stored without effect (docs/07 section 14), bit 6 unused
                        en_a <= din_q[2]; en_b <= din_q[3];
                        if (din_q[4]) flag_a <= 1'b0;
                        if (din_q[5]) flag_b <= 1'b0;
                        if (din_q[0] && !load_a) pend_a <= 1'b1;
                        if (din_q[1] && !load_b) pend_b <= 1'b1;
                        load_a <= din_q[0]; load_b <= din_q[1];
                    end
                    default: ;
                endcase
            end
            if (tim_cen) begin
                // timer A: one step per sample (probes timab, tim1023)
                if (load_a) begin
                    ca <= ca_n;
                    pend_a <= ca_n[10];
                    if (ca_n[10] && !clr_a_now && !(F_OPNA && fmask[0])) flag_a <= 1'b1;
                end
                // timer B: load at every step, count only at the step of the samples that are multiples of 16; flag on
                // the true overflow (255 -> 256), unlike timer A (measured: NB = 250 -> 6 steps)
                if (load_b) begin
                    if (pend_b) begin cb <= {1'b0, nb}; pend_b <= 1'b0; end
                    else if (tb16 == 4'd15) begin
                        cb <= cb + 9'd1;
                        if (cb >= 9'd255) begin if (!clr_b_now && !(F_OPNA && fmask[1])) flag_b <= 1'b1; pend_b <= 1'b1; end
                    end
                end
            end
            if (F_OPNA && fclr_a) flag_a <= 1'b0;                              // 2608: IRQ RESET or timer A mask written to 1 ($110)
            if (F_OPNA && fclr_b) flag_b <= 1'b0;
        end
    end
    // 2608 (docs/05 §2.3, 3.9, 4): $29 SCH (D7: 0 = three channels, key-on of channels 4-6 ignored [SOURCE]; the rest [UNKNOWN]) and
    // IRQ enables D4-D0 (ZERO, BRDY, EOS, TB, TA; 1 after reset); $110 (part 1 $10): IRQ RESET D7 (clears all flags, the masks do
    // not change) and masks D4-D0 (after reset ZERO, BRDY, EOS masked); [ASSUMED] a mask written to 1 also clears the stored
    // flag; a flag rises only if not masked; /IRQ = flag & EN of $29 (& ENABLE of $27 for the timers)
    always_ff @(posedge clk)
        if (rst) begin sch <= 1'b0; irq_en <= 5'b11111; fmask <= 5'b11100; fclr_a <= 1'b0; fclr_b <= 1'b0; fclr_e <= 1'b0; end
        else if (ss_w4) begin sch <= ss_wdata[0]; irq_en <= ss_wdata[5:1]; fmask <= ss_wdata[10:6]; end
        else begin
            fclr_a <= 1'b0; fclr_b <= 1'b0; fclr_e <= 1'b0;
            if (F_OPNA && wr_data_raw && !part_q && reg_latch == 8'h29) begin sch <= din_q[7]; irq_en <= din_q[4:0]; end
            if (F_OPNA && wr_data_raw && part_q && reg_latch == 8'h10) begin
                if (din_q[7]) begin fclr_a <= 1'b1; fclr_b <= 1'b1; fclr_e <= 1'b1; end
                else begin fmask <= din_q[4:0]; fclr_a <= din_q[0]; fclr_b <= din_q[1]; fclr_e <= din_q[2]; end
            end
        end
    // measured (probe clk): irq_n = ~(flag & enable); the enable is see-through on the registered bus (+0: $27 <- 05 with
    // the flag high lowers irq_n at the start of the cycle, $27 <- 01 raises it); the flag reset acts one clock later
    logic wr27_now, clr_a_q, clr_b_q;
    assign wr27_now = ~cs_q & ~wr_q & addr_q & (rt == 8'h27);
    // 2151: CT1/CT2 = $1B bits 6 and 7, written at the cen of the bus, cleared by reset (docs/07 section 4); zero in the other models
    logic [1:0] ct_q;
    always_ff @(posedge clk)
        if (rst) ct_q <= '0;
        else if (IS_2151 && ss_w4) ct_q <= ss_wdata[1:0];
        else if (IS_2151 && wr_data_raw && reg_latch == 8'h1B) ct_q <= din_q[7:6];
    assign ct1 = ct_q[0];
    assign ct2 = ct_q[1];
    always_ff @(posedge clk)
        if (ss_w2) begin clr_a_q <= ss_wdata[21]; clr_b_q <= ss_wdata[22]; end
        else begin clr_a_q <= wr27_now & din_q[4]; clr_b_q <= wr27_now & din_q[5]; end
    logic irq_a_eff, irq_b_eff;
    assign irq_a_eff = flag_a & ~clr_a_q & (wr27_now ? din_q[2] : en_a);
    assign irq_b_eff = flag_b & ~clr_b_q & (wr27_now ? din_q[3] : en_b);
    generate if (!IS_OPL) begin : g_s_irq
    assign irq_n = F_OPNA ? ~((irq_a_eff & irq_en[0]) | (irq_b_eff & irq_en[1]) | (pcmb_flag & irq_en[2])) : ~(irq_a_eff | irq_b_eff);
    end endgenerate

    // ---------------------------------------------------------------- FM section
    // complete internal save state: the FM section receives ss_addr[7:0] and the writes of its region; ss_rd_fm is the
    // piece read at the bank window
    logic [31:0] ss_rd_fm;
    logic [15:0] fm_l, fm_r;
    // fm_snd comes out of a port of rm_fm: it goes through a wire, which is left unconnected in the OPL models
    logic [15:0] fm_snd_i;
    generate if (!IS_OPL) begin : g_s_fm
    assign fm_snd = fm_snd_i;
    end endgenerate
    rm_fm #(.NCH(NCH_FM), .OUT_FULL(F_FMFULL), .CH_MASK(FM_CH_MASK), .HAS_DAC(F_DAC), .OPM(IS_2151)) u_fm(.clk(clk), .rst(rst), .cen_i(cen_i), .c0_i(cen_i & (cit == 4'd0)), .cutoff_raw(cutoff_raw), .tick(tick),
               .pulse_cen(eg_pulse), .fall_cen(eg_fall), .emit_cen(emit_cen), .lfo_cen(lfo_cen),
               .wr_i(wr_fm_i), .wr_addr(reg_latch), .wr_data(din_q), .wr_part(part_q), .ch3_mode(IS_2151 ? 1'b0 : (mode != 2'd0)),
               .ss_addr({IS_2151 & ss_addr[9], ss_addr[8:0]}), .ss_wdata(ss_wdata), .ss_we(ss_fm_we), .ss_rdata(ss_rd_fm), .fm_snd(fm_snd_i),
               .fm_l(fm_l), .fm_r(fm_r));

    // ---------------------------------------------------------------- SSG (rmYM2149, U = 4)
    // free-running divider (not cleared by reset, measured): SSG cen every 4 cen with /6, every 2 with /3, all of them
    // with /2
    // 3-bit counter cleared on the compare (probe ssgsw2): in steady state one cen in 4 / 2 / 1; on a prescaler change
    // it goes on until the compare or the wrap
    // 2610/2610B (8 MHz bus, no prescaler): the SSG has one enable every 4 bus cen like the 2203 but works in the unit
    // U = 8 (probes x3/x4 on the YM2610 reference: a tone of period 1 = one edge every 32 bus cen, output updated every
    // 16 cen; in the U = 4 unit of the 2203 they would be 16 and 16, and with an enable every 8 cen 32 and 32).
    // [ASSUMED] the 2608 (programmable prescaler) keeps the rule of the 2203. See the open point in docs/03-family.md.
    localparam bit F_SSG8 = (MODEL == "YM2610") || (MODEL == "YM2610B");
    logic [2:0] ssg_d, ssg_lim;
    initial ssg_d = 3'd0;
    assign ssg_lim = (T == 4'd2) ? 3'd0 : (T == 4'd3) ? 3'd1 : 3'd3;
    // the limit is that of the current prescaler (written at the bus cen, seen by the counter at the internal cen of
    // the same cen; at reset it goes back to /6 at once): probe ssgsw2, 96 transitions
    always_ff @(posedge clk)
        if (ss_w2) ssg_d <= ss_wdata[14:12];
        else if (cen_i) ssg_d <= (ssg_d == ssg_lim) ? 3'd0 : ssg_d + 3'd1;
    logic ssg_ph, ssg_en, ssg_cs_n;
    assign ssg_ph = (ssg_d == 3'd0);
    assign ssg_en = cen_i & ssg_ph;
    // bus to the SSG registered by one clock; the output ports are registered once more (measured: the written value
    // appears two clocks after the start of the bus cycle); registers written at the bus cen.
    // Pending write (probe io4, trace dbg_io4): re-applied at the cen_i of every cen (address already updated at the c0
    // of the same cen) up to and including the cen with cit == 1 (the cen after the start of the tick), in all three
    // prescaler modes (probe pendw2: window 1,6,5,4,3,2 at /6, 1,3,2 at /3, 1,2 at /2 for cit 0.. after the data).
    // Only with an address in $00-$0F.
    logic ssg_pend_clr, ssg_pend_ok, ssg_pend_addr_v;
    assign ssg_pend_clr = (cit == 4'd1);
    assign ssg_pend_ok  = 1'b1;          // any page: the low nibble counts (probe r13w, variant 2)
    // address write in progress (registered bus) with data in the SSG page: the port shows the pending data on the
    // register so addressed already two clocks after the start of the cycle (dbg_io4b)
    // the SSG lives in part 0 only (A1 = 0): on the two-part models $00-$0F of part 1 are the ADPCM-A (measured on the
    // YM2610 reference, a3: a write of ACL/ATL must not touch the SSG); with three channels part_q is always 0
    assign ssg_pend_addr_v = ~cs_q & ~wr_q & ~addr_q & ~part_q;
    assign ssg_cs_n = ~(~cs_q & addr_q & ~part_q & (reg_latch[7:4] == 4'd0));
    logic [7:0] ssg_dout; logic [31:0] ss_rd_ssg;
    logic [7:0] ioa_w, iob_w; logic oea_w, oeb_w;
    // cleared at the first clock with rst = 1 (probe rstwin, variant 5)
    always_ff @(posedge clk)
        if (rst) begin ioa_out <= '0; iob_out <= '0; ioa_oe <= 1'b0; iob_oe <= 1'b0; end
        else begin
            ioa_out <= ss_w3 ? ss_wdata[23:16] : ioa_w; iob_out <= ss_w3 ? ss_wdata[31:24] : iob_w;
            ioa_oe <= ss_w2 ? ss_wdata[28] : oea_w;   iob_oe <= ss_w2 ? ss_wdata[29] : oeb_w;
        end
    generate if (SSG_ON) begin : g_ssg
    rmYM2149 #(.STANDALONE(0)) u_ssg(
        .clk(clk), .rst_n(~rst), .clk_en(ssg_en), .bus_en(cen), .reg_en(cen), .pend_en(cen_i), .pend_clr(ssg_pend_clr), .pend_ok(ssg_pend_ok),
        .pend_addr_v(ssg_pend_addr_v), .pend_addr(din_q[3:0]),
        .pend_keep(~cs_q & ~wr_q), .pend_ld(wr_data_raw & (reg_latch[7:4] != 4'd0)),
        .addr(reg_latch[3:0]), .cs_n(ssg_cs_n), .wr_n(wr_q), .din(din_q),
        .sel(1'b1), .unit(F_SSG8 ? 2'd1 : 2'd0), .dout(ssg_dout), .sound(psg_snd), .a(psg_a), .b(psg_b), .c(psg_c),
        .lvl_a(psg_lvl_a), .lvl_b(psg_lvl_b), .lvl_c(psg_lvl_c), .sample(),
        .ioa_in(ioa_in), .ioa_out(ioa_w), .ioa_oe(oea_w), .iob_in(iob_in), .iob_out(iob_w), .iob_oe(oeb_w),
        .ss_addr(ss_addr[3:0]), .ss_wdata(ss_wdata), .ss_we(ss_ssg_we), .ss_rdata(ss_rd_ssg));
    end else begin : g_nossg
        assign ssg_dout = 8'h00; assign ss_rd_ssg = 32'd0; assign psg_snd = '0; assign psg_a = '0; assign psg_b = '0; assign psg_c = '0;
        assign psg_lvl_a = '0; assign psg_lvl_b = '0; assign psg_lvl_c = '0;
        assign ioa_w = '0; assign iob_w = '0; assign oea_w = 1'b0; assign oeb_w = 1'b0;
    end endgenerate

    // ---------------------------------------------------------------- ADPCM-A (rm_adpcma, docs/04)
    logic signed [15:0] pcma_l, pcma_r; logic [5:0] pcma_flags;
    generate if (F_ADPCM_A) begin : g_adpcma
        // 2608: the same block is the rhythm section (RHYTHM: registers in part 0, start and end from the rhy_* ports, docs/05 §10)
        rm_adpcma #(.RHYTHM(F_OPNA)) u_adpcma(.clk(clk), .rst(rst), .cen_i(cen_i), .tick(tick), .cit(cit),
            .wr_i(wr_data_i), .wr_addr(reg_latch), .wr_data(din_q), .wr_part(part_q),
            .rom_addr(adpcma_addr), .rom_bank(adpcma_bank), .rom_roe_n(adpcma_roe_n), .rom_data(adpcma_data),
            .out_l(pcma_l), .out_r(pcma_r), .flags(pcma_flags), .rhy_start(rhy_start), .rhy_end(rhy_end),
            .ss_addr(ss_addr[5:0]), .ss_wdata(ss_wdata), .ss_we(ss_pa_we), .ss_rdata(ss_rd_pa));
    end else begin : g_noadpcma
        assign adpcma_addr = '0; assign adpcma_bank = '0; assign adpcma_roe_n = 1'b1; assign pcma_l = '0; assign pcma_r = '0; assign pcma_flags = '0; assign ss_rd_pa = '0;
    end endgenerate
    // ---------------------------------------------------------------- ADPCM-B (rm_adpcmb, docs/04 §3)
    logic signed [15:0] pcmb_l, pcmb_r; logic pcmb_flag, pcmb_busy;
    generate if (F_ADPCM_B) begin : g_adpcmb
        // the ADPCM-B registers count from the bus cen (wr_data_raw): the level is applied to the output without a
        // register, and one clock of delay would be visible (probe b4, write of $1B on the sample boundary)
        rm_adpcmb #(.OPNA(F_OPNA)) u_adpcmb(.clk(clk), .rst(rst), .cen_i(cen_i), .tick(tick), .cit(cit),
            .wr_i(wr_data_raw), .wr_addr(reg_latch), .wr_data(din_q), .wr_part(part_q),
            .rom_addr(adpcmb_addr), .rom_roe_n(adpcmb_roe_n), .rom_data(adpcmb_data),
            .out_l(pcmb_l), .out_r(pcmb_r), .flag(pcmb_flag), .ext_mask(fmask[2]), .ext_clr(fclr_e), .pcm_busy(pcmb_busy),
            .ss_addr(ss_addr[3:0]), .ss_wdata(ss_wdata), .ss_we(ss_pb_we), .ss_rdata(ss_rd_pb));
    end else begin : g_noadpcmb
        assign adpcmb_addr = '0; assign adpcmb_roe_n = 1'b1; assign pcmb_l = '0; assign pcmb_r = '0; assign pcmb_flag = 1'b0; assign pcmb_busy = 1'b0; assign ss_rd_pb = '0;
        logic unused_adpcmb; assign unused_adpcmb = ^adpcmb_data;
    end endgenerate

    // ---------------------------------------------------------------- outputs: dout, snd
    // read: addr 0 = status 0 (busy, timer flags); addr 1 = SSG register; on the models with ADPCM addr 2 = status 1
    // (bit 7 flag of the ADPCM-B, bits 5-0 end flags of the ADPCM-A)
    logic [7:0] dout_r, st_rd;
    // 2608 (docs/05 §4): status 1 (A1 = 1, A0 = 0) = BUSY, -, PCM BUSY, ZERO, BRDY, EOS, FLAG B, FLAG A; ZERO and BRDY [OPEN] at 0
    assign st_rd = (F_OPNA && addr == 2'b10) ? {busy, 1'b0, pcmb_busy, 2'b0, pcmb_flag, flag_b, flag_a} :
                   (F_ADPCM_A && addr == 2'b10) ? {pcmb_flag, 1'b0, pcma_flags} : (addr[0] && !IS_2151) ? ssg_dout : {busy, 5'b0, flag_b, flag_a};   // 2151: status with A0 = 0 and 1 (docs/07 section 4)
    always_ff @(posedge clk) dout_r <= ss_w3 ? ss_wdata[15:8] : st_rd;
    generate if (!IS_OPL) begin : g_s_dout
    assign dout = cs_n ? 8'h00 : dout_r;
    end endgenerate
    // the SSG (psg_snd on 12 bits, datasheet table) enters snd as psg << 3: the same full scale as a 10-bit psg << 5
    // (1023 << 5 = 32736, 4095 << 3 = 32760)
    assign snd = fm_snd + {1'b0, psg_snd, 3'b0};
    // stereo: the SSG enters both sides equally (measured on the YM2610 reference as psg << 5 on 10 bits, here << 3 on 12
    // bits, same scale), in the same clock in which it changes (probes x1/x2: o_psg 127 -> L 4064 in the same clock;
    // the gap of x1 was the SSG clock, above); the ADPCM-A is summed on 16 bits with wrap-around (measured, a4)
    // 2608: the SSG comes out of its own analog pin (ANALOG OUT), not of OPO with the FM, rhythm and ADPCM [SOURCE docs/05 §7.1]: it stays on psg_snd
    generate if (!IS_OPL) begin : g_s_lr
    assign snd_left  = F_STEREO ? fm_l + (F_OPNA ? 16'd0 : {1'b0, psg_snd, 3'b0}) + pcma_l + pcmb_l : snd;
    assign snd_right = F_STEREO ? fm_r + (F_OPNA ? 16'd0 : {1'b0, psg_snd, 3'b0}) + pcma_r + pcmb_r : snd;
    end endgenerate

    // ---------------------------------------------------------------- save state: registers of the top and read
    logic [31:0] ss_top_w0, ss_top_w1, ss_top_w2, ss_top_w3, ss_top_w4, ss_rd_top_q;
    logic [2:0]  ss_reg_q, ss_reg_q2;
    assign ss_top_w0 = {pre_b, pre_a, na, cb, ca};
    assign ss_top_w1 = {mode, pend_b, pend_a, flag_b, flag_a, en_b, en_a, load_b, load_a, busy, bt[4:0], reg_latch, nb};
    assign ss_top_w2 = {part_q, tick[4], iob_oe, ioa_oe, cen_i, addr_q, wr_q, cs_q, rst_q, clr_b_q, clr_a_q, p27_d, p27_v, p27_arm,
                        pu_done, smp_r, ssg_d, tick[3:0], cit, tb16};
    assign ss_top_w3 = {iob_out, ioa_out, dout_r, din_q};
    assign ss_top_w4 = F_OPNA ? {21'b0, fmask, irq_en, sch} : IS_2151 ? {28'd0, q1, bt[5], ct_q} : 32'd0;
    generate if (!IS_OPL) begin : g_s_ss
    always_ff @(posedge clk) begin
        unique case (ss_addr[2:0])
            3'd0: ss_rd_top_q <= ss_top_w0;
            3'd1: ss_rd_top_q <= ss_top_w1;
            3'd2: ss_rd_top_q <= ss_top_w2;
            3'd3: ss_rd_top_q <= ss_top_w3;
            3'd4: ss_rd_top_q <= ss_top_w4;
            default: ss_rd_top_q <= 32'd0;
        endcase
        // the ADPCM-A reads in 2 clocks: the choice of the region is delayed by one more clock (ss_rdata is valid 3 clocks after ss_addr)
        ss_reg_q <= (!ss_addr[9] || (IS_2151 && ss_addr[8:7] == 2'b01)) ? 3'd0 : (ss_addr[8:4] == 5'd0) ? 3'd1 : (ss_addr[8:4] == 5'd2 && !ss_addr[3]) ? 3'd2 :
                    (ss_addr[8:4] == 5'd3) ? 3'd3 : (ss_addr[8:6] == 3'd1) ? 3'd4 : 3'd7;
        ss_reg_q2 <= ss_reg_q;
        if (!HAS_SS) ss_rdata <= 32'd0;
        else unique case (ss_reg_q2)
            3'd0: ss_rdata <= ss_rd_fm;
            3'd1: ss_rdata <= ss_rd_ssg;
            3'd2: ss_rdata <= ss_rd_top_q;
            3'd3: ss_rdata <= ss_rd_pb;
            3'd4: ss_rdata <= ss_rd_pa;
            default: ss_rdata <= 32'd0;
        endcase
    end
    end endgenerate

    // ---------------------------------------------------------------- OPL models (YM3812, YM3526): the whole section is in rm_opl
    // (rmYM2203_opl.sv, docs/08-opl-sources.md, 09-opl-behaviour.md, 10-opl-design.md). This block drives the outputs; the rest of
    // this file drives none of them any more and synthesis removes it
    generate if (IS_OPL) begin : g_opl
        logic [7:0] opl_dout; logic opl_irq_n, opl_smp; logic [15:0] opl_snd; logic [31:0] opl_ss;
        rm_opl #(.OPL2(MODEL == "YM3812"), .HAS_SS(HAS_SS), .HAS_VOL(HAS_VOL)) u_opl(.clk(clk), .rst(rst), .cen(cen), .din(din), .a0(addr[0]),
            .cs_n(cs_n), .wr_n(wr_n), .dout(opl_dout), .irq_n(opl_irq_n), .snd(opl_snd), .sample(opl_smp), .ch_vol(ch_vol),
            .ss_addr(ss_addr), .ss_wdata(ss_wdata), .ss_we(ss_we), .ss_rdata(opl_ss));
        // no savestate write reaches the registers of this file: in the OPL models they stay constant and synthesis removes
        // all of them, the outputs of the I/O ports included (the OPL has none)
        assign ss_we_i    = 1'b0;
        assign snd_sample = opl_smp;
        assign irq_n      = opl_irq_n;
        assign fm_snd     = opl_snd;
        always_ff @(posedge clk) ss_rdata <= HAS_SS ? opl_ss : 32'd0;
        assign dout       = opl_dout;
        assign snd_left   = snd;
        assign snd_right  = snd;
    end endgenerate
endmodule
`default_nettype wire
