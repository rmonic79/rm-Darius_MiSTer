/*  This file is part of Darius_MiSTer.

    Darius_MiSTer is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    Darius_MiSTer is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with Darius_MiSTer.  If not, see <http://www.gnu.org/licenses/>.

    Author: Umberto Parisi (rmonic79)
    Version: 1.0
    Date: 2026

*/

// darius_audio_z80 — Audio subsystem.
// Z80 #1 (main audio): YM2203 ×2 + PC060HA slave + ROM bank-switched.
// Z80 #2 (ADPCM): MSM5205 ADPCM, ROM-only (no RAM).
// Memory maps and I/O for communication with the Main CPU via PC060HA.
//
// MAME memory maps:
//   Z80 #1: 0000-3FFF ROM (fixed), 4000-7FFF ROM (banked, 4×16KB),
//           8000-8FFF RAM (4KB), 9000-9001 YM2203#1, A000-A001 YM2203#2,
//           B000 PC060HA port_w, B001 PC060HA comm R/W,
//           C000/C400/C800/CC00/D000 pan regs, D400 ADPCM cmd, DC00 bank switch
//   Z80 #2: 0000-FFFF ROM (flat, no RAM), I/O port 00 = ADPCM command from Z80#1

module darius_audio_z80 (
	input  wire        clk,          // 48 MHz system clock
	input  wire        reset,
	input  wire        pause,        // halt Z80+YM when high (keeps sync with main)
	input  wire  [1:0] clk_sel,      // 00=4MHz, 01=8MHz, 10=2MHz, 11=1MHz

	// ROM download (ioctl) — writes the Z80 ROMs to DDR3 during the MRA load
	input  wire        ioctl_download,
	input  wire        ioctl_wr,
	input  wire [26:0] ioctl_addr,
	input  wire [15:0] ioctl_dout,
	output wire        ioctl_wait,    // HPS stall while the DDR3 write is pending

	// DDRAM HPS (passthrough from the top, adapter instantiated in here)
	input  wire        DDRAM_BUSY,
	output wire  [7:0] DDRAM_BURSTCNT,
	output wire [28:0] DDRAM_ADDR,
	input  wire [63:0] DDRAM_DOUT,
	input  wire        DDRAM_DOUT_READY,
	output wire        DDRAM_RD,
	output wire [63:0] DDRAM_DIN,
	output wire  [7:0] DDRAM_BE,
	output wire        DDRAM_WE,

	// PC060HA sound side — directly to/from PC060HA
	output wire        snd_cs,        // CS active during B000-B001 access
	output wire        snd_addr,      // 0=port (B000), 1=comm (B001)
	output wire        snd_wr,
	output wire        snd_rd,
	output wire  [7:0] snd_wdata,
	input  wire  [7:0] snd_rdata,
	input  wire        snd_nmi_n,     // NMI from PC060HA (active low)
	input  wire        snd_reset_in,  // reset from PC060HA

	// Audio output
	output reg signed [15:0] audio_l,
	output reg signed [15:0] audio_r,

	// =====================================================================
	// [SS-HOOK] Savestate — the only hook points of the audio module.
	// Removal: delete this port block and the [SS-HOOK] points below;
	// in the top: ss_zram_we/addr/wdata = ss_zram_cpu_*, ss_amisc_ld = 0.
	// The chips (rmZ80, rmYM2203, rmMSM5205) have the savestate inside: their ports arrive here.
	// =====================================================================
	output wire        ss_zram_cpu_we,    // CPU side of the ZRAM write port
	output wire [11:0] ss_zram_cpu_addr,
	output wire  [7:0] ss_zram_cpu_wdata,
	input  wire        ss_zram_we,        // RAM side (interposed by the top)
	input  wire [11:0] ss_zram_addr,
	input  wire  [7:0] ss_zram_wdata,
	output wire  [7:0] ss_zram_q,
	input  wire        ss_amisc_ld,       // load misc registers (restore only)
	input  wire [56:0] ss_amisc_in,
	output wire [56:0] ss_amisc_out,
	// [SS-HOOK] Phase B: internal savestate of the two rmYM2203 and the rmMSM5205 (ss_chip_slave slaves in the top).
	// The transfer happens with the chips stopped: their cen is gated by the pause (clean pause).
	input  wire  [9:0] ss_ym1_ssaddr,
	input  wire [31:0] ss_ym1_sswdata,
	input  wire        ss_ym1_sswe,
	output wire [31:0] ss_ym1_ssrdata,
	input  wire  [9:0] ss_ym2_ssaddr,
	input  wire [31:0] ss_ym2_sswdata,
	input  wire        ss_ym2_sswe,
	output wire [31:0] ss_ym2_ssrdata,
	input  wire  [1:0] ss_msm_ssaddr,
	input  wire [31:0] ss_msm_sswdata,
	input  wire        ss_msm_sswe,
	output wire [31:0] ss_msm_ssrdata,
	// [SS-HOOK] Phase C: state of the two rmZ80 CPUs (274 bits, parallel savestate, rmZ80 docs/07 §4).
	// The top's section stays 358 bits wide: rmZ80 uses the low 274 of them, the other 84 are output as 0.
	// SS removal: adaptor in the top idle -> sswr=0 = transparent.
	input  wire [357:0] ss_z80a_ssin,
	output wire [357:0] ss_z80a_ssout,
	input  wire         ss_z80a_sswr,
	input  wire [357:0] ss_z80b_ssin,
	output wire [357:0] ss_z80b_ssout,
	input  wire         ss_z80b_sswr,
	// OSD mixer gain: 9 4-bit selectors (sel=0 Default -> mixer unchanged)
	input  wire [3:0]  mix_sel_fm0, mix_sel_fm1,
	input  wire [3:0]  mix_sel_p0a, mix_sel_p0b, mix_sel_p0c,
	input  wire [3:0]  mix_sel_p1a, mix_sel_p1b, mix_sel_p1c,
	input  wire [3:0]  mix_sel_msm,
	// [SS-HOOK] pulse at the end of restore: clears the phases of the audio clock-enables
	// (ce_cnt/msm_ce_cnt) -> deterministic restart. At 0 = transparent.
	input  wire        ss_restore_release
);

// =====================================================================
// Clock enable: selectable Z80 speed from 48 MHz (02/11: clk_sys 96 -> 48, dividers halved)
// =====================================================================
reg [6:0] ce_cnt;
reg [6:0] ce_div;

always @(*) case (clk_sel)
	2'd0: ce_div = 7'd12;   // 48/12 = 4 MHz (original)
	2'd1: ce_div = 7'd6;    // 48/6  = 8 MHz
	2'd2: ce_div = 7'd24;   // 48/24 = 2 MHz
	2'd3: ce_div = 7'd48;   // 48/48 = 1 MHz
endcase

wire ce_4m_raw   = (ce_cnt == ce_div - 7'd1);
wire ce_4m_n_raw = (ce_cnt == (ce_div >> 1) - 7'd1);
wire ce_4m   = ce_4m_raw   & ~pause;
// The two rmYM2203 run on ce_4m: stopped in pause, as their savestate requires.
// rmZ80 advances by HALF a T-state per cen (rmZ80 docs/02 §8, docs/07 §3): two pulses per T-state,
// equally spaced: ce_4m_n (middle) + ce_4m (end). With ce_div = 12 they fall 6 clocks apart
// (rmZ80 contract: minimum 2). The rest of the module (YM, NMI) stays on ce_4m, the T-state rhythm.
wire ce_z80 = (ce_4m_raw | ce_4m_n_raw) & ~pause;

// State of the two rmZ80 (parallel savestate): declared here because the counter reads the Z80B's phase.
wire [273:0] ss_z80a_ss_lo, ss_z80b_ss_lo;
assign ss_z80a_ssout = {84'd0, ss_z80a_ss_lo};
assign ss_z80b_ssout = {84'd0, ss_z80b_ss_lo};
wire z80b_fase = ss_z80b_ss_lo[273];   // half of the Z80B's T-state: 0 = A, 1 = B (rmZ80 docs/06 §5)

// Counter as in Kaneko (DJ Boy Template.sv, ce_z80x2): STOPPED in pause, so that on resume
// the pulse held back by the pause arrives and the CPUs do not slip by half a T-state relative to the YM.
// From the Z80B, reset only by the global reset, this always holds: phase A <-> counter 0..5 (next pulse ce_4m_n), phase B <->
// 6..11 (next ce_4m). [SS-HOOK] On release of the savestate pause (CPUs still paused) the
// counter is put back in the right half for the restored phase: 0 with A, ce_div/2 with B.
always @(posedge clk) begin
	if (reset)
		ce_cnt <= 0;
	else if (ss_restore_release)
		ce_cnt <= z80b_fase ? (ce_div >> 1) : 7'd0;
	else if (~pause)
		ce_cnt <= ce_4m_raw ? 7'd0 : ce_cnt + 7'd1;
end

// =====================================================================
// Audio ROM in DDR3 (Phase 1 refactoring — Darius2/Sorgelig pattern).
// ioctl download -> adapter write port; Z80 fetch -> read port with a
// wait_n stall (req/ack toggle). 8-byte cache + prefetch in the adapter: sequential
// code almost always runs as a hit, jumps cost ~10-20 clk @96MHz,
// well within the 4MHz Z80 cycle (24 clk). Frees ~128KB of M10K.
//
// DDR3 map (byte addr, the 0x30000000 offset is added by the adapter):
//   0x000000-0x00FFFF: Z80A ROM (64KB, bank-switched on the Z80 side)
//   0x010000-0x01FFFF: Z80B ROM (64KB flat)
// =====================================================================
localparam [26:0] Z80A_ROM_BASE = 27'h1C8000;
localparam [26:0] Z80B_ROM_BASE = 27'h1D8000;

wire z80a_rom_dl = ioctl_download && ioctl_wr &&
                   (ioctl_addr >= Z80A_ROM_BASE) && (ioctl_addr < Z80B_ROM_BASE);
wire z80b_rom_dl = ioctl_download && ioctl_wr &&
                   (ioctl_addr >= Z80B_ROM_BASE) && (ioctl_addr < (Z80B_ROM_BASE + 27'h10000));

// Write side: word write (WIDE=1) at the ROM's DDR3 offset
reg         ddr_we_req = 0;
wire        ddr_we_ack;
reg  [27:0] ddr_wraddr;
reg  [15:0] ddr_wdata;

wire [16:0] z80a_rom_dl_off = ioctl_addr - Z80A_ROM_BASE;
wire [16:0] z80b_rom_dl_off = ioctl_addr - Z80B_ROM_BASE;

// Edge detect on ioctl_wr (Darius2 pattern): 1 toggle per word written.
// Only Z80#1 (music) goes to DDR3; Z80#2 (FX) goes to BRAM (block below).
reg ioctl_wr_prev = 1'b0;
always @(posedge clk) begin
	ioctl_wr_prev <= ioctl_wr;
	if (ioctl_wr && !ioctl_wr_prev && z80a_rom_dl) begin
		ddr_wraddr <= {12'd0, z80a_rom_dl_off[15:0]};
		ddr_wdata  <= ioctl_dout;
		ddr_we_req <= ~ddr_we_req;
	end
end
assign ioctl_wait = (ddr_we_req != ddr_we_ack);

wire [7:0] z80a_rom_q;   // from the adapter's read port 1 (music, stays in DDR3)

// =====================================================================
// Z80 #2 ROM (FX/ADPCM) in M10K BRAM — moved OUT of DDR3 to
// remove the DDR3 contention (video+audio+savestate): fixed latency, no
// wait, the ADPCM sample feed no longer glitches under load. 64KB flat.
// Download: ioctl writes words (16b) -> 2 bytes in BRAM. Runtime: byte read.
// =====================================================================
(* ramstyle = "M10K,no_rw_check" *) reg [7:0] z80b_rom_lo [0:32767];
(* ramstyle = "M10K,no_rw_check" *) reg [7:0] z80b_rom_hi [0:32767];
wire [14:0] z80b_rom_dl_word = z80b_rom_dl_off[15:1];   // word index 0..32767
always @(posedge clk) begin
	if (ioctl_wr && !ioctl_wr_prev && z80b_rom_dl) begin
		z80b_rom_lo[z80b_rom_dl_word] <= ioctl_dout[7:0];
		z80b_rom_hi[z80b_rom_dl_word] <= ioctl_dout[15:8];
	end
end
reg  [7:0] z80b_rom_q;   // BRAM read (registered, 1 clk latency)
always @(posedge clk)
	z80b_rom_q <= z80b_addr[0] ? z80b_rom_hi[z80b_addr[15:1]]
	                           : z80b_rom_lo[z80b_addr[15:1]];

// =====================================================================
// Z80 #1 — Main audio CPU
// =====================================================================
wire [15:0] z80a_addr;
wire  [7:0] z80a_dout;
reg   [7:0] z80a_din;
wire        z80a_mreq_n, z80a_rd_n, z80a_wr_n;
wire        z80a_rfsh_n;
wire        z80a_wait_n;         // stall on a pending DDR3 ROM fetch (assigned below)

// Forward declaration for YM2203 IRQ
wire       ym1_irq_n;

// PC060HA NMI: active low, directly from PC060HA.
// The Z80 re-arms the NMI edge-detect only if it sees nmi_n HIGH on a cen
// (rmZ80 docs/04 §4, nmi_lvl at the previous cen). Between the Z80's ack (snd_full->0,
// nmi_n rises) and the next 68k command (nmi_n falls) the high window
// can last <12 clk (68k on a /6 grid, back-to-back PAN+SE commands):
// window missed -> edge of the following command never seen -> music command lost
// (phrase/instrument never started). Everything is derived from the same 48MHz ->
// deterministic race -> the same phrases are always missing. Fix mirroring
// msm_nmi_hold: every high phase captured at full clk and presented for at least
// one ce_4m tick before showing the low (+1 tick of
// NMI latency, 250ns, irrelevant). No spurious edge: it fires only if
// snd_nmi_n is really low (command pending).
// ce_4m is one of the two ce_z80, so the high stays visible for at least one cen.
reg nmi_rearm_pend;
always @(posedge clk) begin
	if (z80a_reset)     nmi_rearm_pend <= 1'b0;
	else if (snd_nmi_n) nmi_rearm_pend <= 1'b1;
	else if (ce_4m)     nmi_rearm_pend <= 1'b0;
end
wire z80a_nmi_n = snd_nmi_n | nmi_rearm_pend;

// YM2203 #1 IRQ → Z80 #1 INT
wire z80a_int_n = ym1_irq_n;

// Z80 #1 reset: global reset OR PC060HA sub-reset (MAME: only main audio CPU)
wire z80a_reset = reset | snd_reset_in;

// rmZ80 (rmZ80 1.0, github.com/rmonic79/rmZ80): cen = ce_z80, two pulses per T-state.
// Reset active high and asynchronous (rmZ80 docs/07 §3); busreq_n at 1 (no bus request).
// Savestate: ss_load = the adaptor's sswr, with the CPUs stopped (savestate pause: cen = 0 before and after).
rmZ80 z80_audio (
	.clk      (clk),
	.cen      (ce_z80),
	.rst      (z80a_reset),
	.addr     (z80a_addr),
	.data_in  (z80a_din),
	.data_out (z80a_dout),
	.data_oe  (),
	.mreq_n   (z80a_mreq_n),
	.iorq_n   (),
	.rd_n     (z80a_rd_n),
	.wr_n     (z80a_wr_n),
	.rfsh_n   (z80a_rfsh_n),
	.m1_n     (),
	.halt_n   (),
	.wait_n   (z80a_wait_n),
	.busreq_n (1'b1),
	.busack_n (),
	.int_n    (z80a_int_n),
	.nmi_n    (z80a_nmi_n),
	.ss_load  (ss_z80a_sswr),
	.ss_din   (ss_z80a_ssin[273:0]),
	.ss_dout  (ss_z80a_ss_lo)
);

// --- Bank switch register ---
reg [1:0] audio_bank;
always @(posedge clk) begin
	if (reset)
		audio_bank <= 2'd0;
	else if (ss_amisc_ld)   // [SS-HOOK]
		audio_bank <= ss_amisc_in[55:54];
	else if (!z80a_mreq_n && !z80a_wr_n && z80a_rfsh_n && z80a_addr == 16'hDC00)
		audio_bank <= z80a_dout[1:0];
end

// --- ADPCM command register (Z80#1 → Z80#2) ---
reg [7:0] adpcm_cmd;
wire      z80b_reads_cmd;  // forward declaration

always @(posedge clk) begin
	if (reset)
		adpcm_cmd <= 8'd0;
	else if (ss_amisc_ld)   // [SS-HOOK]
		adpcm_cmd <= ss_amisc_in[53:46];
	else if (!z80a_mreq_n && !z80a_wr_n && z80a_rfsh_n && z80a_addr == 16'hD400)
		adpcm_cmd <= z80a_dout;
end

// --- Pan registers (stub — just capture, no routing yet) ---
reg [7:0] pan_fm0, pan_fm1, pan_psg0, pan_psg1, pan_da;
always @(posedge clk) begin
	if (reset) begin
		pan_fm0 <= 8'h80; pan_fm1 <= 8'h80;
		pan_psg0 <= 8'h80; pan_psg1 <= 8'h80; pan_da <= 8'h88;  // nibble L=8, R=8 (centered)
	end else if (ss_amisc_ld) begin   // [SS-HOOK]
		pan_fm0  <= ss_amisc_in[45:38];
		pan_fm1  <= ss_amisc_in[37:30];
		pan_psg0 <= ss_amisc_in[29:22];
		pan_psg1 <= ss_amisc_in[21:14];
		pan_da   <= ss_amisc_in[13:6];
	end else if (!z80a_mreq_n && !z80a_wr_n && z80a_rfsh_n) begin
		case (z80a_addr)
			16'hC000: pan_fm0  <= z80a_dout;
			16'hC400: pan_fm1  <= z80a_dout;
			16'hC800: pan_psg0 <= z80a_dout;
			16'hCC00: pan_psg1 <= z80a_dout;
			16'hD000: pan_da   <= z80a_dout;
		endcase
	end
end

// --- Z80 #1 RAM (4KB) ---
reg  [7:0] z80a_ram [0:4095];
reg  [7:0] z80a_ram_q;
wire       z80a_ram_sel = !z80a_mreq_n && (z80a_addr[15:12] == 4'h8);

// [SS-HOOK] ZRAM write port exposed to the top (idle: straight wire from the top).
// & ~pause: a write strobe frozen as the pause comes down would rewrite the RAM
// just restored -> corrupted music driver -> music does not restart on
// restore. Fix taken verbatim from NS/BW (ns_audio_z80.sv:214, is_ram & mem_wr & ~pause).
assign ss_zram_cpu_we    = z80a_ram_sel && !z80a_wr_n && ~pause;
assign ss_zram_cpu_addr  = z80a_addr[11:0];
assign ss_zram_cpu_wdata = z80a_dout;
assign ss_zram_q         = z80a_ram_q;

always @(posedge clk) begin
	if (ss_zram_we)
		z80a_ram[ss_zram_addr] <= ss_zram_wdata;
	z80a_ram_q <= z80a_ram[ss_zram_addr];
end

// --- Z80 #1 ROM read (DDR3, wait_n stall with req/ack toggle) ---
wire z80a_rom_sel = !z80a_mreq_n && !z80a_rd_n && z80a_rfsh_n && (z80a_addr < 16'h8000);
wire [15:0] z80a_rom_addr_calc = (z80a_addr < 16'h4000) ? z80a_addr : {audio_bank, z80a_addr[13:0]};

reg         z80a_rd_req = 0;
wire        z80a_rd_ack;
reg  [15:0] z80a_rom_addr_lat;
reg         z80a_rom_sel_prev;
always @(posedge clk) begin
	if (reset) begin
		z80a_rd_req       <= 1'b0;
		z80a_rom_sel_prev <= 1'b0;
		z80a_rom_addr_lat <= 16'd0;
	end else begin
		z80a_rom_sel_prev <= z80a_rom_sel;
		if (z80a_rom_sel && !z80a_rom_sel_prev) begin
			z80a_rom_addr_lat <= z80a_rom_addr_calc;
			z80a_rd_req       <= ~z80a_rd_req;
		end
	end
end

// --- Z80 #1 address decode — PC060HA (B000=port, B001=comm) ---
wire z80a_pc060_sel = !z80a_mreq_n && z80a_rfsh_n &&
                      (z80a_addr == 16'hB000 || z80a_addr == 16'hB001);

assign snd_cs    = z80a_pc060_sel;
assign snd_addr  = z80a_addr[0];
assign snd_wr    = z80a_pc060_sel && !z80a_wr_n;
assign snd_rd    = z80a_pc060_sel && !z80a_rd_n;
assign snd_wdata = z80a_dout;

// --- Z80 #1 YM2203 x2 (rmYM2203) ---
wire z80a_ym1_sel = !z80a_mreq_n && z80a_rfsh_n && (z80a_addr[15:1] == 15'h4800);  // 9000-9001
wire z80a_ym2_sel = !z80a_mreq_n && z80a_rfsh_n && (z80a_addr[15:1] == 15'h5000);  // A000-A001
wire z80a_ym_sel  = z80a_ym1_sel | z80a_ym2_sel;

// [FIX crackle] The Z80 holds wr_n low from T2A to the end of T3A (rmZ80 docs/02 §4):
// three half T-states, hence one or two ce_4m. The chip (write = !cs & !wr, latches on
// ce_4m) can see the same write 2 times -> under load the 2nd tick captures
// a bus in transition -> corrupted YM register -> crackle.
// FIX: block the SECOND view. The Z80 data is already stable in T2 (registered
// by the Z80 on the same cen). ym_wr_seen arms AFTER the chip has latched the
// write at the 1st ce_4m; from then on it masks wr_n towards the chip until the
// Z80 releases it. The chip latches only once, with stable data.
reg ym_wr_seen;
always @(posedge clk) begin
	if (reset)
		ym_wr_seen <= 1'b0;
	else if (z80a_wr_n)                       // Z80 has released wr -> re-arm
		ym_wr_seen <= 1'b0;
	else if (ce_4m & z80a_ym_sel & ~z80a_wr_n) // the chip has just latched -> block the 2nd tick
		ym_wr_seen <= 1'b1;
end
// wr_n towards the chip: after the 1st view -> high (the 2nd tick is not latched).
wire z80a_ym_wr_n = z80a_wr_n | ym_wr_seen;

// Darius PSG levels: the 32 values measured on MAME's output (06/11/2026, bench
// MiSTer_Utility/Audio_Compare, volume and envelope sweep), scale 255 = full volume.
// They apply to the exact D/A step that rmYM2203 gives on psg_lvl_* (0..31, 0 = mixer
// low, fixed volume L -> 2L+1): the output is the one of version 1.9, value by value.
function automatic [7:0] psg_lvl_mame;
	input [4:0] lvl;
	case (lvl)
		5'd0:  psg_lvl_mame = 8'd0;    5'd1:  psg_lvl_mame = 8'd0;
		5'd2:  psg_lvl_mame = 8'd1;    5'd3:  psg_lvl_mame = 8'd2;
		5'd4:  psg_lvl_mame = 8'd3;    5'd5:  psg_lvl_mame = 8'd3;
		5'd6:  psg_lvl_mame = 8'd4;    5'd7:  psg_lvl_mame = 8'd5;
		5'd8:  psg_lvl_mame = 8'd6;    5'd9:  psg_lvl_mame = 8'd7;
		5'd10: psg_lvl_mame = 8'd8;    5'd11: psg_lvl_mame = 8'd9;
		5'd12: psg_lvl_mame = 8'd11;   5'd13: psg_lvl_mame = 8'd13;
		5'd14: psg_lvl_mame = 8'd15;   5'd15: psg_lvl_mame = 8'd17;
		5'd16: psg_lvl_mame = 8'd21;   5'd17: psg_lvl_mame = 8'd25;
		5'd18: psg_lvl_mame = 8'd29;   5'd19: psg_lvl_mame = 8'd33;
		5'd20: psg_lvl_mame = 8'd40;   5'd21: psg_lvl_mame = 8'd48;
		5'd22: psg_lvl_mame = 8'd56;   5'd23: psg_lvl_mame = 8'd64;
		5'd24: psg_lvl_mame = 8'd77;   5'd25: psg_lvl_mame = 8'd93;
		5'd26: psg_lvl_mame = 8'd109;  5'd27: psg_lvl_mame = 8'd127;
		5'd28: psg_lvl_mame = 8'd155;  5'd29: psg_lvl_mame = 8'd186;
		5'd30: psg_lvl_mame = 8'd220;  default: psg_lvl_mame = 8'd255;
	endcase
endfunction

wire [7:0] ym1_dout, ym2_dout;
wire signed [15:0] ym1_fm, ym2_fm;
wire [4:0] ym1_lvl_a, ym1_lvl_b, ym1_lvl_c;
wire [4:0] ym2_lvl_a, ym2_lvl_b, ym2_lvl_c;
wire [7:0] ym1_psg_a = psg_lvl_mame(ym1_lvl_a);
wire [7:0] ym1_psg_b = psg_lvl_mame(ym1_lvl_b);
wire [7:0] ym1_psg_c = psg_lvl_mame(ym1_lvl_c);
wire [7:0] ym2_psg_a = psg_lvl_mame(ym2_lvl_a);
wire [7:0] ym2_psg_b = psg_lvl_mame(ym2_lvl_b);
wire [7:0] ym2_psg_c = psg_lvl_mame(ym2_lvl_c);
wire [7:0] ym1_ioa_out, ym1_iob_out;
wire [7:0] ym2_ioa_out, ym2_iob_out;
wire       ym1_ioa_oe, ym1_iob_oe;
wire       ym2_ioa_oe, ym2_iob_oe;

// The two YM2203: YM2203 model with SSG and internal savestate (the chip defaults). Darius uses the FM
// (fm_snd), the per-channel PSG step (psg_lvl_*) and the I/O ports (volumes, below); the other
// outputs and the ADPCM memories (YM2610/2608 only) stay unconnected.
rmYM2203 u_ym1 (
	.clk         (clk),
	.rst         (reset),
	.cen         (ce_4m),
	.din         (z80a_dout),
	.addr        ({1'b0, z80a_addr[0]}),
	.cs_n        (~z80a_ym1_sel),
	.wr_n        (z80a_ym_wr_n),      // [FIX crackle] 1 view
	.dout        (ym1_dout),
	.irq_n       (ym1_irq_n),
	.ioa_in      (ym1_ioa_oe ? ym1_ioa_out : 8'hFF),
	.iob_in      (ym1_iob_oe ? ym1_iob_out : 8'hFF),
	.ioa_out     (ym1_ioa_out),
	.iob_out     (ym1_iob_out),
	.ioa_oe      (ym1_ioa_oe),
	.iob_oe      (ym1_iob_oe),
	.psg_a       (),
	.psg_b       (),
	.psg_c       (),
	.psg_lvl_a   (ym1_lvl_a),
	.psg_lvl_b   (ym1_lvl_b),
	.psg_lvl_c   (ym1_lvl_c),
	.psg_snd     (),
	.fm_snd      (ym1_fm),
	.snd         (),
	.snd_left    (),
	.snd_right   (),
	.snd_sample  (),
	.adpcma_addr (),
	.adpcma_bank (),
	.adpcma_roe_n(),
	.adpcma_data (8'd0),
	.rhy_start   (144'd0),
	.rhy_end     (144'd0),
	.adpcmb_addr (),
	.adpcmb_roe_n(),
	.adpcmb_data (8'd0),
	.ct1         (),
	.ct2         (),
	.ss_addr     (ss_ym1_ssaddr),     // [SS-HOOK]
	.ss_wdata    (ss_ym1_sswdata),
	.ss_we       (ss_ym1_sswe),
	.ss_rdata    (ss_ym1_ssrdata)
);

rmYM2203 u_ym2 (
	.clk         (clk),
	.rst         (reset),
	.cen         (ce_4m),
	.din         (z80a_dout),
	.addr        ({1'b0, z80a_addr[0]}),
	.cs_n        (~z80a_ym2_sel),
	.wr_n        (z80a_ym_wr_n),      // [FIX crackle] 1 view
	.dout        (ym2_dout),
	.irq_n       (),
	.ioa_in      (ym2_ioa_oe ? ym2_ioa_out : 8'hFF),
	.iob_in      (ym2_iob_oe ? ym2_iob_out : 8'hFF),
	.ioa_out     (ym2_ioa_out),
	.iob_out     (ym2_iob_out),
	.ioa_oe      (ym2_ioa_oe),
	.iob_oe      (ym2_iob_oe),
	.psg_a       (),
	.psg_b       (),
	.psg_c       (),
	.psg_lvl_a   (ym2_lvl_a),
	.psg_lvl_b   (ym2_lvl_b),
	.psg_lvl_c   (ym2_lvl_c),
	.psg_snd     (),
	.fm_snd      (ym2_fm),
	.snd         (),
	.snd_left    (),
	.snd_right   (),
	.snd_sample  (),
	.adpcma_addr (),
	.adpcma_bank (),
	.adpcma_roe_n(),
	.adpcma_data (8'd0),
	.rhy_start   (144'd0),
	.rhy_end     (144'd0),
	.adpcmb_addr (),
	.adpcmb_roe_n(),
	.adpcmb_data (8'd0),
	.ct1         (),
	.ct2         (),
	.ss_addr     (ss_ym2_ssaddr),     // [SS-HOOK]
	.ss_wdata    (ss_ym2_sswdata),
	.ss_we       (ss_ym2_sswe),
	.ss_rdata    (ss_ym2_ssrdata)
);

// =====================================================================
// Volume registers from YM2203 I/O ports (MAME: write_portA0/B0/A1/B1)
// =====================================================================
// def_vol lookup (0..100). Values derived from MAME's output (06/11/2026, bench
// MiSTer_Utility/Audio_Compare, port A volume sweep with the FM and PSG tone of the
// sound test): with these the core's output matches MAME within 0.12 dB at every step.
// The previous ones gave from +1.9 to -6 dB, and index 0 was mute.
function automatic [6:0] def_vol_lut;
	input [3:0] idx;
	case (idx)
		4'd0:  def_vol_lut = 7'd2;
		4'd1:  def_vol_lut = 7'd3;
		4'd2:  def_vol_lut = 7'd4;
		4'd3:  def_vol_lut = 7'd5;
		4'd4:  def_vol_lut = 7'd6;
		4'd5:  def_vol_lut = 7'd8;
		4'd6:  def_vol_lut = 7'd10;
		4'd7:  def_vol_lut = 7'd14;
		4'd8:  def_vol_lut = 7'd17;
		4'd9:  def_vol_lut = 7'd22;
		4'd10: def_vol_lut = 7'd29;
		4'd11: def_vol_lut = 7'd37;
		4'd12: def_vol_lut = 7'd47;
		4'd13: def_vol_lut = 7'd61;
		4'd14: def_vol_lut = 7'd78;
		4'd15: def_vol_lut = 7'd100;
	endcase
endfunction

// Volume directly from YM2203 I/O port outputs (combinatorial, no extra registers)
// MAME: write_portA0 = YM1 IOA, write_portB0 = YM1 IOB, etc.
wire [6:0] vol_fm0   = def_vol_lut(ym1_ioa_out[3:0]);
wire [6:0] vol_psg0a = def_vol_lut(ym1_ioa_out[7:4]);
wire [6:0] vol_psg0b = def_vol_lut(ym1_iob_out[7:4]);
wire [6:0] vol_psg0c = def_vol_lut(ym1_iob_out[3:0]);
wire [6:0] vol_fm1   = def_vol_lut(ym2_ioa_out[3:0]);
wire [6:0] vol_psg1a = def_vol_lut(ym2_ioa_out[7:4]);
wire [6:0] vol_psg1b = def_vol_lut(ym2_iob_out[7:4]);
wire [6:0] vol_psg1c = def_vol_lut(ym2_iob_out[3:0]);

// --- Z80 #1 data bus mux (combinatorial — BRAM already has 1-cycle registered output) ---
always @(*) begin
	if (z80a_rom_sel)
		z80a_din = z80a_rom_q;
	else if (z80a_ram_sel)
		z80a_din = z80a_ram_q;
	else if (z80a_ym1_sel)
		z80a_din = ym1_dout;
	else if (z80a_ym2_sel)
		z80a_din = ym2_dout;
	else if (z80a_pc060_sel)
		z80a_din = snd_rdata;
	else
		z80a_din = 8'hFF;
end

// =====================================================================
// Z80 #2 — ADPCM CPU (ROM only, no RAM)
// =====================================================================
wire [15:0] z80b_addr;
wire  [7:0] z80b_dout;
reg   [7:0] z80b_din;
wire        z80b_mreq_n, z80b_iorq_n, z80b_rd_n, z80b_wr_n;
wire        z80b_wait_n;         // stall on a pending DDR3 ROM fetch (assigned below)

// --- MSM5205 (ADPCM) ---
reg [7:0] msm_ce_cnt;
wire      msm_cen_raw = (msm_ce_cnt == 8'd124);   // 48 MHz / 125 = 384 kHz
// The chip is stopped in pause, like the others: its savestate wants cen at 0.
wire      msm_cen     = msm_cen_raw & ~pause;
always @(posedge clk) begin
	if (reset) msm_ce_cnt <= 0;
	else if (ss_restore_release) msm_ce_cnt <= 0;   // [SS-HOOK] deterministic phase after restore
	else msm_ce_cnt <= msm_cen_raw ? 8'd0 : msm_ce_cnt + 8'd1;
end

// NMI enable gate + data write (MAME: port 0x00=nmi_disable, 0x01=nmi_enable, 0x02=adpcm_data)
reg       msm_nmi_en;
wire      msm_irq;
wire      msm_vclk;
wire signed [11:0] msm_snd;

wire z80b_io_wr = !z80b_iorq_n && !z80b_wr_n;
wire z80b_nmi_dis  = z80b_io_wr && z80b_addr[7:0] == 8'h00;
wire z80b_nmi_en   = z80b_io_wr && z80b_addr[7:0] == 8'h01;
wire z80b_adpcm_wr = z80b_io_wr && z80b_addr[7:0] == 8'h02;

always @(posedge clk) begin
	if (reset)
		msm_nmi_en <= 1'b0;
	else if (ss_amisc_ld)   // [SS-HOOK]
		msm_nmi_en <= ss_amisc_in[0];
	else begin
		if (z80b_nmi_dis) msm_nmi_en <= 1'b0;
		if (z80b_nmi_en)  msm_nmi_en <= 1'b1;
	end
end

// MSM5205 data + reset (MAME: m_msm->data_w(data), m_msm->reset_w(!(data & 0x20)))
reg [3:0] msm_din;
reg       msm_reset;
always @(posedge clk) begin
	if (reset) begin
		msm_din   <= 4'd0;
		msm_reset <= 1'b1;
	end else if (ss_amisc_ld) begin   // [SS-HOOK]
		msm_din   <= ss_amisc_in[5:2];
		msm_reset <= ss_amisc_in[1];
	end else if (z80b_adpcm_wr) begin
		msm_din   <= z80b_dout[3:0];
		msm_reset <= !(z80b_dout[5]);
	end
end

reg msm_nmi_hold;

// [SS-HOOK] snapshot of the misc registers towards the adaptor in the top (57 bits)
assign ss_amisc_out = {msm_nmi_hold, audio_bank, adpcm_cmd, pan_fm0, pan_fm1, pan_psg0,
                       pan_psg1, pan_da, msm_din, msm_reset, msm_nmi_en};

// MSM5205 (rmMSM5205). Its interface is the chip's pinout:
//  - snd is 12-bit UNSIGNED, silence at 2048: msm_snd (signed) inverts the top bit;
//  - rst is the core power-on (reset), res_pin is the chip's RESET PIN (msm_reset);
//  - mode4b at 1: 4-bit mode;
//  - sel = {S1,S2} = 2'b10: division by 48, 384 kHz / 48 = 8 kHz (as in MAME);
//  - the Z80's NMI comes from the FALLING edge of VCK, the pin that on the real chip interrupts the CPU.
//    VCK is driven only by the chip's counter and always ticks, even with the RESET pin high
//    (the power-on state: msm_reset starts at 1), while snd_sample does not tick with RESET high
//    and the Z80 would never take the chip out of reset.
wire [11:0] msm_snd_u;
assign msm_snd = {~msm_snd_u[11], msm_snd_u[10:0]};

rmMSM5205 u_msm5205 (
	.clk        (clk),
	.cen        (msm_cen),
	.rst        (reset),
	.sel        (2'b10),
	.mode4b     (1'b1),
	.din        (msm_din),
	.res_pin    (msm_reset),
	.vck        (msm_vclk),
	.snd        (msm_snd_u),
	.snd_sample (),
	.ss_addr    (ss_msm_ssaddr),     // [SS-HOOK]
	.ss_wdata   (ss_msm_sswdata),
	.ss_we      (ss_msm_sswe),
	.ss_rdata   (ss_msm_ssrdata),
	.tap_pred   (),
	.tap_idx    (),
	.tap_scur   (),
	.tap_nib    (),
	.tap_stb    ()
);

// Falling edge of VCK. VCK changes only on the chip's steps (msm_cen), besides at reset and on loading
// a savestate: the value before the step (taken on the same edge on which the chip
// updates it) is compared with the one after, in the clock that follows the step. One one-clock pulse per period,
// and no false pulse when the savestate rewrites VCK with the chip stopped.
reg msm_vclk_pre = 1'b1, msm_tick_q = 1'b0;
always @(posedge clk) begin
	if (reset) begin
		msm_vclk_pre <= 1'b1;
		msm_tick_q   <= 1'b0;
	end else begin
		if (msm_cen) msm_vclk_pre <= msm_vclk;
		msm_tick_q <= msm_cen;
	end
end
assign msm_irq = msm_tick_q & msm_vclk_pre & ~msm_vclk;

// msm_irq is a 1-clk pulse at 48MHz every 6000 clk (8kHz). The Z80 samples nmi_n only
// on the cens (ce_4m, 1 clk out of 12). 6000 mod 12 = 0 -> the pulse is phase-locked to the ce_4m tick:
// phase fixed at reset, if wrong the NMI is lost on every sample.
// Stretch: latched at full clk, released at the first ce_4m (the Z80 samples at every
// ce_z80, ce_4m included: the low stays visible for at least one cen).
// One NMI per pulse, it clears itself within 1 tick. It is part of the savestate (ss_amisc).
always @(posedge clk) begin
	if (reset)                      msm_nmi_hold <= 1'b0;
	else if (ss_amisc_ld)           msm_nmi_hold <= ss_amisc_in[56];   // [SS-HOOK]
	else if (msm_irq && msm_nmi_en) msm_nmi_hold <= 1'b1;
	else if (ce_4m)                 msm_nmi_hold <= 1'b0;
end

wire z80b_rfsh_n;
rmZ80 z80_adpcm (
	.clk      (clk),
	.cen      (ce_z80),
	.rst      (reset),
	.addr     (z80b_addr),
	.data_in  (z80b_din),
	.data_out (z80b_dout),
	.data_oe  (),
	.mreq_n   (z80b_mreq_n),
	.iorq_n   (z80b_iorq_n),
	.rd_n     (z80b_rd_n),
	.wr_n     (z80b_wr_n),
	.rfsh_n   (z80b_rfsh_n),
	.m1_n     (),
	.halt_n   (),
	.wait_n   (z80b_wait_n),
	.busreq_n (1'b1),
	.busack_n (),
	.int_n    (1'b1),
	.nmi_n    (~((msm_irq & msm_nmi_en) | msm_nmi_hold)),
	.ss_load  (ss_z80b_sswr),
	.ss_din   (ss_z80b_ssin[273:0]),
	.ss_dout  (ss_z80b_ss_lo)
);

// --- Z80 #2 ROM read: from BRAM (fixed 1 clk latency, no stall) ---
// z80b_rom_q is registered by the BRAM (block above). At 4MHz (24 clk/Z80 cycle)
// 1 clk of latency is amply covered -> wait_n always high (see below).
wire z80b_rom_sel = !z80b_mreq_n && !z80b_rd_n && z80b_rfsh_n;

// --- Z80 #2 I/O port 0x00: read ADPCM command from Z80 #1 ---
assign z80b_reads_cmd = !z80b_iorq_n && !z80b_rd_n && z80b_addr[7:0] == 8'h00;

// --- Z80 #2 I/O read: port 0x00=cmd, 0x02/0x03=0 (MAME), else 0xFF ---
wire z80b_io_rd = !z80b_iorq_n && !z80b_rd_n;
wire z80b_io_rd_02 = z80b_io_rd && (z80b_addr[7:0] == 8'h02 || z80b_addr[7:0] == 8'h03);

// --- Z80 #2 data bus mux (combinatorial) ---
always @(*) begin
	if (z80b_rom_sel)
		z80b_din = z80b_rom_q;
	else if (z80b_reads_cmd)
		z80b_din = adpcm_cmd;
	else if (z80b_io_rd_02)
		z80b_din = 8'h00;
	else
		z80b_din = 8'hFF;
end

// =====================================================================
// =====================================================================
// Audio sample rate generation (192kHz for the PSG DC-removal filters)
// =====================================================================
reg [8:0] sample_cnt;
wire sample_192k = (sample_cnt == 9'd249);  // 48MHz / 250 = 192kHz
always @(posedge clk) begin
	if (reset) sample_cnt <= 9'd0;
	else sample_cnt <= sample_192k ? 9'd0 : sample_cnt + 9'd1;
end

// =====================================================================
// Per-channel analog reconstruction (rmYM2149_dcrm, rmYamahaSSG_PSG)
// =====================================================================
// DC removal for PSG (unsigned 8-bit → signed 9-bit): rmYM2149_dcrm (rmYamahaSSG_PSG), the same arithmetic as the software port. At 8 bits the DC-free output
// (up to +-142 at full volume) wrapped around past 127: asymmetric square wave, even
// harmonics at -24 dB (measured and reproduced bit by bit, 06/11/2026). At 9 bits it is symmetric as in MAME.
wire signed [8:0] psg1a_dc, psg1b_dc, psg1c_dc;
wire signed [8:0] psg2a_dc, psg2b_dc, psg2c_dc;

rmYM2149_dcrm          u_dc_p1a(.rst(reset),.clk(clk),.sample(sample_192k),.x({1'b0,ym1_psg_a}),.y(psg1a_dc));
rmYM2149_dcrm          u_dc_p1b(.rst(reset),.clk(clk),.sample(sample_192k),.x({1'b0,ym1_psg_b}),.y(psg1b_dc));
rmYM2149_dcrm          u_dc_p1c(.rst(reset),.clk(clk),.sample(sample_192k),.x({1'b0,ym1_psg_c}),.y(psg1c_dc));
rmYM2149_dcrm          u_dc_p2a(.rst(reset),.clk(clk),.sample(sample_192k),.x({1'b0,ym2_psg_a}),.y(psg2a_dc));
rmYM2149_dcrm          u_dc_p2b(.rst(reset),.clk(clk),.sample(sample_192k),.x({1'b0,ym2_psg_b}),.y(psg2b_dc));
rmYM2149_dcrm          u_dc_p2c(.rst(reset),.clk(clk),.sample(sample_192k),.x({1'b0,ym2_psg_c}),.y(psg2c_dc));

// Pole filters currently bypassed: DC-removed PSG and raw FM/MSM are
// fed directly to the mixer. May be revisited in future versions.
wire signed [15:0] ym1_fm_f = ym1_fm;
wire signed [15:0] ym2_fm_f = ym2_fm;
wire signed [8:0] ym1_psg_a_f = psg1a_dc;
wire signed [8:0] ym1_psg_b_f = psg1b_dc;
wire signed [8:0] ym1_psg_c_f = psg1c_dc;
wire signed [8:0] ym2_psg_a_f = psg2a_dc;
wire signed [8:0] ym2_psg_b_f = psg2b_dc;
wire signed [8:0] ym2_psg_c_f = psg2c_dc;
wire signed [11:0] msm_f = msm_snd;

// =====================================================================
// Audio mixer — MAME-ratio-matched, 3-stage pipeline
// =====================================================================
// Coefficients scaled for the chips' integer output ranges (not MAME floats).
// FM:PSG:MSM ratios measured against MAME's output (audio_mixer_gain.sv).
// Division by 65536 (>>>16) instead of /10000. No post-gain ×4.
// Pipeline: stage 1 = products, stage 2 = sum, stage 3 = >>>16 + clamp

// --- Stage 0: pv quantization (MAME-exact: (pan * vol) >> 8) — REGISTERED ---
reg [6:0] pv_fm0_l, pv_fm0_r, pv_fm1_l, pv_fm1_r;
reg [6:0] pv_p0a_l, pv_p0a_r, pv_p0b_l, pv_p0b_r, pv_p0c_l, pv_p0c_r;
reg [6:0] pv_p1a_l, pv_p1a_r, pv_p1b_l, pv_p1b_r, pv_p1c_l, pv_p1c_r;
reg [6:0] pv_da_l, pv_da_r;

always @(posedge clk) begin
	pv_fm0_l <= ({7'd0, pan_fm0} * {8'd0, vol_fm0}) >> 8;
	pv_fm0_r <= ({7'd0, 8'd255 - pan_fm0} * {8'd0, vol_fm0}) >> 8;
	pv_fm1_l <= ({7'd0, pan_fm1} * {8'd0, vol_fm1}) >> 8;
	pv_fm1_r <= ({7'd0, 8'd255 - pan_fm1} * {8'd0, vol_fm1}) >> 8;
	pv_p0a_l <= ({7'd0, pan_psg0} * {8'd0, vol_psg0a}) >> 8;
	pv_p0a_r <= ({7'd0, 8'd255 - pan_psg0} * {8'd0, vol_psg0a}) >> 8;
	pv_p0b_l <= ({7'd0, pan_psg0} * {8'd0, vol_psg0b}) >> 8;
	pv_p0b_r <= ({7'd0, 8'd255 - pan_psg0} * {8'd0, vol_psg0b}) >> 8;
	pv_p0c_l <= ({7'd0, pan_psg0} * {8'd0, vol_psg0c}) >> 8;
	pv_p0c_r <= ({7'd0, 8'd255 - pan_psg0} * {8'd0, vol_psg0c}) >> 8;
	pv_p1a_l <= ({7'd0, pan_psg1} * {8'd0, vol_psg1a}) >> 8;
	pv_p1a_r <= ({7'd0, 8'd255 - pan_psg1} * {8'd0, vol_psg1a}) >> 8;
	pv_p1b_l <= ({7'd0, pan_psg1} * {8'd0, vol_psg1b}) >> 8;
	pv_p1b_r <= ({7'd0, 8'd255 - pan_psg1} * {8'd0, vol_psg1b}) >> 8;
	pv_p1c_l <= ({7'd0, pan_psg1} * {8'd0, vol_psg1c}) >> 8;
	pv_p1c_r <= ({7'd0, 8'd255 - pan_psg1} * {8'd0, vol_psg1c}) >> 8;
	pv_da_l  <= def_vol_lut(pan_da[3:0]);
	pv_da_r  <= def_vol_lut(pan_da[7:4]);
end

// --- Stage 0b: coefficients (coeff × pv) — REGISTERED ---
// Ratios FM:PSG:MSM measured against MAME's output (audio_mixer_gain.sv).
// The coefficients (616/5275/8226 by default) come from the isolated module
// audio_mixer_gain: per-channel default + relative scaling from the OSD. At sel=0
// (Default) coeff_* == original fixed values -> mixer BIT-IDENTICAL.
// The defaults must be changed ONLY in audio_mixer_gain.sv (one place).
wire [15:0] g_fm0, g_fm1;
wire [15:0] g_p0a, g_p0b, g_p0c, g_p1a, g_p1b, g_p1c, g_msm;
audio_mixer_gain u_mixer_gain (
	.sel_fm0(mix_sel_fm0), .sel_fm1(mix_sel_fm1),
	.sel_p0a(mix_sel_p0a), .sel_p0b(mix_sel_p0b), .sel_p0c(mix_sel_p0c),
	.sel_p1a(mix_sel_p1a), .sel_p1b(mix_sel_p1b), .sel_p1c(mix_sel_p1c),
	.sel_msm(mix_sel_msm),
	.coeff_fm0(g_fm0), .coeff_fm1(g_fm1),
	.coeff_p0a(g_p0a), .coeff_p0b(g_p0b), .coeff_p0c(g_p0c),
	.coeff_p1a(g_p1a), .coeff_p1b(g_p1b), .coeff_p1c(g_p1c),
	.coeff_msm(g_msm)
);

// c_* = g(16b) * pv(7b) -> max 23 bits (42272*99=4.184.928). Uniform [22:0]
// width, holds default x4 x 200% x pv_max without truncating (truncating here
// altered the ratios). g and pv-pad both 16b for the product.
reg [22:0] c_fm0_l, c_fm0_r, c_fm1_l, c_fm1_r;
reg [22:0] c_p0a_l, c_p0a_r, c_p0b_l, c_p0b_r, c_p0c_l, c_p0c_r;
reg [22:0] c_p1a_l, c_p1a_r, c_p1b_l, c_p1b_r, c_p1c_l, c_p1c_r;
reg [22:0] c_msm_l, c_msm_r;

always @(posedge clk) begin
	c_fm0_l <= g_fm0 * {9'd0, pv_fm0_l};
	c_fm0_r <= g_fm0 * {9'd0, pv_fm0_r};
	c_fm1_l <= g_fm1 * {9'd0, pv_fm1_l};
	c_fm1_r <= g_fm1 * {9'd0, pv_fm1_r};
	c_p0a_l <= g_p0a * {9'd0, pv_p0a_l};
	c_p0a_r <= g_p0a * {9'd0, pv_p0a_r};
	c_p0b_l <= g_p0b * {9'd0, pv_p0b_l};
	c_p0b_r <= g_p0b * {9'd0, pv_p0b_r};
	c_p0c_l <= g_p0c * {9'd0, pv_p0c_l};
	c_p0c_r <= g_p0c * {9'd0, pv_p0c_r};
	c_p1a_l <= g_p1a * {9'd0, pv_p1a_l};
	c_p1a_r <= g_p1a * {9'd0, pv_p1a_r};
	c_p1b_l <= g_p1b * {9'd0, pv_p1b_l};
	c_p1b_r <= g_p1b * {9'd0, pv_p1b_r};
	c_p1c_l <= g_p1c * {9'd0, pv_p1c_l};
	c_p1c_r <= g_p1c * {9'd0, pv_p1c_r};
	c_msm_l <= g_msm * {9'd0, pv_da_l};
	c_msm_r <= g_msm * {9'd0, pv_da_r};
end

// --- Stage 1: per-channel products (registered) ---
// c_* now [22:0] (23b). Product sample(signed) × c(23u):
// FM:  16s × 23u → signed [38:0]
// PSG:  9s × 23u → signed [31:0]
// MSM: 12s × 23u → signed [34:0]
reg signed [38:0] s1_fm0_l, s1_fm0_r, s1_fm1_l, s1_fm1_r;
reg signed [31:0] s1_p0a_l, s1_p0a_r, s1_p0b_l, s1_p0b_r, s1_p0c_l, s1_p0c_r;
reg signed [31:0] s1_p1a_l, s1_p1a_r, s1_p1b_l, s1_p1b_r, s1_p1c_l, s1_p1c_r;
reg signed [34:0] s1_msm_l, s1_msm_r;

always @(posedge clk) begin
	s1_fm0_l <= ym1_fm_f * $signed({1'b0, c_fm0_l});
	s1_fm0_r <= ym1_fm_f * $signed({1'b0, c_fm0_r});
	s1_fm1_l <= ym2_fm_f * $signed({1'b0, c_fm1_l});
	s1_fm1_r <= ym2_fm_f * $signed({1'b0, c_fm1_r});
	s1_p0a_l <= ym1_psg_a_f * $signed({1'b0, c_p0a_l});
	s1_p0a_r <= ym1_psg_a_f * $signed({1'b0, c_p0a_r});
	s1_p0b_l <= ym1_psg_b_f * $signed({1'b0, c_p0b_l});
	s1_p0b_r <= ym1_psg_b_f * $signed({1'b0, c_p0b_r});
	s1_p0c_l <= ym1_psg_c_f * $signed({1'b0, c_p0c_l});
	s1_p0c_r <= ym1_psg_c_f * $signed({1'b0, c_p0c_r});
	s1_p1a_l <= ym2_psg_a_f * $signed({1'b0, c_p1a_l});
	s1_p1a_r <= ym2_psg_a_f * $signed({1'b0, c_p1a_r});
	s1_p1b_l <= ym2_psg_b_f * $signed({1'b0, c_p1b_l});
	s1_p1b_r <= ym2_psg_b_f * $signed({1'b0, c_p1b_r});
	s1_p1c_l <= ym2_psg_c_f * $signed({1'b0, c_p1c_l});
	s1_p1c_r <= ym2_psg_c_f * $signed({1'b0, c_p1c_r});
	s1_msm_l <= msm_f * $signed({1'b0, c_msm_l});
	s1_msm_r <= msm_f * $signed({1'b0, c_msm_r});
end

// --- Stage 2: sum (registered) ---
// s1: FM [38:0], PSG [31:0], MSM [34:0]. Sign-extend all to [40:0] and sum
// in [40:0] (9 addends, margin for worst-case x4 x200%).
wire signed [40:0] sum_l_w =
	{{2{s1_fm0_l[38]}}, s1_fm0_l} + {{2{s1_fm1_l[38]}}, s1_fm1_l} +
	{{9{s1_p0a_l[31]}}, s1_p0a_l} + {{9{s1_p0b_l[31]}}, s1_p0b_l} +
	{{9{s1_p0c_l[31]}}, s1_p0c_l} + {{9{s1_p1a_l[31]}}, s1_p1a_l} +
	{{9{s1_p1b_l[31]}}, s1_p1b_l} + {{9{s1_p1c_l[31]}}, s1_p1c_l} +
	{{6{s1_msm_l[34]}}, s1_msm_l};
wire signed [40:0] sum_r_w =
	{{2{s1_fm0_r[38]}}, s1_fm0_r} + {{2{s1_fm1_r[38]}}, s1_fm1_r} +
	{{9{s1_p0a_r[31]}}, s1_p0a_r} + {{9{s1_p0b_r[31]}}, s1_p0b_r} +
	{{9{s1_p0c_r[31]}}, s1_p0c_r} + {{9{s1_p1a_r[31]}}, s1_p1a_r} +
	{{9{s1_p1b_r[31]}}, s1_p1b_r} + {{9{s1_p1c_r[31]}}, s1_p1c_r} +
	{{6{s1_msm_r[34]}}, s1_msm_r};

reg signed [40:0] s2_sum_l, s2_sum_r;
always @(posedge clk) begin
	s2_sum_l <= sum_l_w;
	s2_sum_r <= sum_r_w;
end

// --- Stage 3: >>>16 + SOFT-CLIP (registered) ---
// Volumes (default x4) unchanged below TH1. Above it, gentle compression (>>2 then >>4)
// towards full scale. SIZED on the REAL WORST-CASE of the sum of ALL the
// channels (FM x2 + PSG x6 + MSM, x4): div can reach ~135665 -> with
// this curve -> ~27979 (< 32767), NO square wave. The previous
// soft-clip saturated above 100k -> with many sounds summed (135k) it cut
// hard = square wave (bug). Final clamp only above ~200k (impossible).
localparam signed [24:0] TH1  = 25'sd16000;
localparam signed [24:0] TH2  = 25'sd40000;
localparam signed [24:0] YTH2 = 25'sd22000;   // TH1 + (TH2-TH1)>>2
wire signed [24:0] div_l = s2_sum_l >>> 16;
wire signed [24:0] div_r = s2_sum_r >>> 16;

function automatic signed [15:0] soft_clip;
	input signed [24:0] x;
	reg  [24:0] a;      // magnitude
	reg  [24:0] y;
	begin
		a = x[24] ? (~x + 25'sd1) : x;         // abs
		if      (a <= TH1) y = a;
		else if (a <= TH2) y = TH1  + ((a - TH1) >>> 2);   // /4
		else               y = YTH2 + ((a - TH2) >>> 4);   // /16, long tail
		if (y > 25'sd32767) y = 25'sd32767;    // final hard limit (only >200k, impossible)
		soft_clip = x[24] ? -y[15:0] : y[15:0];
	end
endfunction

always @(posedge clk) begin
	audio_l <= soft_clip(div_l);
	audio_r <= soft_clip(div_r);
end

// =====================================================================
// DDR3 adapter (Sorgelig pattern, ported from Darius2).
// Port 1 = Z80A ROM, Port 2 = Z80B ROM. Port 3/4 and copy port unused.
// Same clock (48MHz) everywhere: no CDC.
// =====================================================================
assign z80a_wait_n = (z80a_rd_req == z80a_rd_ack);
assign z80b_wait_n = 1'b1;   // Z80#2 ROM in BRAM: always ready, no stall

darius_ddram u_ddram (
	.DDRAM_CLK       (clk),
	.DDRAM_BUSY      (DDRAM_BUSY),
	.DDRAM_BURSTCNT  (DDRAM_BURSTCNT),
	.DDRAM_ADDR      (DDRAM_ADDR),
	.DDRAM_DOUT      (DDRAM_DOUT),
	.DDRAM_DOUT_READY(DDRAM_DOUT_READY),
	.DDRAM_RD        (DDRAM_RD),
	.DDRAM_DIN       (DDRAM_DIN),
	.DDRAM_BE        (DDRAM_BE),
	.DDRAM_WE        (DDRAM_WE),

	.wraddr  (ddr_wraddr),
	.din     (ddr_wdata),
	.we_byte (1'b0),
	.we_req  (ddr_we_req),
	.we_ack  (ddr_we_ack),

	.rdaddr  ({12'd0, z80a_rom_addr_lat}),
	.dout    (z80a_rom_q),
	.rd_req  (z80a_rd_req),
	.rd_ack  (z80a_rd_ack),

	.rdaddr2 (28'd0),   // Z80#2 ROM moved to BRAM: DDR3 port 2 unused
	.dout2   (),
	.rd_req2 (1'b0),
	.rd_ack2 (),

	.rdaddr3 (28'd0),
	.dout3   (),
	.rd_req3 (1'b0),
	.rd_ack3 (),

	.rdaddr4 (28'd0),
	.dout4   (),
	.rd_req4 (1'b0),
	.rd_ack4 (),

	.cpaddr  (28'd0),
	.cpdout  (),
	.cpwr    (),
	.cpreq   (1'b0),
	.cpbusy  ()
);

endmodule
