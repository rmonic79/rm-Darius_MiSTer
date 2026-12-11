/*  This file is part of Darius_MiSTer.  GPL-3.
    Author: Umberto Parisi (rmonic79)

    audio_mixer_gain — per-channel gain, isolated from the mixer and the chips.

    Each channel has a DEFAULT (localparam, a SINGLE PLACE below) and a 4-bit
    OSD selector that picks a MULTIPLIER RELATIVE to the default:

        coeff_out = DEFAULT * osd_mul(sel) >> 8      (8.8 fixed, 100% = 256)

    - The default is the channel's reference number (decided by US, not by the
      user). Changing it here moves the channel; all levels scale with it
      because they are relative (no absolute value anywhere else).
    - The osd_mul table covers ALL 16 levels even if the OSD exposes only a
      subset: changing which entries are shown does not touch the math.
    - sel = 0 (Default) returns the pure default -> mixer BIT-IDENTICAL to the
      behaviour without this module. Trace-free removal: drop the instance and
      put the fixed numbers back into the mixer's stage 0b.

    Note: the chips are NOT touched: the gain is downstream, on
    the mix coefficient.
*/

module audio_mixer_gain (
	// OSD selectors, one per channel (4 bits = 16 levels)
	input  wire [3:0] sel_fm0,
	input  wire [3:0] sel_fm1,
	input  wire [3:0] sel_p0a, sel_p0b, sel_p0c,   // SSG-A ch A/B/C
	input  wire [3:0] sel_p1a, sel_p1b, sel_p1c,   // SSG-B ch A/B/C
	input  wire [3:0] sel_msm,

	// scaled mix coefficients. Width sized for default x max
	// multiplier (200% = x2) WITHOUT saturating here: saturation happens
	// ONLY at the final clamp (stage 3), so the ratio between the channels stays
	// identical at any gain -> transparent. FM max 154*2=308 (9b, 15b used as
	// margin), PSG max 5284*2=10568 (14b), MSM max 4071*2=8142 (14b).
	output wire [15:0] coeff_fm0,
	output wire [15:0] coeff_fm1,
	output wire [15:0] coeff_p0a, coeff_p0b, coeff_p0c,
	output wire [15:0] coeff_p1a, coeff_p1b, coeff_p1c,
	output wire [15:0] coeff_msm
);

// =====================================================================
//  PER-CHANNEL DEFAULT — THE ONLY PLACE TO CHANGE
//  Raising/lowering here = new reference, everything else scales accordingly.
// =====================================================================
// FM:PSG:MSM ratios derived from MAME's output (06/11/2026, bench
// MiSTer_Utility/Audio_Compare, with the 9-bit PSG and the def_vol table from the output):
// on the sounds where each chip plays alone (f4 FM, f8 PSG, 2a MSM), with the FM at 616
// (154 x4) the PSG was 12.06 dB and the MSM 5.93 dB above MAME relative to the FM ->
// PSG 21136 -> 5275, MSM 16284 -> 8226. On all 47 sounds of the game, FM, PSG and MSM
// thus have the same offset from MAME (+3.9 dB: overall volume only).
// The OSD % scale from here. The final clamp (stage 3) acts as a limiter on peaks.
localparam [15:0] DEF_FM0 = 16'd616;     // FM chip 0 (BGM)   154  x4
localparam [15:0] DEF_FM1 = 16'd616;     // FM chip 1 (BGM)
localparam [15:0] DEF_P0A = 16'd5275;    // SSG-A ch A
localparam [15:0] DEF_P0B = 16'd5275;    // SSG-A ch B
localparam [15:0] DEF_P0C = 16'd5275;    // SSG-A ch C
localparam [15:0] DEF_P1A = 16'd5275;    // SSG-B ch A
localparam [15:0] DEF_P1B = 16'd5275;    // SSG-B ch B
localparam [15:0] DEF_P1C = 16'd5275;    // SSG-B ch C
localparam [15:0] DEF_MSM = 16'd8226;    // MSM5205 ADPCM

// =====================================================================
//  RELATIVE MULTIPLIER — 8.8 fixed, 100% = 256. COMPLETE table with 16
//  levels (all covered, exposed at the OSD's discretion).
//  sel 0 = Default (256 = exact ×1 -> channel unchanged).
// =====================================================================
// CONF_STR entry order (P2O[..]): 0=Default 1=Mute 2=25 3=50 4=75 5=125
// 6=150 7=200 (%). Relative to the default (256=x1.00). No "100%" (= Default).
//
// scale16 = DEFAULT * mul >> 8. DEF is CONSTANT (localparam) and the muls are
// constants -> the 8 results per channel are CONSTANTS known at compile time.
// I precompute them with the SCALED macro (evaluated by the compiler at full
// int width -> NO truncation) and build an 8:1 MUX of constants:
// ZERO DSP (previously 9 multipliers). Note, bug avoided: writing
// `def_v * mul >> 8` inline in Verilog truncates the product to 16b (width =
// max of the operands) -> here the products are localparam constants, computed at 32b.
`define SCALED(D,M) (16'(((D) * (M)) >> 8))

// 8:1 mux of the levels for one channel (D = the channel's constant default)
function automatic [15:0] scale_ch;
	input integer d;
	input [3:0]   sel;
	case (sel)
		4'd0: scale_ch = `SCALED(d, 256);  // Default
		4'd1: scale_ch = 16'd0;            // Mute
		4'd2: scale_ch = `SCALED(d, 64);   // 25%
		4'd3: scale_ch = `SCALED(d, 128);  // 50%
		4'd4: scale_ch = `SCALED(d, 192);  // 75%
		4'd5: scale_ch = `SCALED(d, 320);  // 125%
		4'd6: scale_ch = `SCALED(d, 384);  // 150%
		4'd7: scale_ch = `SCALED(d, 512);  // 200%
		default: scale_ch = `SCALED(d, 256);
	endcase
endfunction

assign coeff_fm0 = scale_ch(DEF_FM0, sel_fm0);
assign coeff_fm1 = scale_ch(DEF_FM1, sel_fm1);
assign coeff_p0a = scale_ch(DEF_P0A, sel_p0a);
assign coeff_p0b = scale_ch(DEF_P0B, sel_p0b);
assign coeff_p0c = scale_ch(DEF_P0C, sel_p0c);
assign coeff_p1a = scale_ch(DEF_P1A, sel_p1a);
assign coeff_p1b = scale_ch(DEF_P1B, sel_p1b);
assign coeff_p1c = scale_ch(DEF_P1C, sel_p1c);
assign coeff_msm = scale_ch(DEF_MSM, sel_msm);

endmodule
