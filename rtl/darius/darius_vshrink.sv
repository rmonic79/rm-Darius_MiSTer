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

// darius_vshrink — CRT Shrink: memoryless vertical compression (from darius2_vshrink of the Darius II core, with the
// contract of the Darius 1 renderers).
//
// It is NOT a scaler: it does not move any line in time and does not store any. Instead of asking the renderers for the 224
// source lines over 224 display lines, a window of N lines centered in the active area is used and each one is assigned a
// source line with step 224/N in 8.8 format. The only state is the accumulator y_acc.
//   vshrink 0 = Off (224 lines)  1 = 1/2 (112)  2 = 1/3 (75)  3 = 1/4 (56)
// STEPS 512 / 764 / 1024 and windows 112 / 75 / 56: those of Darius 2, chosen by the author by looking at them on screen
// (512 and 1024 are exact integer ratios and decimate uniformly).
//
// CONTRACT WITH THE DARIUS 1 RENDERERS (different from Darius 2, where the chip shows two lines after the requested one):
//  - render_y on display line r is the source line that line SHOWS. The renderers, at the start of the line,
//    show the prepared line if it matches render_y (panels: darius_panel_renderer.sv, swap on
//    prep_line_y == render_y; FG: darius_fg_renderer.sv likewise) or show it anyway (sprites: ping-pong on every
//    new_line), and during the line they prepare the next one: render_y_next.
//  - render_y_next = the source line of the next display line; 224 after the last line of the window (like
//    vc+1 = 224 after line 223): the panels and the sprites take it to 0 (line 0 of the next frame), the FG stays
//    idle and prepares line 0 at the start of the VBlank, as it does today.
//  - Outside the window render_y = 300: >= 224 keeps the renderers out of the active area (no start of line, VBlank for the
//    sprites and the FG).
//  - With vshrink == 0: render_y = vc and render_y_next = vc + 1, the values the renderers used before, bit for bit.
// The NATURAL line (vc) does not go through here: IRQ4, savestate and follow-cam take it from the compositor (render_y_nat).
//
// PHASE: y_acc updates on pxl_en && line_end, the SAME edge on which hc returns to 0 and vc increments in the
// compositor: the comparisons use the pre-increment vc (the line that is ending) and the next line (vc+1). line_end must
// be the combinational (hc == H_TOTAL-1), never a register, and pxl_en the same enable as the compositor.
// in_win goes back to the compositor (VBlank, active, render_x): combinational from vc, like the previous VBlank.

module darius_vshrink
(
	input         clk,
	input         reset,
	input         pxl_en,        // compositor pixel enable
	input         line_end,      // COMBINATIONAL: (hc == H_TOTAL-1), never registered
	input   [8:0] vc,            // compositor line counter
	input   [1:0] vshrink,       // 0=Off 1=1/2 2=1/3 3=1/4
	input         fld,           // odd field of the interlace (0 without interlace): window offset by half a step
	input         fld_next,      // field of the next frame (0 without interlace)

	output  [8:0] render_y,      // source line SHOWN on line vc
	output  [8:0] render_y_next, // source line to prepare for line vc+1 (224: none in this frame)
	output        in_win,        // display vertical active
	output  [8:0] render_y_first // first source line of the next frame, prepared in the vblank (0 without interlace)
);

localparam V_ACTIVE = 9'd224;

wire shrink_on = (vshrink != 2'd0);

// ── compressed window: N lines centered in the active area, source step 224/N in 8.8 ──
wire [8:0]  win_n   = (vshrink == 2'd1) ? 9'd112 :
                      (vshrink == 2'd2) ? 9'd75  :
                      (vshrink == 2'd3) ? 9'd56  : V_ACTIVE;
wire [15:0] win_st  = (vshrink == 2'd1) ? 16'd512 :
                      (vshrink == 2'd2) ? 16'd764 :
                      (vshrink == 2'd3) ? 16'd1024 : 16'd256;
wire [8:0]  win_top = (V_ACTIVE - win_n) >> 1;
wire [8:0]  win_end = win_top + win_n;                     // first line after the window
wire [8:0]  vc_n    = vc + 9'd1;                           // next line (262 at end of frame: outside)
assign      in_win  = (vc >= win_top) && (vc < win_end);
wire        in_win_n = (vc_n >= win_top) && (vc_n < win_end);
wire        last    = (vc == win_end - 9'd1);

// y_acc = (line - win_top) * step on the display line in the window; zero outside, on every line (changing the ratio
// from the OSD mid-frame restarts cleanly at the next window).
reg [15:0] y_acc;
always @(posedge clk) begin
	if (reset) y_acc <= 16'd0;
	else if (pxl_en && line_end) begin
		if (in_win_n && vc_n != win_top) y_acc <= y_acc + win_st;   // next line in the window
		else                             y_acc <= fld ? {1'b0, win_st[15:1]} : 16'd0;   // first line of the window, or outside;
		                                                            // odd field: offset by half a step
	end
end
wire [15:0] y_acc_n = y_acc + win_st;
wire [8:0]  y_src   = {1'b0, y_acc[15:8]};
wire [8:0]  y_nxt   = {1'b0, y_acc_n[15:8]};

// odd field of the next frame: its first line is half a step (1/2 and 1/3: line 1, 1/4: line 2)
assign render_y_first = (shrink_on && fld_next) ? {2'b00, win_st[15:9]} : 9'd0;
assign render_y      = !shrink_on ? vc       :
                       in_win     ? y_src    : 9'd300;
assign render_y_next = !shrink_on ? vc_n     :
                       (in_win && !last) ? y_nxt : V_ACTIVE;

endmodule
