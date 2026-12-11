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

// triple_screen_test — Final video compositor.
// Mixes tiles L0/L1 (3 horizontal panels), sprites and FG layer with priority and
// opacity. Handles ce_pix, layer enable from the OSD and RGB output to the
// MiSTer wrapper (sys/).

module triple_screen_test
(
	input         clk,
	input         reset,
	input   [3:0] layer_en,   // {FG, SPR, L1, L0} — 1=visible, 0=hidden
	input  [23:0] tile_rgb,
	input   [1:0] tile_prio,
	input         tile_opaque,
	input  [23:0] sprite_pix_rgb,
	input   [1:0] sprite_prio,
	input         sprite_opaque,
	input  [23:0] fg_rgb,
	input         fg_opaque,

	output        ce_pix,
	output        HBlank,
	output        HSync,
	output        VBlank,
	output        VSync,
	output  [9:0] render_x,
	output  [8:0] render_y,       // source line shown (compressed with CRT Shrink), to the renderers
	output  [8:0] render_y_next,  // source line to prepare for the next line, to the renderers
	output  [8:0] render_y_nat,   // NATURAL line (vc): IRQ4, savestate, follow-cam; never compressed
	input   [1:0] vshrink,        // CRT Shrink: 0 = Off, 1 = 1/2, 2 = 1/3, 3 = 1/4 (darius_vshrink)
	input         vshrink_ilace,  // interlaced CRT Shrink (only with vshrink != 0): alternating fields of 262 and 263 lines
	output  [8:0] render_y_first, // first source line of the next frame (0 without interlace), to the renderers
	output        field,          // interlace field (VGA_F1): 1 = odd
	output  [7:0] R,
	output  [7:0] G,
	output  [7:0] B
);

localparam [10:0] H_ACTIVE = 11'd864;
localparam [10:0] H_FP     = 11'd100;
localparam [10:0] H_SYNC   = 11'd150;
localparam [10:0] H_BP     = 11'd413;
localparam [10:0] H_TOTAL  = H_ACTIVE + H_FP + H_SYNC + H_BP;   // 1527

localparam V_ACTIVE = 9'd224;
localparam V_FP     = 9'd8;
localparam V_SYNC   = 9'd4;
localparam V_BP     = 9'd26;
localparam V_TOTAL  = V_ACTIVE + V_FP + V_SYNC + V_BP;   // 262

// Pixel clock: 48MHz / 2 = 24MHz -> 24M / 1527 / 262 ~ 60Hz (02/11: clk_sys 96 -> 48)
reg        pxl_en;
reg  [1:0] pxl_div;

reg [10:0] hc = 0;
reg  [8:0] vc = 0;
// Interlaced CRT Shrink: 262.5 lines between two VSyncs. The VSync shifts the lines of the NEXT frame: the even field has 263
// lines and the VSync from mid-line, the odd one 262 lines and the VSync at the start of the line, so the CRT draws the
// odd field (source lines offset by half a step) half a line lower than the even one. Without interlace fld stays at 0.
wire       ilace_on = vshrink_ilace && (vshrink != 2'd0);
reg        fld = 1'b0;
wire       vs_mid   = ilace_on && !fld;                      // even field of the interlace: 263 lines, VSync from mid-line
wire [8:0] v_last   = vs_mid ? (V_TOTAL) : (V_TOTAL - 1'd1); // last line of the frame: 262 in the interlaced even field

always @(posedge clk) begin
	if(reset) begin
		hc <= 0;
		vc <= 0;
		pxl_en <= 0;
		pxl_div <= 0;
		fld <= 1'b0;
	end else begin
		pxl_div <= pxl_div + 2'd1;
		pxl_en <= (pxl_div[0] == 1'b1);   // every 2 clk, same phase in time as the /4 at 96
		if(pxl_en) begin
			if(hc == H_TOTAL - 1'd1) begin
				hc <= 0;
				if(vc == v_last) begin vc <= 0; fld <= ilace_on ? ~fld : 1'b0; end
				else                vc <= vc + 1'd1;
			end else begin
				hc <= hc + 1'd1;
			end
		end
	end
end

// CRT Shrink (darius_vshrink): with shrink on, the vertical active area is the compressed window (black above and below,
// timing unchanged); with it off it is vc < V_ACTIVE as before.
wire in_win;
wire v_disp_active = (vshrink == 2'd0) ? (vc < V_ACTIVE) : in_win;
wire active = (hc < H_ACTIVE) && v_disp_active;
assign HBlank = ~((hc < H_ACTIVE));
assign VBlank = ~v_disp_active;
assign HSync  = ~((hc >= (H_ACTIVE + H_FP)) && (hc < (H_ACTIVE + H_FP + H_SYNC)));
// interlaced even field: VSync from the middle of line V_ACTIVE+V_FP to the middle of line V_ACTIVE+V_FP+V_SYNC
localparam [10:0] H_HALF = H_TOTAL >> 1;   // 763
wire vs_full = (vc >= (V_ACTIVE + V_FP)) && (vc < (V_ACTIVE + V_FP + V_SYNC));
wire vs_half = ((vc == (V_ACTIVE + V_FP)) && (hc >= H_HALF)) ||
               ((vc > (V_ACTIVE + V_FP)) && (vc < (V_ACTIVE + V_FP + V_SYNC))) ||
               ((vc == (V_ACTIVE + V_FP + V_SYNC)) && (hc < H_HALF));
assign VSync  = ~(vs_mid ? vs_half : vs_full);
assign field  = fld;
assign ce_pix = pxl_en;

wire [9:0] screen_x = hc[9:0];
wire [8:0] screen_y = vc;
// During hblank: render_x=900 (prevents hc[9:0] wrap re-triggering tile prefetch).
// render_y keeps actual line so FG renderer can start during hblank.
// During vblank: screen_y >= V_ACTIVE naturally, so render_y < V_ACTIVE fails.
assign render_x = active ? screen_x : 10'd900;
assign render_y_nat = screen_y;
// render_y / render_y_next: with shrink off vc and vc+1, the previous values (darius_vshrink.sv)
darius_vshrink u_vshrink (
	.clk          (clk),
	.reset        (reset),
	.pxl_en       (pxl_en),
	.line_end     (hc == H_TOTAL - 1'd1),
	.vc           (vc),
	.vshrink      (vshrink),
	.fld          (fld),
	.fld_next     (ilace_on && !fld),
	.render_y     (render_y),
	.render_y_next(render_y_next),
	.in_win       (in_win),
	.render_y_first(render_y_first)
);

reg [7:0] r;
reg [7:0] g;
reg [7:0] b;

always @(*) begin
	r = 8'd0;
	g = 8'd0;
	b = 8'd0;

	if(active) begin
		// Tile layers (L0+L1 combined in line buffer)
		if(tile_opaque && layer_en[0]) begin
			r = tile_rgb[23:16];
			g = tile_rgb[15:8];
			b = tile_rgb[7:0];
		end

		// Sprite overlay (MAME priority: prio_transpen + primask)
		// sprite_prio=1 (primask=0): covers everything
		// sprite_prio=0 (GFX_PMASK_2): covers L0 (tile_prio=01) but NOT L1 (tile_prio=10)
		if(sprite_opaque && layer_en[2] &&
		   (~tile_opaque || sprite_prio[0] || tile_prio != 2'b10)) begin
			r = sprite_pix_rgb[23:16];
			g = sprite_pix_rgb[15:8];
			b = sprite_pix_rgb[7:0];
		end

		// FG layer (text/HUD) — on top of everything
		if (fg_opaque && layer_en[3]) begin
			r = fg_rgb[23:16];
			g = fg_rgb[15:8];
			b = fg_rgb[7:0];
		end
	end
end

assign R = r;
assign G = g;
assign B = b;

endmodule
