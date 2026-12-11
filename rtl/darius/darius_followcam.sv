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

// darius_followcam — single-screen view that follows the ship (CRT friendly).
// Post-compositor stage: buffers the full composite line (864 px, xBGR555
// lossless) and re-reads it with a camera offset + INTEGER pixel repeat.
// The internal render stays 864 slots; in follow the DISPLAY uses a WIDER
// active window (timing regenerated here, same 15.7kHz line rate) so on a
// CRT the image genuinely grows:
//   view 00 = triple  : full bypass (864 slots, render timing)
//   view 01 = W288 x4 : 1152 active slots (48.0us, panel proportions)
//   view 10 = W320 x4 : 1280 active slots (53.3us, "pushed 4:3")
//   view 11 = W432 x3 : 1296 active slots (54.0us, 1.5 screens)
// The capture samples the RGB at the SAME instant the framework samples it
// (on the ce_pix edge): any upstream pipeline (2-clk palette, panel-change
// warm-up) is already stable — the buffer holds EXACTLY what is seen in
// triple, with no spurious columns at the panel boundaries.
// Camera: target = ship centered, deadzone + slew, updated at end of VBlank.
// Ship absent (title/death): easing toward the playfield center.

module darius_followcam (
	input  wire       clk,
	input  wire       reset,
	input  wire [2:0] view,        // OSD: 0=triple, 1=288, 2=320, 3=432,
	                               //      4=screen jump (288, snapping camera)
	input  wire       wide3,       // OSD: triple CRT wide (only with view=0):
	                               // re-emits the line at 16MHz (/6) — 864 active
	                               // out of 1018 slots = 54us, integer 1:1 repeat

	input  wire       ce_pix,
	input  wire       HBlank,      // RENDER timing (864 active out of 1527)
	input  wire       HSync,
	input  wire       VBlank,
	input  wire [9:0] render_x,

	// Ship tracking (from darius_sprite_renderer)
	input  wire [9:0] ship_x,      // last committed X (screen coord. 0..863)
	input  wire       ship_commit, // 1-clk pulse on every commit

	// Full composite from the compositor
	input  wire [7:0] r_in, g_in, b_in,

	output wire [7:0] r_out, g_out, b_out,
	// Display timing (in follow: widened window; in triple: passthrough)
	output wire       HBlank_out,
	// VBlank of the REGENERATED stream: the display comes out one line late with respect to the render, so its VBlank must be
	// delayed by the same amount (as in darius2_followcam). Without follow-cam/Wide it is VBlank.
	output wire       VBlank_out,
	output wire       HSync_out,
	// pixel-ce of the output stream (= ce_pix, or 16MHz in triple wide)
	output wire       pix_ce,
	// X coordinate for the pause_overlay (display slot in follow, render_x in triple)
	output wire [9:0] ovl_x
);

localparam [10:0] H_TOTAL = 11'd1527;

// view is quasi-static (OSD): double registration to cut the path
// hps_io.status -> camera/counters (setup fail @96MHz otherwise)
// Width classes: 288 (view 1 and 4-jump), 320 (view 2), 432 (view 3)
reg [2:0]  view_r;
reg        wide3_r;
reg        w3;                   // triple wide active (view==0 && wide3)
reg        out_en;               // follow active or triple wide: regenerated display
reg        jump;                 // view 4: camera snaps per panel
reg [1:0]  rpt;                  // world repeat - 1 (3 = x4, 2 = x3, 0 = x1 wide3)
reg [9:0]  half_w, cam_max, cam_center;
reg [10:0] disp_act;             // display active slots
reg [10:0] hs_start, hs_end;     // display HSync window
wire v_w288 = (view_r == 3'd1) || (view_r == 3'd4);
always @(posedge clk) begin
	view_r     <= view;
	wide3_r    <= wide3;
	w3         <= (view_r == 3'd0) && wide3_r;
	out_en     <= (view_r != 3'd0) || ((view_r == 3'd0) && wide3_r);
	jump       <= (view_r == 3'd4);
	rpt        <= (view_r == 3'd0) ? 2'd0 :          // wide3: repeat x1
	              (view_r == 3'd3) ? 2'd2 : 2'd3;
	half_w     <= v_w288           ? 10'd144 :
	              (view_r == 3'd2) ? 10'd160 : 10'd216;
	cam_max    <= v_w288           ? 10'd576 :
	              (view_r == 3'd2) ? 10'd544 : 10'd432;
	cam_center <= v_w288           ? 10'd288 :
	              (view_r == 3'd2) ? 10'd272 : 10'd216;
	// wide3: 864 active out of 1018 slots @16MHz — short BP = image to the left,
	// fine-tuning with CRT Adjust. Sync 75 slots (~4.7us).
	disp_act   <= (view_r == 3'd0) ? 11'd864 :
	              v_w288           ? 11'd1152 :
	              (view_r == 3'd2) ? 11'd1280 : 11'd1296;
	hs_start   <= (view_r == 3'd0) ? 11'd904 :
	              v_w288           ? 11'd1264 :
	              (view_r == 3'd2) ? 11'd1328 : 11'd1336;
	hs_end     <= (view_r == 3'd0) ? 11'd979 :
	              v_w288           ? 11'd1414 :
	              (view_r == 3'd2) ? 11'd1478 : 11'd1486;
end

// ce at 16MHz (/3 of clk at 48 MHz) for wide3, phase-locked to the start of the render line.
// 3054 clk/line / 3 = exactly 1018 slots — no drift.
reg [2:0] div6;
reg       ce6;
wire      slot_ce = w3 ? ce6 : ce_pix;
// pixel-ce of the output stream (for CE_PIXEL and crt_adjust downstream)
assign pix_ce = slot_ce;

// =====================================================================
// Ship presence: accumulated per frame (commit at any point of the frame)
// =====================================================================
reg vb_d;
wire vb_end = vb_d & ~VBlank;   // end of vblank = start of active frame
reg seen;
reg [9:0] ship_x_lat;

always @(posedge clk) begin
	vb_d <= VBlank;
	if (reset) begin
		seen       <= 1'b0;
		ship_x_lat <= 10'd432;
	end else begin
		if (ship_commit) begin
			seen       <= 1'b1;
			ship_x_lat <= ship_x;
		end
		if (vb_end) seen <= 1'b0;
	end
end

// =====================================================================
// Camera: desired = clamp(ship_x - W/2, 0, 864-W); deadzone 4 px,
// proportional step max 4 px/frame (ship max ~3 px/frame).
// PIPELINED arithmetic over 4 stages (setup fail if in 1 cycle): it is only needed
// once per frame (vb_end), the stages have been stable for thousands of cycles.
// =====================================================================
reg [9:0] cam;

reg signed [11:0] des_raw_r;
reg [9:0]  desired_r;
reg signed [11:0] err_r;
reg [11:0] abs_r;
reg [9:0]  step_r;

always @(posedge clk) begin
	des_raw_r <= {2'b00, ship_x_lat} - {2'b00, half_w};
	desired_r <= !seen                  ? cam_center :
	             (des_raw_r < 12'sd0)   ? 10'd0 :
	             (des_raw_r > $signed({2'b00, cam_max})) ? cam_max :
	             des_raw_r[9:0];
	err_r     <= {2'b00, desired_r} - {2'b00, cam};
	abs_r     <= err_r[11] ? (~err_r + 12'd1) : err_r;
	step_r    <= (abs_r >= 12'd64) ? 10'd4 :
	             (abs_r >= 12'd16) ? 10'd2 :
	             (abs_r >  12'd4)  ? 10'd1 : 10'd0;

	if (reset)
		cam <= 10'd288;
	else if (vb_end)
		cam <= jump      ? panel_px :                    // screen jump: hard snap
		       (cam > cam_max) ? cam_max :               // clamp on W change
		       err_r[11] ? (cam - step_r) : (cam + step_r);
end

// ── Screen Jump (view 4): camera snaps to the ship's panel ─────────
// Hysteresis ±16 px beyond the panel boundary (no flip-flopping at the edges).
// Ship absent: center panel.
reg [1:0] panel;      // 0=left, 1=center, 2=right
reg [9:0] panel_px;   // panel * 288
always @(posedge clk) begin
	if (reset) begin
		panel    <= 2'd1;
		panel_px <= 10'd288;
	end else begin
		panel_px <= {panel, 8'd0} + {panel, 5'd0};   // panel*256 + panel*32 = *288
		if (vb_end) begin
			if (!seen)
				panel <= 2'd1;
			else if ((panel != 2'd2) && (ship_x_lat > panel_px + 10'd303))  // 288+16
				panel <= panel + 2'd1;
			else if ((panel != 2'd0) && (panel_px > 10'd16) && (ship_x_lat < panel_px - 10'd16))
				panel <= panel - 2'd1;
		end
	end
end

// =====================================================================
// Full composite line buffer, double-buffered by line parity.
// xBGR555 (5 bit/channel) = lossless: the upstream RGB888 is a 5->8 expansion.
// =====================================================================
(* ramstyle = "no_rw_check" *) reg [14:0] lb0 [0:1023];
(* ramstyle = "no_rw_check" *) reg [14:0] lb1 [0:1023];

reg line_par;

// edge detect on render HBlank
reg hb_d;
wire hb_rise = HBlank & ~hb_d;
wire hb_fall = ~HBlank & hb_d;
always @(posedge clk) begin
	hb_d <= HBlank;
	if (reset)
		line_par <= 1'b0;
	else if (hb_rise & ~VBlank)   // end of render active line
		line_par <= ~line_par;
end

// write side — samples on the ce_pix edge, EXACTLY like the framework:
// on the ce edge that takes hc to x+1, the pre-edge RGB is the final pixel x
// (all upstream pipelines, palette and panel-change warm-up, are
// stable). widx counts the pixels written since the line start: the edges
// hc->1 .. hc->864 capture pixels 0..863.
wire [14:0] pix_in = {r_in[7:3], g_in[7:3], b_in[7:3]};
reg [9:0] widx;
always @(posedge clk) begin
	if (HBlank) widx <= 10'd0;
	else if (ce_pix && !VBlank && widx < 10'd864) begin
		if (line_par) lb1[widx] <= pix_in;
		else          lb0[widx] <= pix_in;
		widx <= widx + 10'd1;
	end
end

// =====================================================================
// Display timing follow: slot counter locked to the start of the
// render active line (hb_fall = slot 0). Same line rate as the render,
// wider active window, re-centered HSync.
// =====================================================================
// /6 divider for wide3: phase locked to the start of the render line.
always @(posedge clk) begin
	if (hb_fall) begin
		div6 <= 3'd0;
		ce6  <= 1'b0;
	end else begin
		div6 <= (div6 == 3'd2) ? 3'd0 : div6 + 3'd1;   // /3 at 48 MHz (was /6 at 96)
		ce6  <= (div6 == 3'd1);   // pulse on /3 slot boundary
	end
end

reg [10:0] hc2;
always @(posedge clk) begin
	if (hb_fall)
		hc2 <= 11'd0;             // current slot 0
	else if (slot_ce)
		hc2 <= (hc2 == H_TOTAL - 11'd1) ? 11'd0 : hc2 + 11'd1;
end

wire disp_hb = (hc2 >= disp_act);
wire disp_hs = ~((hc2 >= hs_start) && (hc2 < hs_end));  // active low like render

// Read parity latched at the END of active display (slot disp_act, after the
// line_par toggle at slot 864): line_par changes while the active display
// continues beyond it — the read stays on the previous line's buffer for
// the whole line, and the new parity is ready BEFORE the next slot 0.
reg rd_par;
reg dhb_d;
always @(posedge clk) begin
	dhb_d <= disp_hb;
	if (disp_hb & ~dhb_d) rd_par <= ~line_par;
end

// =====================================================================
// Read side: INTEGER repeat — x4 (x3 in Wide). Prefetch +1 slot
// (same pattern as the renderers: data ready at the ce edge).
// =====================================================================
reg  [1:0] wcnt;
reg  [9:0] idx;
reg  [9:0] rd_addr;
reg [14:0] lb0_q, lb1_q;

wire [9:0] idx_next = (wcnt == rpt) ? (idx + 10'd1) : idx;

always @(posedge clk) begin
	if (disp_hb) begin
		wcnt <= 2'd0;
		idx  <= 10'd0;
	end else if (slot_ce) begin
		if (wcnt == rpt) begin
			wcnt <= 2'd0;
			idx  <= idx + 10'd1;
		end else
			wcnt <= wcnt + 2'd1;
	end
	rd_addr <= (w3 ? 10'd0 : cam) + (disp_hb ? 10'd0 : idx_next);
	lb0_q   <= lb0[rd_addr];
	lb1_q   <= lb1[rd_addr];
end

wire [14:0] pix_rd = rd_par ? lb1_q : lb0_q;

// =====================================================================
// Output: 5->8 expansion (MSB replication), line 0 black (it contains the last
// line of the previous frame), full bypass if view=Triple
// =====================================================================
// 04/11 (as in darius2_followcam): the display comes out one line late with respect to the render (it reads the buffer of the
// previous line), so its VBlank must be delayed by one line, with the display phase. The sample must be taken at the
// END of display active, not on the render HBlank rise (in the follow views the display is longer than the render).
// This way the first line after the VBlank stays blanked (it would contain the last one of the previous frame: with interlaced
// CRT Shrink, the bottom of the previous window at the top) and the last active line is shown on the next line; the delayed
// VBlank is also output (VBlank_out) to the framework and the CRT Adjust, which otherwise blanked that line
// (credits cut off with Wide + CRT Shrink).
reg vb_eol = 1'b1, vb_1l = 1'b1;
always @(posedge clk) begin
	if (reset) begin
		vb_eol <= 1'b1;
		vb_1l  <= 1'b1;
	end else begin
		if (disp_hb & ~dhb_d) vb_eol <= VBlank;   // end of display active, line v
		if (hb_fall)          vb_1l  <= vb_eol;   // start of line v+1
	end
end
wire disp_active = ~disp_hb & ~vb_1l;
wire blank0 = ~disp_active;
assign VBlank_out = out_en ? vb_1l : VBlank;
wire [7:0] fr = {pix_rd[14:10], pix_rd[14:12]};
wire [7:0] fg = {pix_rd[9:5],   pix_rd[9:7]};
wire [7:0] fb = {pix_rd[4:0],   pix_rd[4:2]};

assign r_out = !out_en ? r_in : (blank0 ? 8'd0 : fr);
assign g_out = !out_en ? g_in : (blank0 ? 8'd0 : fg);
assign b_out = !out_en ? b_in : (blank0 ? 8'd0 : fb);

assign HBlank_out = out_en ? disp_hb : HBlank;
assign HSync_out  = out_en ? disp_hs : HSync;
assign ovl_x      = out_en ? ((hc2 > 11'd1023) ? 10'd1023 : hc2[9:0]) : render_x;

endmodule
