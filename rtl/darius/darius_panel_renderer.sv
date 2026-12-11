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

// darius_panel_renderer — Parametric single-panel tile renderer.
// Instantiated 3 times in parallel (L/C/R) to compose the 864-pixel virtual
// screen typical of Darius. Each instance renders H_PIXELS (288)
// pixels starting from X_OFFSET. VRAM and palette replicated per instance
// (CPU writes fan out from parent).
//
// Double-width PC080SN layout:
//   VRAM $0000-$1FFF: attributes (color[8:0], flip[15:14])
//   VRAM $2000-$3FFF: tile codes ([13:0])
//   Tilemap: 128x64 tiles, 8x8 pixels each

module darius_panel_renderer
#(
	parameter [9:0] X_OFFSET = 10'd0,
	parameter [9:0] H_PIXELS = 10'd288,
	parameter       SS_IDX   = -1      // savestate: palette slave index (pattern F2)
)
(
	input  wire        clk,
	input  wire        reset,

	// Savestate (pattern F2: ssbus inside the chip) — local palette
	ssbus_if.slave     ssbus,
	// Savestate: load scroll/ctrl registers on restore (from auto_save_adaptor in the top)
	input  wire        ss_regs_ld,
	input  wire [15:0] ss_xs0, ss_xs1, ss_ys0, ss_ys1, ss_c0, ss_c1,
	input  wire  [9:0] render_x,
	input  wire  [8:0] render_y,
	input  wire  [8:0] render_y_next,   // source line of the next display line (CRT Shrink); off = render_y+1
	input  wire  [8:0] render_y_first,  // first line of the next frame (interlaced CRT Shrink); otherwise 0

	// CPU bus sniff (scroll/ctrl registers only)
	input  wire [23:0] cpu_bus_addr,
	input  wire        cpu_bus_asn,
	input  wire        cpu_bus_rnw,
	input  wire  [1:0] cpu_bus_dsn,
	input  wire [15:0] cpu_bus_wdata,
	input  wire        cpu_bus_cs,
	// Sub CPU palette write (direct from subcpu_map)
	input  wire        sub_pal_wr,
	input  wire [10:0] sub_pal_addr,
	input  wire [15:0] sub_pal_wdata,
	input  wire  [1:0] sub_pal_be,

	// Shared VRAM read (via arbiter)
	output reg  [14:0] vram_rd_addr,
	output reg         vram_rd_req,     // pulse when new address set
	input  wire [15:0] vram_rd_data,
	input  wire        vram_rd_valid,

	// Tile ROM (dedicated port of sdrc_darius)
	input  wire [31:0] tilerom_data,
	input  wire        tilerom_valid,
	output reg  [23:0] tilerom_addr,
	output reg         tilerom_req,

	// Scroll outputs (directly from registers, active on all instances)
	output wire [15:0] xscroll_l0, xscroll_l1,
	output wire [15:0] yscroll_l0, yscroll_l1,
	output wire [15:0] ctrl_l0, ctrl_l1,

	// Pixel output
	output wire [23:0] tile_rgb,
	output wire  [1:0] tile_prio,
	output wire        tile_opaque,

	// Debug: coordinate mapping probe (reuses existing outputs)
	output reg  [15:0] dbg_tile_code,
	output reg  [15:0] dbg_tile_attr,
	output reg  [31:0] dbg_tile_romdata
);

// =====================================================================
// CPU bus write detection
// =====================================================================
// VRAM writes handled externally (shared VRAM in dual68k_top)
wire yscroll_sel = (cpu_bus_addr >= 24'hD20000) && (cpu_bus_addr <= 24'hD20003);
wire xscroll_sel = (cpu_bus_addr >= 24'hD40000) && (cpu_bus_addr <= 24'hD40003);
wire ctrl_sel    = (cpu_bus_addr >= 24'hD50000) && (cpu_bus_addr <= 24'hD50003);
wire palette_sel = (cpu_bus_addr >= 24'hD80000) && (cpu_bus_addr <= 24'hD80FFF);

wire write_active = ~cpu_bus_asn && ~cpu_bus_rnw && cpu_bus_cs && (cpu_bus_dsn != 2'b11);
reg write_seen;
always @(posedge clk) begin
	if (reset) write_seen <= 1'b0;
	else if (!write_active) write_seen <= 1'b0;
	else write_seen <= 1'b1;
end
wire wr_pulse = write_active && !write_seen;

// =====================================================================
// Scroll / control registers
// =====================================================================
reg [15:0] xscroll [0:1];
reg [15:0] yscroll [0:1];
reg [15:0] ctrl    [0:1];
wire layer_sel = cpu_bus_addr[1];

always @(posedge clk) begin
	if (reset) begin
		xscroll[0] <= 0; xscroll[1] <= 0;
		yscroll[0] <= 0; yscroll[1] <= 0;
		ctrl[0]    <= 0; ctrl[1]    <= 0;
	end else if (ss_regs_ld) begin
		// savestate restore: reload the registers (CPUs halted)
		xscroll[0] <= ss_xs0; xscroll[1] <= ss_xs1;
		yscroll[0] <= ss_ys0; yscroll[1] <= ss_ys1;
		ctrl[0]    <= ss_c0;  ctrl[1]    <= ss_c1;
	end else if (wr_pulse) begin
		if (xscroll_sel) xscroll[layer_sel] <= cpu_bus_wdata;
		if (yscroll_sel) yscroll[layer_sel] <= cpu_bus_wdata;
		if (ctrl_sel)    ctrl[layer_sel]    <= cpu_bus_wdata;
	end
end
assign xscroll_l0 = xscroll[0]; assign xscroll_l1 = xscroll[1];
assign yscroll_l0 = yscroll[0]; assign yscroll_l1 = yscroll[1];
assign ctrl_l0 = ctrl[0]; assign ctrl_l1 = ctrl[1];

// =====================================================================
// VRAM — external shared (via arbiter), no local copy
// =====================================================================
// vram_rd_addr, vram_rd_data, vram_rd_valid come from ports above

// =====================================================================
// Palette RAM
// =====================================================================
wire pal_wr = wr_pulse && palette_sel;
wire [10:0] pal_cpu_addr = cpu_bus_addr[11:1];
wire  [1:0] pal_cpu_be = ~cpu_bus_dsn;

(* ramstyle = "M10K,no_rw_check", ram_init_file = "rtl/darius/pal_init_hi.mif" *) reg [7:0] pal_ram_hi [0:2047];
(* ramstyle = "M10K,no_rw_check", ram_init_file = "rtl/darius/pal_init_lo.mif" *) reg [7:0] pal_ram_lo [0:2047];
reg [15:0] pal_data;
wire [10:0] pal_lookup_addr;   // 48 MHz: combinational (assigned below), the pal_data register stays

// Savestate: adaptor on the SUB leg (during SS the CPUs are halted, the leg
// is free); gather-read on the muxed address of the write port
// (same physical port), renderer lookup on the other port. 2 ports = M10K TDP.
wire        sspl_we_lo, sspl_we_hi;
wire [10:0] sspl_addr;
wire [15:0] sspl_wdata;
reg  [15:0] pal_ss_q;
ss_ram16_adaptor #(.WIDTHAD(11), .SS_IDX(SS_IDX)) u_ss_pal (
	.clk(clk),
	.we_lo_in(sub_pal_wr & sub_pal_be[0]),
	.we_hi_in(sub_pal_wr & sub_pal_be[1]),
	.addr_in(sub_pal_addr),
	.wdata_in(sub_pal_wdata),
	.we_lo_out(sspl_we_lo), .we_hi_out(sspl_we_hi),
	.addr_out(sspl_addr), .wdata_out(sspl_wdata),
	.q_in(pal_ss_q),
	.ssbus(ssbus)
);

wire [10:0] pal_b_addr  = pal_wr ? pal_cpu_addr   : sspl_addr;
wire [15:0] pal_b_wdata = pal_wr ? cpu_bus_wdata  : sspl_wdata;
wire        pal_b_we_hi = pal_wr ? pal_cpu_be[1]  : sspl_we_hi;
wire        pal_b_we_lo = pal_wr ? pal_cpu_be[0]  : sspl_we_lo;

always @(posedge clk) begin
	if (pal_b_we_hi) pal_ram_hi[pal_b_addr] <= pal_b_wdata[15:8];
	if (pal_b_we_lo) pal_ram_lo[pal_b_addr] <= pal_b_wdata[7:0];
	pal_ss_q <= {pal_ram_hi[pal_b_addr], pal_ram_lo[pal_b_addr]};
	pal_data <= {pal_ram_hi[pal_lookup_addr], pal_ram_lo[pal_lookup_addr]};
end

// =====================================================================
// Line buffer renderer (prefetch from SDRAM)
// =====================================================================
localparam [9:0] LAST_PIXEL = H_PIXELS - 10'd1;
localparam V_ACTIVE = 9'd224;

// Panel-local coordinates
wire [9:0] local_x = render_x - X_OFFSET;
wire in_my_panel = (render_x >= X_OFFSET) && (render_x < (X_OFFSET + H_PIXELS));
wire in_active_area = in_my_panel && (render_y < V_ACTIVE);

reg  [8:0] prev_render_y;
wire start_of_line = in_active_area && (render_y != prev_render_y);

// Double-buffered line buffers: 14-bit entries {prio[1:0], opaque, pal_bank[6:0], pixel[3:0]}
// 512 entries (next power-of-2 above 288)
(* ramstyle = "no_rw_check" *) reg [13:0] linebuf0 [0:511];
(* ramstyle = "no_rw_check" *) reg [13:0] linebuf1 [0:511];
(* ramstyle = "no_rw_check" *) reg [13:0] linebuf0_q, linebuf1_q;

reg        display_buf_sel;
reg        display_line_valid;
reg [13:0] display_word;
wire [8:0] display_rd_addr;    // 48 MHz: combinational, read from the line buffer into the linebufX_q register
// Prefetch next pixel; last pixel wraps to itself (already displayed)
wire [8:0] display_lookup_x = (local_x[8:0] < LAST_PIXEL[8:0]) ? (local_x[8:0] + 9'd1) : LAST_PIXEL[8:0];
// 02/11, 48 MHz: the address is no longer registered (it was the register for the timing at 96). Same gate as before.
assign display_rd_addr = in_active_area ? display_lookup_x : 9'd0;

always @(posedge clk) begin
	linebuf0_q <= linebuf0[display_rd_addr];
	linebuf1_q <= linebuf1[display_rd_addr];
end

// (display_word mux: further below, after the prep_* declarations)

// Prep state machine
reg        prep_buf_sel;
reg        prep_busy;
reg        prep_line_ready;
reg  [8:0] prep_line_y;
// 02/11, 48 MHz: in the start-of-line clock the buffer swap (start_of_line) is not registered yet, but the
// first pixel of the panel already goes through the mux: the values that the swap loads are used.
wire swap_now       = start_of_line && prep_line_ready && (prep_line_y == render_y);
wire disp_valid_eff = start_of_line ? swap_now : display_line_valid;
wire disp_sel_eff   = swap_now ? prep_buf_sel : display_buf_sel;
always @(*) begin
	if (!disp_valid_eff || !in_active_area)
		display_word = 14'd0;
	else if (disp_sel_eff)
		display_word = linebuf1_q;
	else
		display_word = linebuf0_q;
end
reg  [9:0] prep_out_x;
reg  [2:0] prep_pix_idx;
reg  [6:0] prep_pal_bank;
reg        prep_hflip;
reg [31:0] prep_tile_row;
reg        prep_linebuf_we;
reg  [8:0] prep_linebuf_addr;
reg [13:0] prep_linebuf_data;
reg        prep_layer;  // 0=Layer0 (background), 1=Layer1 (foreground)
// line to prepare for the next display line: render_y_next (CRT Shrink), set to 0 after the last one (224).
// With shrink off render_y_next = render_y+1: identical to the previous ((render_y >= V_ACTIVE-1) ? 0 : render_y+1)
// for every render_y < V_ACTIVE, the only case in which a line is prepared (start_of_line); on the swap branch
// prep_line_y == render_y, so the previous prep_next_line_y was this value too.
wire [8:0] prep_next_line_y = (render_y_next >= V_ACTIVE) ? render_y_first : render_y_next;   // 0 without interlace

// Latched scroll + ctrl per layer — captured at start of each line prep (like HBlank latch in real PC080SN)
reg  [9:0] prep_xscroll_lat  [0:1];
reg  [8:0] prep_yscroll_lat  [0:1];
reg        prep_ctrl_bit0_lat [0:1];

// Source pixel coordinates with scroll + panel offset (selects by current layer)
// MAME set_offsets(-16, 8): L0 xoff=-16, L1 xoff=+8
// MAME Y: L0 +8, L1 0
wire signed [9:0] layer_xoff = 10'sd0;
wire signed [9:0] layer_yoff = 10'sd0;

// Tile pixel extraction (packed MSB: 2 pixels per byte, MSB first)
function automatic [3:0] get_pixel;
	input [31:0] row_data;
	input        hflip;
	input [2:0]  pix_idx;
	reg [4:0] shift;
	begin
		shift = hflip ? {pix_idx, 2'b00} : {(3'd7 - pix_idx), 2'b00};
		get_pixel = (row_data >> shift) & 4'hF;
	end
endfunction

// Line preparation chain (03/11, 48 MHz): three stages working together on the tiles in sequence.
//   V: reads the tile attribute and code from VRAM (through the arbiter of the three panels);
//   Q: a slot between V and R, so V reads the next tile while R waits for the ROM;
//   R: requests the tile row from the graphics ROM and holds its data;
//   D: writes the tile pixels into the line buffer, one per clock (like P_WRITE_PIX of the previous chain).
// Same tiles in the same order (layer 0 then layer 1, from out_x 0 to LAST_PIXEL), same addresses, same pixels: the only
// change is that V and R work on the next tiles while D draws, and the cost of a tile is the largest of the ROM wait, the
// two VRAM reads and the drawing instead of their sum. With the serial chain the wireframe ships scene (attract) did not
// finish the lines of the center panel, at 48 and already at 96 MHz. Each stage hands the tile to the next one when that is free;
// at start of line all of them restart, and a VRAM or ROM read still in flight is waited for and its response discarded.
localparam [2:0] V_ATTR = 3'd0, V_WATTR = 3'd1, V_CODE = 3'd2, V_WCODE = 3'd3, V_DONE = 3'd4, V_END = 3'd5;
reg  [2:0] v_state;
reg  [9:0] v_out_x;       // first output pixel of the tile
reg        v_layer;
reg  [2:0] v_pix;         // first pixel inside the tile (fine scroll)
reg  [2:0] v_fine_y;
reg [12:0] v_index;
reg [15:0] v_attr;
reg [13:0] v_code;
reg        v_pend;        // VRAM read in flight
wire [9:0]  v_src_x      = v_out_x + X_OFFSET - prep_xscroll_lat[v_layer] + layer_xoff;
wire [8:0]  v_src_y      = prep_line_y - prep_yscroll_lat[v_layer] + layer_yoff[8:0];
wire [12:0] v_tile_index = {v_src_y[8:3], v_src_x[9:3]};
wire [10:0] v_next_x     = {1'b0, v_out_x} + 11'd8 - {8'd0, v_pix};   // first output pixel of the next tile

// Q: a tile read by V waiting for R (V works on the next tile while R waits for the ROM)
reg        q_full;
reg  [9:0] q_out_x;
reg        q_layer;
reg  [2:0] q_pix;
reg  [2:0] q_fine_y;
reg [15:0] q_attr;
reg [13:0] q_code;

localparam [1:0] R_EMPTY = 2'd0, R_REQ = 2'd1, R_FULL = 2'd2;
reg  [1:0] r_state;
reg  [9:0] r_out_x;
reg        r_layer;
reg  [2:0] r_pix;
reg  [6:0] r_pal;
reg        r_hflip;
reg [31:0] r_row;
reg        r_pend;        // ROM read in flight
reg        r_drop;

// D draws a tile with prep_out_x, prep_pix_idx, prep_tile_row, prep_hflip, prep_pal_bank, prep_layer
reg        d_active;
wire       d_last_pix = d_active && (prep_out_x == LAST_PIXEL || prep_pix_idx == 3'd7);   // last pixel of the tile
wire       d_line_end = d_active && (prep_out_x == LAST_PIXEL) && prep_layer;             // last pixel of the line
wire       d_take     = (!d_active || d_last_pix) && !d_line_end && (r_state == R_FULL);

always @(posedge clk) begin
	prep_linebuf_we <= 1'b0;
	vram_rd_req <= 1'b0;  // default: pulse off

	if (reset) begin
		vram_rd_req       <= 0;
		prev_render_y     <= 9'h1FF;
		display_buf_sel   <= 0;
		display_line_valid <= 0;
		prep_buf_sel      <= 1;
		prep_busy         <= 1;
		prep_line_ready   <= 0;
		prep_line_y       <= 0;
		prep_out_x        <= 0;
		v_state <= V_ATTR; v_out_x <= 10'd0; v_layer <= 1'b0; v_pend <= 1'b0;
		q_full <= 1'b0; r_state <= R_EMPTY; r_pend <= 1'b0; r_drop <= 1'b0; d_active <= 1'b0;
		tilerom_req       <= 0;
		tilerom_addr      <= 0;
		prep_tile_row     <= 0;
		prep_pal_bank     <= 0;
		prep_hflip        <= 0;
		prep_pix_idx      <= 0;
		prep_layer        <= 0;
		prep_xscroll_lat[0]  <= 0; prep_xscroll_lat[1]  <= 0;
		prep_yscroll_lat[0]  <= 0; prep_yscroll_lat[1]  <= 0;
		prep_ctrl_bit0_lat[0] <= 0; prep_ctrl_bit0_lat[1] <= 0;
	end else begin
		if (start_of_line) prev_render_y <= render_y;

		// Start of visible line: swap buffers if prep matches display
		if (start_of_line) begin
			// Latch scroll + ctrl for both layers at line boundary (matches real PC080SN HBlank latch)
			prep_xscroll_lat[0]   <= xscroll[0][9:0]; prep_xscroll_lat[1]   <= xscroll[1][9:0];
			prep_yscroll_lat[0]   <= yscroll[0][8:0]; prep_yscroll_lat[1]   <= yscroll[1][8:0];
			prep_ctrl_bit0_lat[0] <= ctrl[0][0];      prep_ctrl_bit0_lat[1] <= ctrl[1][0];
			if (prep_line_ready && (prep_line_y == render_y)) begin
				display_buf_sel    <= prep_buf_sel;
				display_line_valid <= 1'b1;
				prep_buf_sel       <= ~prep_buf_sel;
				prep_line_y        <= prep_next_line_y;
				prep_out_x         <= 0;
				prep_busy          <= 1;
				prep_line_ready    <= 0;
				prep_layer         <= 0;
			end else begin
				display_line_valid <= 1'b0;
				prep_line_y        <= prep_next_line_y;
				prep_out_x         <= 0;
				prep_busy          <= 1;
				prep_line_ready    <= 0;
				prep_layer         <= 0;
			end
		end

		// Preparation chain: responses in flight, start of line, then the three stages
		if (vram_rd_valid) v_pend <= 1'b0;
		if (tilerom_valid) begin r_pend <= 1'b0; r_drop <= 1'b0; end
		if (start_of_line) begin
			v_state  <= V_ATTR; v_out_x <= 10'd0; v_layer <= 1'b0;
			q_full   <= 1'b0;
			r_state  <= R_EMPTY;
			if (r_pend && !tilerom_valid) r_drop <= 1'b1;
			tilerom_req <= 1'b0;
			d_active <= 1'b0;
		end else if (prep_busy) begin
			// ---- V: attribute and code from VRAM
			case (v_state)
				V_ATTR: if (!v_pend) begin
					v_pix        <= v_src_x[2:0];
					v_fine_y     <= v_src_y[2:0];
					v_index      <= v_tile_index;
					vram_rd_addr <= {(v_layer ? 2'b10 : 2'b00), v_tile_index};   // attribute: L0 00, L1 10
					vram_rd_req  <= 1'b1;
					v_pend       <= 1'b1;
					v_state      <= V_WATTR;
				end
				V_WATTR: if (vram_rd_valid) begin v_attr <= vram_rd_data; v_state <= V_CODE; end
				V_CODE: begin
					vram_rd_addr <= {(v_layer ? 2'b11 : 2'b01), v_index};        // code: L0 01, L1 11
					vram_rd_req  <= 1'b1;
					v_pend       <= 1'b1;
					v_state      <= V_WCODE;
				end
				V_WCODE: if (vram_rd_valid) begin v_code <= vram_rd_data[13:0]; v_state <= V_DONE; end
				default: ;   // V_DONE: wait for R to take the tile; V_END: line finished
			endcase

			// ---- Q -> R: R empty and no ROM read in flight
			if (q_full && r_state == R_EMPTY && !r_pend) begin
				r_out_x <= q_out_x;
				r_layer <= q_layer;
				r_pix   <= q_pix;
				r_pal   <= q_attr[6:0];
				r_hflip <= q_attr[14] ^ prep_ctrl_bit0_lat[q_layer];
				if (q_code == 14'd0 || q_code >= 14'd12288) begin
					r_row   <= 32'd0;
					r_state <= R_FULL;
				end else begin
					tilerom_addr <= {5'd0, q_code, (q_fine_y ^ {3{q_attr[15] ^ prep_ctrl_bit0_lat[q_layer]}}), 2'b00};
					tilerom_req  <= 1'b1;
					r_pend       <= 1'b1;
					r_state      <= R_REQ;
				end
				q_full <= 1'b0;
			end

			// ---- V -> Q: Q empty, or emptied in this clock
			if (v_state == V_DONE && (!q_full || (r_state == R_EMPTY && !r_pend))) begin
				q_out_x  <= v_out_x;
				q_layer  <= v_layer;
				q_pix    <= v_pix;
				q_fine_y <= v_fine_y;
				q_attr   <= v_attr;
				q_code   <= v_code;
				q_full   <= 1'b1;
				// V moves to the next tile: end of layer 0 -> layer 1 from out_x 0; end of layer 1 -> line finished for V
				if (v_next_x > {1'b0, LAST_PIXEL}) begin
					if (!v_layer) begin v_layer <= 1'b1; v_out_x <= 10'd0; v_state <= V_ATTR; end
					else v_state <= V_END;
				end else begin
					v_out_x <= v_next_x[9:0];
					v_state <= V_ATTR;
				end
			end

			// ---- R: ROM data (the request goes back low: the port starts on the rising edge)
			if (r_state == R_REQ && tilerom_valid && !r_drop) begin
				r_row       <= tilerom_data;
				tilerom_req <= 1'b0;
				r_state     <= R_FULL;
			end

			// ---- D: one pixel per clock (Layer 0: always; Layer 1: only the opaque pixels, as before)
			if (d_active) begin
				if (prep_layer == 1'b0 || get_pixel(prep_tile_row, prep_hflip, prep_pix_idx) != 4'd0) begin
					prep_linebuf_we <= 1'b1;
					prep_linebuf_addr <= prep_out_x[8:0];
					// prio: L0=01, L2=10 (matches MAME priority bitmap values)
					prep_linebuf_data <= {(prep_layer ? 2'b10 : 2'b01),
						(get_pixel(prep_tile_row, prep_hflip, prep_pix_idx) != 4'd0),
						prep_pal_bank,
						get_pixel(prep_tile_row, prep_hflip, prep_pix_idx)};
				end
				if (prep_out_x == LAST_PIXEL) begin
					d_active <= 1'b0;
					if (prep_layer) begin            // end of layer 1: line complete
						prep_layer      <= 1'b0;
						prep_busy       <= 1'b0;
						prep_line_ready <= 1'b1;
					end
				end else begin
					prep_out_x <= prep_out_x + 10'd1;
					if (prep_pix_idx == 3'd7) d_active <= 1'b0;
					else prep_pix_idx <= prep_pix_idx + 3'd1;
				end
			end

			// ---- R -> D: D free or at the last pixel of the tile (no empty clock between two tiles)
			if (d_take) begin
				prep_tile_row <= r_row;
				prep_hflip    <= r_hflip;
				prep_pal_bank <= r_pal;
				prep_pix_idx  <= r_pix;
				prep_layer    <= r_layer;
				prep_out_x    <= r_out_x;
				d_active      <= 1'b1;
				r_state       <= R_EMPTY;
			end
		end

		// Write to line buffer
		if (prep_linebuf_we) begin
			if (prep_buf_sel)
				linebuf1[prep_linebuf_addr] <= prep_linebuf_data;
			else
				linebuf0[prep_linebuf_addr] <= prep_linebuf_data;
		end
	end
end

// =====================================================================
// Display output: line buffer -> palette -> RGB
// =====================================================================
wire [3:0] disp_pixel = display_word[3:0];
wire [6:0] disp_pal   = display_word[10:4];
wire       disp_opaque = display_word[11];
wire [1:0] disp_prio   = display_word[13:12];

// 02/11, 48 MHz: combinational palette address (it was registered for the timing at 96)
assign pal_lookup_addr = {disp_pal, disp_pixel};

// Delay opaque/prio by 2 clocks to align with pal_data:
//   Cycle N:   display_word available (combinatorial from line buffer)
//   Cycle N+1: pal_lookup_addr registered
//   Cycle N+2: pal_data registered (BRAM read)
// So opaque/prio need 2 stages to match.
reg        disp_opaque_d;
reg  [1:0] disp_prio_d;
always @(posedge clk) begin
	disp_opaque_d  <= disp_opaque;
	disp_prio_d    <= disp_prio;
end

// xBGR555 -> RGB888
wire [7:0] out_r = {pal_data[4:0],  pal_data[4:2]};
wire [7:0] out_g = {pal_data[9:5],  pal_data[9:7]};
wire [7:0] out_b = {pal_data[14:10], pal_data[14:12]};

assign tile_rgb    = {out_r, out_g, out_b};
assign tile_opaque = disp_opaque_d;    // 48 MHz: one register after display_word, like pal_data
assign tile_prio   = disp_prio_d;

// Debug: coordinate mapping probe
// Captures the mapping triad at out_x=0 and out_x=112 on first target line
// Uses existing dbg_tile_code/attr/romdata outputs (already wired to overlay)
// Format:
//   dbg_tile_code   = {6'b0, src_x[9:0]}  at out_x=0
//   dbg_tile_attr   = {3'b0, tile_index[12:0]} at out_x=0
//   dbg_tile_romdata = {src_y[8:0], prep_line_y[8:0], code_at_0[13:0]}
// (03/11) the probe read the states of the previous chain; the outputs are not connected in the top: tied to zero
always @(posedge clk) begin
	dbg_tile_code    <= 16'd0;
	dbg_tile_attr    <= 16'd0;
	dbg_tile_romdata <= 32'd0;
end


endmodule
