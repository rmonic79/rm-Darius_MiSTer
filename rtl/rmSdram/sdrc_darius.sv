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

//============================================================================
// sdrc_darius -- the Darius SDRAM controller, built on sdrc.
//
// Four toggle ports, with the names and the order used by Template.sv, and four graphics ports.
// Inside: one sdrc_job per port (eight in all) on an sdrc with N_PORTS = NP = NT + NG = 8.
//
// The client protocol does NOT change: req and ack are TOGGLE-based
// (request pending = req != ack; served = ack follows req), and the read
// data is valid in the cycle in which ack catches up with req, as before.
//
// What changes underneath (measured, not promised):
//  - rows stay OPEN, one for each of the 8 banks (2 chips x 4; with one chip, N_CHIPS = 1, 4 banks):
//    if the row is needed again, the activation is skipped. Operations stay
//    ONE AT A TIME, as before: this is not a pipelined controller.
//  - write buffer: ROM loading no longer blocks the readers,
//    with a coherency check if a read hits a queued write;
//  - both chips of the 128 MB board, or (N_CHIPS = 1, COL_BITS = 9) a single one, which runs on every board;
//  - sdrc generates no clock toward the RAM: SDRAM_CLK comes from a dedicated,
//    phase-shifted PLL output, and that is what makes it possible at 96 MHz
//    to capture the read data (see the end of the file).
//
// prio_mode no longer has any effect: sdrc arbitrates by age
// (AGE_MAX) plus the urgent signal, which is not used here. The port is kept so
// as not to touch Template.sv.
//
// Graphics ports (02/11): the three panels and the sprites each have their own
// sdrc port, with no arbiter in front, so their reads are in flight together and
// sdrc overlaps the banks. Each 32-bit read is ONE 2-word job (before:
// two 16-bit accesses in series). Protocol toward the renderers:
// level req with the byte address, a one-cycle
// valid pulse with the data {word a, word a+1}. Addresses as in
// sdram_bridge: word = byte[23:1] + base (panels: TILE_BASE 0, sprites:
// SPRITE_BASE $080000), then {2'b00, [21:0]}.
//============================================================================

module sdrc_darius #(
	parameter int CLK_KHZ      = 96000,   // clk_sys of the Darius PLL
	// clock from the PLL: deterministic delay (PLL + pin) plus the programmed phase
	parameter int TCKO_SLOW_PS = 8148,    // 4948 of phase + ~3200 of output, slow corner
	parameter int TCKO_FAST_PS = 7748,    // 4948 of phase + ~2800 of output, fast corner
	// SDRAM_DQ input (pin setup/hold) of the build: the default values are those of sdrc
	parameter int TSU_SLOW_PS  = -584,
	parameter int TH_SLOW_PS   = 3737,
	parameter int TSU_FAST_PS  = 248,
	parameter int TH_FAST_PS   = 1716,
	parameter int CMD_STAGE    = 1,       // 1: command stage (needed at 96); 0: one cycle less latency
	parameter int AGE_MAX      = 64,      // cycles before a request goes ahead of the open rows
	// board (02/11, see the sdrc header): 2 chips and column 10 = the 128 MB one; 1 chip and column 9 = runs on
	// all of them (32, 64, 128 MB). With one chip the 32 MB board may carry the W9825G6KH: tRRD, tWR, tMRD of two clocks.
	parameter int N_CHIPS      = 2,
	parameter int COL_BITS     = 10,
	parameter int T_RRD_PS     = 14000,
	parameter int T_WR_PS      = 14000,
	parameter int T_MRD_PS     = 14000,
	parameter int INIT_REFS    = 2        // power-up AUTO REFRESH: 2 for the Alliance parts, 8 for the W9825G6KH
)(
	inout      [15:0] SDRAM_DQ,
	output     [12:0] SDRAM_A,
	output            SDRAM_DQML,
	output            SDRAM_DQMH,
	output      [1:0] SDRAM_BA,
	output            SDRAM_nCS,
	output            SDRAM_nWE,
	output            SDRAM_nRAS,
	output            SDRAM_nCAS,
	output            SDRAM_CLK,
	output            SDRAM_CKE,
	output            ready,

	input             clk_ram,   // phase-shifted clk from the PLL (at 48 MHz half a period, 10417 ps): goes to the pin
	input             init,
	input             clk,
	input       [1:0] prio_mode,

	input      [24:1] addr0,
	input             wrl0,
	input             wrh0,
	input      [15:0] din0,
	output     [15:0] dout0,
	input             req0,
	output reg        ack0 = 0,

	input      [24:1] addr1,
	input             wrl1,
	input             wrh1,
	input      [15:0] din1,
	output     [15:0] dout1,
	input             req1,
	output reg        ack1 = 0,

	input      [24:1] addr2,
	input             wrl2,
	input             wrh2,
	input      [15:0] din2,
	output     [15:0] dout2,
	input             req2,
	output reg        ack2 = 0,

	input      [24:1] addr3,
	input             wrl3,
	input             wrh3,
	input      [15:0] din3,
	output     [15:0] dout3,
	input             req3,
	output reg        ack3 = 0,

	// graphics ports: 0 = left panel, 1 = center, 2 = right, 3 = sprites
	input       [3:0] gfx_req,     // level, high as long as the data is needed
	input      [95:0] gfx_addr,    // 4 x byte address (24 bits)
	output    [127:0] gfx_data,    // 4 x 32 bits, {word a, word a+1}
	output      [3:0] gfx_valid    // one-cycle pulse, together with the data
);

	localparam int NT       = 4;     // toggle ports (download, CPU main, CPU sub, free)
	localparam int NG       = 4;     // graphics ports
	localparam int NP       = NT + NG;
	localparam int ADR_BITS = 24;    // word address, as addr0[24:1]
	localparam int LEN_BITS = 4;

	wire rst_n = ~init;

	// prio_mode unused: sdrc arbitrates by age.
	wire [1:0] unused_prio = prio_mode;

	// --- client side, packed --------------------------------------------
	wire [ADR_BITS-1:0] c_adr  [0:NT-1];
	wire         [15:0] c_din  [0:NT-1];
	wire          [1:0] c_bsel [0:NT-1];
	wire                c_req  [0:NT-1];
	wire                c_we   [0:NT-1];
	reg                 c_ack  [0:NT-1];
	reg          [15:0] c_dout [0:NT-1];

	assign c_adr[0] = addr0; assign c_din[0] = din0; assign c_bsel[0] = {wrh0, wrl0};
	assign c_adr[1] = addr1; assign c_din[1] = din1; assign c_bsel[1] = {wrh1, wrl1};
	assign c_adr[2] = addr2; assign c_din[2] = din2; assign c_bsel[2] = {wrh2, wrl2};
	assign c_adr[3] = addr3; assign c_din[3] = din3; assign c_bsel[3] = {wrh3, wrl3};

	assign c_req[0] = req0;  assign c_we[0] = wrl0 | wrh0;
	assign c_req[1] = req1;  assign c_we[1] = wrl1 | wrh1;
	assign c_req[2] = req2;  assign c_we[2] = wrl2 | wrh2;
	assign c_req[3] = req3;  assign c_we[3] = wrl3 | wrh3;

	assign dout0 = c_dout[0];
	assign dout1 = c_dout[1];
	assign dout2 = c_dout[2];
	assign dout3 = c_dout[3];

	always @(*) begin
		ack0 = c_ack[0];
		ack1 = c_ack[1];
		ack2 = c_ack[2];
		ack3 = c_ack[3];
	end

	// --- sdrc ports, packed ---------------------------------------------
	wire          [NP-1:0] p_req, p_we, p_ready, p_rvalid;
	wire       [NP*26-1:0] p_addr;
	wire [NP*LEN_BITS-1:0] p_len;
	wire       [NP*32-1:0] p_wdata;
	wire        [NP*4-1:0] p_wbe;
	wire            [15:0] p_rdata;

	genvar g;
	generate
		for (g = 0; g < NT; g = g + 1) begin : gp
			// From toggle to pulse: a job starts when there is a
			// pending request and one is not already being served. The
			// `serving` gate guarantees ONE job per req toggle.
			reg  serving = 1'b0;
			wire pend  = (c_req[g] != c_ack[g]);
			wire busy;
			wire done;
			wire start = pend & ~serving & ~busy;

			wire [15:0] j_rdat;

			always @(posedge clk) begin
				if (init) begin
					serving   <= 1'b0;
					c_ack[g]  <= 1'b0;
					c_dout[g] <= 16'h0;
				end else begin
					if (start) serving <= 1'b1;
					if (done) begin
						serving   <= 1'b0;
						c_ack[g]  <= c_req[g];   // served
						c_dout[g] <= j_rdat;     // valid at done
					end
				end
			end

			sdrc_job #(
				.ADR_BITS (ADR_BITS),
				.BL_BITS  (1),
				.LEN_BITS (LEN_BITS),
				.FIXED1   (1)            // one word per access, as before
			) u_job (
				.clk      (clk),
				.rst_n    (rst_n),
				.adr      (c_adr[g]),
				.rd       (start & ~c_we[g]),
				.wr       (start &  c_we[g]),
				.blen     (1'b1),
				.bsel     (c_bsel[g]),
				.wdat     (c_din[g]),
				.rdat     (j_rdat),
				.rval     (),
				.bnum     (),
				.done     (done),
				.busy     (busy),

				.p_req    (p_req[g]),
				.p_we     (p_we[g]),
				.p_addr   (p_addr[g*26 +: 26]),
				.p_len    (p_len[g*LEN_BITS +: LEN_BITS]),
				.p_wdata  (p_wdata[g*32 +: 32]),
				.p_wbe    (p_wbe[g*4 +: 4]),
				.p_ready  (p_ready[g]),
				.p_rdata  (p_rdata),
				.p_rvalid (p_rvalid[g])
			);
		end

		// --- graphics ports: one per client, one 2-word job per read ---
		for (g = 0; g < NG; g = g + 1) begin : gg
			localparam int        P    = NT + g;                              // sdrc port
			localparam [23:0]     BASE = (g == 3) ? 24'h080000 : 24'h000000;  // SPRITE_BASE / TILE_BASE of sdram_bridge

			reg         req_q = 1'b0;      // req of the previous cycle: the rising edge opens the read
			reg         go    = 1'b0;      // rd pulse toward the job, the cycle after the edge
			reg  [23:0] adr   = 24'd0;     // word address of the read (the job takes it at start)
			reg  [15:0] w_hi  = 16'd0;     // word 0 (address a)
			reg  [15:0] w_lo  = 16'd0;     // word 1 (address a+1)
			reg  [31:0] dat   = 32'd0;
			reg         val   = 1'b0;

			wire        j_rval, j_done, j_busy;
			wire [15:0] j_rdat;
			wire  [0:0] j_bnum;
			wire [23:0] word = {1'b0, gfx_addr[g*24+1 +: 23]} + BASE;     // as gfx_addr of sdram_bridge

			always @(posedge clk) begin
				if (init) begin
					req_q <= 1'b0;
					go    <= 1'b0;
					val   <= 1'b0;
				end else begin
					req_q <= gfx_req[g];
					go    <= 1'b0;
					val   <= 1'b0;
					if (gfx_req[g] & ~req_q) begin
						adr <= {2'b00, word[21:0]};   // bank 0 forced, as in sdram_bridge
						go  <= 1'b1;
					end
					if (j_rval) begin
						if (j_bnum == 1'b0) w_hi <= j_rdat;
						else                w_lo <= j_rdat;
					end
					if (j_done) begin              // the cycle after the last word
						dat <= {w_hi, w_lo};
						val <= 1'b1;
					end
				end
			end

			assign gfx_data[g*32 +: 32] = dat;
			assign gfx_valid[g]         = val;

			sdrc_job #(
				.ADR_BITS (ADR_BITS),
				.BL_BITS  (1),
				.LEN_BITS (LEN_BITS),
				.FIXED1   (0),
				.HAS_RD   (1),
				.HAS_WR   (0)              // read only (same in the WR_PORTS of sdrc)
			) u_job (
				.clk      (clk),
				.rst_n    (rst_n),
				.adr      (adr),
				.rd       (go),
				.wr       (1'b0),
				.blen     (1'b0),          // 0 = 2^BL_BITS = 2 words
				.bsel     (2'b00),
				.wdat     (16'h0),
				.rdat     (j_rdat),
				.rval     (j_rval),
				.bnum     (j_bnum),
				.done     (j_done),
				.busy     (j_busy),

				.p_req    (p_req[P]),
				.p_we     (p_we[P]),
				.p_addr   (p_addr[P*26 +: 26]),
				.p_len    (p_len[P*LEN_BITS +: LEN_BITS]),
				.p_wdata  (p_wdata[P*32 +: 32]),
				.p_wbe    (p_wbe[P*4 +: 4]),
				.p_ready  (p_ready[P]),
				.p_rdata  (p_rdata),
				.p_rvalid (p_rvalid[P])
			);
		end
	endgenerate

	// --- the controller --------------------------------------------------
	sdrc #(
		.CLK_KHZ  (CLK_KHZ),
		.N_PORTS  (NP),
		.LEN_BITS (LEN_BITS),
		.MAP      (1),
		.WR_PORTS ({{NG{1'b0}}, {NT{1'b1}}}),   // the graphics ports do not write
		.CMD_STAGE(CMD_STAGE),
		.AGE_MAX  (AGE_MAX),
		.N_CHIPS  (N_CHIPS),
		.COL_BITS (COL_BITS),
		.T_RRD_PS (T_RRD_PS),
		.T_WR_PS  (T_WR_PS),
		.T_MRD_PS (T_MRD_PS),
		.INIT_REFS(INIT_REFS),
		// clock from the PLL: deterministic delay (PLL + pin) plus the programmed
		// phase. They replace the values of the output path, which at
		// 96 MHz left the capture window empty.
		.TCKO_SLOW_PS (TCKO_SLOW_PS),
		.TCKO_FAST_PS (TCKO_FAST_PS),
		.TSU_SLOW_PS  (TSU_SLOW_PS),
		.TH_SLOW_PS   (TH_SLOW_PS),
		.TSU_FAST_PS  (TSU_FAST_PS),
		.TH_FAST_PS   (TH_FAST_PS)
	) u_sdrc (
		.clk         (clk),
		.rst_n       (rst_n),
		.ready       (ready),

		.req         (p_req),
		.we          (p_we),
		.urgent      ({NP{1'b0}}),
		.addr        (p_addr),
		.len         (p_len),
		.wdata       (p_wdata),
		.wbe         (p_wbe),
		.port_ready  (p_ready),
		.rdata       (p_rdata),
		.rvalid      (p_rvalid),

		.sdram_ncs   (SDRAM_nCS),
		.sdram_nras  (SDRAM_nRAS),
		.sdram_ncas  (SDRAM_nCAS),
		.sdram_nwe   (SDRAM_nWE),
		.sdram_ba    (SDRAM_BA),
		.sdram_a     (SDRAM_A),
		.sdram_dqm   ({SDRAM_DQMH, SDRAM_DQML}),
		.sdram_dq    (SDRAM_DQ)
	);

	// --- pins that sdrc does not generate --------------------------------
	// SDRAM_CLK comes from a dedicated PLL output, phase-shifted by 5000 ps
	// (4948: the legal PLL value closest to half a period, and the one with
// the best margin). Compared with ~clk brought out through an
	// output path, the delay is deterministic instead of varying by
	// 5.5 ns across the corners: that is what reopens the capture window at
	// 96 MHz and makes it fall on a RISING edge (CAP_H = 6, margin
	// 1576 ps), hence without using the negedge register of sdrc.
	assign SDRAM_CLK = clk_ram;
	assign SDRAM_CKE = 1'b1;

endmodule
