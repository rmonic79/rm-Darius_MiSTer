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

// ss_chip_slave.sv -- savestate bus (ssbus) slave for the internal savestate of an audio chip
// (rmYM2203, rmMSM5205): ports ss_addr / ss_wdata / ss_we / ss_rdata, 32-bit words.
//
// Chip constraints, honoured here:
//   - the chip must be STOPPED (cen at 0) before saving or restoring. The transfer happens inside the clean
//     pause, where the chips' cen is already gated by the pause: this module does NOT wake it up;
//   - with the chip stopped, a read is valid within 8 clocks of ss_addr (rmYM2203; rmMSM5205 reads combinationally);
//   - two writes spaced 12 clocks apart (rmYM2203; rmMSM5205 writes in one clock).
// The savestate master allows 15 clocks for the ack of the size request only (memory_stream.sv,
// query_delay), which is answered on the next clock; reads and writes wait for the ack without limit.
//
// The ssbus address IS the chip address: 2^AW words. The chips guarantee that addresses without
// content read zero and do not write, so there is no need to compress the map.
// Steps: present the address, write pulse, wait, ack. The address is presented in a cycle of its own:
// the chip samples ss_addr on the same edge as the ss_we pulse, so it must already be stable.

module ss_chip_slave #(
	parameter int SS_IDX  = 0,
	parameter int AW      = 10,         // width of the chip's ss_addr
	parameter int RD_WAIT = 10,         // wait before answering a read (rmYM2203: within 8)
	parameter int WR_WAIT = 13          // clocks between two writes (rmYM2203: 12)
) (
	input  wire          clk,
	input  wire          rst,

	output reg  [AW-1:0] ss_addr,
	output reg    [31:0] ss_wdata,
	output reg           ss_we,
	input  wire   [31:0] ss_rdata,

	ssbus_if.slave       ssbus
);

	localparam int SIZE = 1 << AW;

	wire sel = ssbus.access(SS_IDX);

	localparam [1:0] P_ADDR = 2'd0, P_WE = 2'd1, P_WAIT = 2'd2, P_ACK = 2'd3;

	reg [1:0] st = P_ADDR;
	reg [3:0] wc = 4'd0;

	initial begin
		ss_addr  = '0;
		ss_wdata = 32'd0;
		ss_we    = 1'b0;
	end

	always @(posedge clk) begin
		ssbus.setup(SS_IDX, SIZE, 2);   // width 2 = 32 bit
		ss_we <= 1'b0;

		if (rst) begin
			st <= P_ADDR; wc <= 4'd0;
		end else if (!sel) begin
			st <= P_ADDR; wc <= 4'd0;
		end else begin
			case (st)
				P_ADDR: begin
					ss_addr  <= ssbus.addr[AW-1:0];
					ss_wdata <= ssbus.data[31:0];
					wc       <= 4'd0;
					st       <= P_WE;
				end

				P_WE: begin
					ss_we <= ssbus.write;
					st    <= P_WAIT;
				end

				P_WAIT: begin
					wc <= wc + 4'd1;
					if (wc >= (ssbus.write ? WR_WAIT[3:0] : RD_WAIT[3:0])) st <= P_ACK;
				end

				default: begin
					if (ssbus.write)     ssbus.write_ack(SS_IDX);
					else if (ssbus.read) ssbus.read_response(SS_IDX, {32'd0, ss_rdata});
				end
			endcase
		end
	end

endmodule
