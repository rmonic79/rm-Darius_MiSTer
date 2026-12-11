// SPDX-License-Identifier: GPL-3.0-or-later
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

// darius_cpu_node — one 68000 of the core (main or sub): rm68000 inside cpu68000_bridge, with the registered reset and the IPL.
// The CPU phases and DTACK are produced inside the processor (m68k_cpu_dt_si) from the divider clk_num/clk_den.

module darius_cpu_node
(
	input  wire        clk,
	input  wire        reset,
	input  wire        soft_reset,
	input  wire        halt_n,
	input  wire  [6:0] clk_num,
	input  wire  [7:0] clk_den,
	input  wire  [2:0] ipl_n,
	input  wire [15:0] bus_din,
	input  wire        bus_cs,
	input  wire        bus_busy,
	output wire [23:0] bus_addr,
	output wire        bus_asn,
	output wire        bus_rnw,      // read access in progress
	output wire  [1:0] bus_dsn,
	output wire [15:0] bus_dout,
	output wire  [2:0] fc,           // function code of the processor (savestate)
	output wire        iack,
	output wire        cenb          // phi2 enable of the processor after the pause gate (savestate)
);

// The reset of the core reaches the processor registered here: one clock later for the whole node, so no cycle of the
// processor changes. It powers up active.
reg rst_q = 1'b1;
always @(posedge clk) rst_q <= reset | soft_reset;

// The pause is registered inside m68k_cpu_dt_si, together with the AND with the phases: only halt_n goes through.
cpu68000_bridge u_bridge (
	.clk      (clk),
	.reset    (rst_q),
	.clk_num  (clk_num),
	.clk_den  (clk_den),
	.bus_rdata(bus_din),
	.bus_cs   (bus_cs),
	.bus_busy (bus_busy),
	.pause_n  (halt_n),
	.irq_level(~ipl_n),
	.bus_addr (bus_addr),
	.bus_rd   (bus_rnw),
	.bus_wdata(bus_dout),
	.bus_asn  (bus_asn),
	.bus_dsn  (bus_dsn),
	.fc       (fc),
	.iack     (iack),
	.cenb     (cenb)
);

endmodule
