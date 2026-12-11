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
    Version: 2.0
    Date: 2026

*/

// pc060ha_link - Taito PC060HA, the mailbox between the 68000 (master) and the sound Z80 (slave).
//
// Written from the description of the device in MAME, src/mame/taito/taitosnd.cpp (BSD-3-Clause, copyright Philip
// Bennett), where the PC060HA is the same device as the TC0140SYT. No code of other cores is used. The behaviour is
// documented in docs/PC060HA.md; in short:
//   - each side has a port register (write only, 4 bits: the pointer of that side) and a data register;
//   - data register with pointer 0..3: one of four nibbles per direction; the pointer advances after every access;
//     writing nibble 1 or 3 sets the "full" flag of its pair, reading nibble 1 or 3 from the receiving side clears it;
//   - data register with pointer 4: read = status (bit 0, 1: pairs 0-1, 2-3 full for the slave; bit 2, 3: full for the
//     master); master write = reset request to the slave CPU (asserted while the value written is not 0);
//   - slave write of the data register with pointer 5 / 6: NMI disabled / enabled;
//   - NMI to the slave = enabled and a pair for the slave is full; at reset everything is 0 and the NMI is disabled.
//
// Bus: the two sides present level strobes of the single system clock (cs for the whole access, rd or wr inside it).
// The read data is combinational on the pointer; every effect of an access (pointer, nibble, flags) is applied in the
// clock in which its cs falls, like a register clocked by the end of the strobe. A cycle in which rd was seen is a
// read, otherwise one in which wr was seen is a write; address and write data are the last ones seen with cs high.
// When the two sides end an access in the same clock both take effect; a flag set and cleared in the same clock stays
// set (the nibble just written has not been read).
//
// Savestate: the 46 bits of ss_out are the whole state of the chip, in the layout the system already saves
// (section "PC060" of the top); the flops that follow the strobes are not part of it, they realign by themselves
// while the system is paused.
`default_nettype none

module pc060ha_link (
	input  wire        clk,
	input  wire        reset,         // synchronous, active high

	// master side: the 68000
	input  wire        main_cs,       // high for the whole access
	input  wire        main_addr,     // 0 = port register, 1 = data register
	input  wire        main_wr,       // high inside a write access
	input  wire        main_rd,       // high inside a read access
	input  wire [7:0]  main_wdata,
	output wire [7:0]  main_rdata,    // bits 7:4 are 0

	// slave side: the sound Z80
	input  wire        snd_cs,
	input  wire        snd_addr,      // 0 = port register, 1 = data register
	input  wire        snd_wr,
	input  wire        snd_rd,
	input  wire [7:0]  snd_wdata,
	output wire [7:0]  snd_rdata,     // bits 7:4 are 0

	output wire        snd_nmi_n,     // NMI to the slave CPU, active low
	output wire        snd_reset,     // reset request to the slave CPU, active high
	output wire [1:0]  dbg_snd_full,  // pairs 0-1, 2-3 full for the slave (status bits 1:0)
	output wire [1:0]  dbg_main_full, // pairs 0-1, 2-3 full for the master (status bits 3:2)

	// savestate: ss_out is the state, continuously; ss_ld (one clock) loads ss_in
	output wire [45:0] ss_out,
	input  wire        ss_ld,
	input  wire [45:0] ss_in
);

	// ---------------------------------------------------------------- state of the chip (saved)
	reg [3:0]  m_ptr;              // pointer of the master side
	reg [3:0]  s_ptr;              // pointer of the slave side
	reg [15:0] to_s;               // four nibbles from the master to the slave, nibble k in bits 4k+3:4k
	reg [15:0] to_m;               // four nibbles from the slave to the master
	reg [3:0]  st;                 // status
	reg        nmi_en;
	reg        rst_req;

	// ---------------------------------------------------------------- the accesses of the two sides
	// (these flops follow the strobes: no access in progress at reset)
	reg        m_cs_q, m_rd_seen, m_wr_seen, m_a;
	reg [3:0]  m_d;
	reg        s_cs_q, s_rd_seen, s_wr_seen, s_a;
	reg [3:0]  s_d;

	// power-up value of every flop = its reset value
	initial begin
		m_ptr = 4'd0; s_ptr = 4'd0; to_s = 16'd0; to_m = 16'd0; st = 4'd0; nmi_en = 1'b0; rst_req = 1'b0;
		m_cs_q = 1'b0; m_rd_seen = 1'b0; m_wr_seen = 1'b0; m_a = 1'b0; m_d = 4'd0;
		s_cs_q = 1'b0; s_rd_seen = 1'b0; s_wr_seen = 1'b0; s_a = 1'b0; s_d = 4'd0;
	end

	always @(posedge clk) begin
		if (reset) begin
			m_cs_q <= 1'b0; m_rd_seen <= 1'b0; m_wr_seen <= 1'b0; m_a <= 1'b0; m_d <= 4'd0;
			s_cs_q <= 1'b0; s_rd_seen <= 1'b0; s_wr_seen <= 1'b0; s_a <= 1'b0; s_d <= 4'd0;
		end else begin
			m_cs_q <= main_cs;
			if (main_cs) begin
				m_a <= main_addr;
				if (main_rd) m_rd_seen <= 1'b1;
				if (main_wr) begin m_wr_seen <= 1'b1; m_d <= main_wdata[3:0]; end
			end else begin
				m_rd_seen <= 1'b0; m_wr_seen <= 1'b0;
			end
			s_cs_q <= snd_cs;
			if (snd_cs) begin
				s_a <= snd_addr;
				if (snd_rd) s_rd_seen <= 1'b1;
				if (snd_wr) begin s_wr_seen <= 1'b1; s_d <= snd_wdata[3:0]; end
			end else begin
				s_rd_seen <= 1'b0; s_wr_seen <= 1'b0;
			end
		end
	end

	wire m_end = m_cs_q & ~main_cs;                 // the clock in which the access of the master ends
	wire m_rd  = m_end & m_rd_seen & m_a;           // read of the data register
	wire m_wp  = m_end & ~m_rd_seen & m_wr_seen & ~m_a;   // write of the port register
	wire m_wd  = m_end & ~m_rd_seen & m_wr_seen &  m_a;   // write of the data register
	wire s_end = s_cs_q & ~snd_cs;
	wire s_rd  = s_end & s_rd_seen & s_a;
	wire s_wp  = s_end & ~s_rd_seen & s_wr_seen & ~s_a;
	wire s_wd  = s_end & ~s_rd_seen & s_wr_seen &  s_a;

	wire m_slot = (m_ptr[3:2] == 2'b00);            // pointer 0..3: a nibble
	wire s_slot = (s_ptr[3:2] == 2'b00);

	always @(posedge clk) begin
		if (reset) begin
			m_ptr <= 4'd0; s_ptr <= 4'd0; to_s <= 16'd0; to_m <= 16'd0; st <= 4'd0; nmi_en <= 1'b0; rst_req <= 1'b0;
		end else if (ss_ld) begin
			to_s    <= ss_in[15:0];
			to_m    <= ss_in[31:16];
			nmi_en  <= ~ss_in[32];
			rst_req <= ss_in[33];
			st      <= {ss_in[35:34], ss_in[37:36]};
			s_ptr   <= ss_in[41:38];
			m_ptr   <= ss_in[45:42];
		end else begin
			// master side
			if (m_wp) m_ptr <= m_d;
			if (m_wd) begin
				if (m_slot) begin to_s[{m_ptr[1:0], 2'b00} +: 4] <= m_d; m_ptr <= m_ptr + 4'd1; end
				else if (m_ptr == 4'd4) rst_req <= (m_d != 4'd0);
			end
			if (m_rd && m_slot) m_ptr <= m_ptr + 4'd1;
			// slave side
			if (s_wp) s_ptr <= s_d;
			if (s_wd) begin
				if (s_slot) begin to_m[{s_ptr[1:0], 2'b00} +: 4] <= s_d; s_ptr <= s_ptr + 4'd1; end
				else if (s_ptr == 4'd5) nmi_en <= 1'b0;
				else if (s_ptr == 4'd6) nmi_en <= 1'b1;
			end
			if (s_rd && s_slot) s_ptr <= s_ptr + 4'd1;
			// status: the reads of the receiving side clear, the writes set; a set in the same clock prevails
			if (s_rd && s_ptr == 4'd1) st[0] <= 1'b0;
			if (s_rd && s_ptr == 4'd3) st[1] <= 1'b0;
			if (m_rd && m_ptr == 4'd1) st[2] <= 1'b0;
			if (m_rd && m_ptr == 4'd3) st[3] <= 1'b0;
			if (m_wd && m_ptr == 4'd1) st[0] <= 1'b1;
			if (m_wd && m_ptr == 4'd3) st[1] <= 1'b1;
			if (s_wd && s_ptr == 4'd1) st[2] <= 1'b1;
			if (s_wd && s_ptr == 4'd3) st[3] <= 1'b1;
		end
	end

	// ---------------------------------------------------------------- read data: nibble, status or 0
	function [3:0] rd_val(input [3:0] ptr, input [15:0] nib, input [3:0] status);
		begin
			if (ptr[3:2] == 2'b00) rd_val = nib[{ptr[1:0], 2'b00} +: 4];
			else if (ptr == 4'd4)  rd_val = status;
			else                   rd_val = 4'd0;
		end
	endfunction

	assign main_rdata = {4'd0, main_addr ? rd_val(m_ptr, to_m, st) : 4'd0};
	assign snd_rdata  = {4'd0, snd_addr  ? rd_val(s_ptr, to_s, st) : 4'd0};

	assign snd_nmi_n     = ~(nmi_en & (st[0] | st[1]));
	assign snd_reset     = rst_req;
	assign dbg_snd_full  = st[1:0];
	assign dbg_main_full = st[3:2];

	// ---------------------------------------------------------------- savestate layout (46 bits, unchanged)
	//  15:0  nibbles for the slave      31:16 nibbles for the master      32 NMI disabled      33 reset request
	//  35:34 full for the master (pairs 0-1, 2-3)      37:36 full for the slave      41:38 slave pointer
	//  45:42 master pointer
	assign ss_out = {m_ptr, s_ptr, st[1:0], st[3:2], rst_req, ~nmi_en, to_m, to_s};

endmodule

`default_nettype wire
