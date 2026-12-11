// This file is part of rmYamahaSSG_PSG, a Yamaha YM2149 / AY-3-8910 sound generator in SystemVerilog.
// Copyright (c) 2026 Umberto Parisi (rmonic79)
//
// rmYamahaSSG_PSG is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
// License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
// later version. It is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details: LICENSE in the root of the repository, or <https://www.gnu.org/licenses/>.
//
// A commercial license, for use without the obligations of the GPL (for example in closed-source products), is
// available from the author, who can also be contacted for other licensing needs.

// rmYM2149_dcrm - DC removal of an SSG channel output: a first-order high-pass made of an exponential average of the input,
// subtracted from the input. One instance per channel; the host gives it a sample strobe.
//
// At every strobe, with every shift arithmetic (floor), the step of the mean and the output both rounded:
//   m <= m + (((x << FRAC) - m + 2^(TAU-1)) >>> TAU)      mean, FRAC fractional bits, time constant 2^TAU strobes
//   y <= sat(x - ((m_new + 2^(FRAC-1)) >>> FRAC))         with the new mean; saturated to the signed range of XW bits
// The rounded step stops when the mean is within 2^(TAU-1) of its target x << FRAC; with FRAC > TAU that is less than half an
// output step, so after any change of a constant input the output returns to exactly 0, from above and from below.
// Defaults: XW 9, FRAC 11, TAU 10 (1024 strobes, 5.3 ms at 192 kHz), output range -256..255. The same arithmetic is used by the
// author's software ports of the same machines, so that an FPGA core and its software port give the same samples
// (docs/03-dc-removal.md). Requires FRAC > TAU.
//
// Implementation: the register holds the mean plus half an output step, mb = m + 2^(FRAC-1) (2^(FRAC-1) after reset). Then
// the rounding of the output is a plain bit selection, mb >>> FRAC, and the two rounding constants of the step,
// 2^(FRAC-1) + 2^(TAU-1) < 2^FRAC, fill the low bits of x << FRAC, which are zero: no adder for either rounding.
// y is zero until the first strobe and is registered (it changes one clock after the strobe).
//
// Widths: the mean lies within 2^(TAU-1) of the span of its targets x << FRAC, so it takes XW + FRAC bits (biased included);
// the difference one more; x - (mb >>> FRAC) takes XW + 1 bits before the saturation.
module rmYM2149_dcrm #(
    parameter int XW   = 9,     // width of x and y (signed)
    parameter int FRAC = 11,    // fractional bits of the mean (must be greater than TAU)
    parameter int TAU  = 10     // time constant: 2^TAU strobes
) (
    input  logic                 clk,
    input  logic                 rst,      // synchronous, active high: mean to zero, output to zero
    input  logic                 sample,   // sample strobe (one clock)
    input  logic signed [XW-1:0] x,        // channel level, sampled at the strobe
    output logic signed [XW-1:0] y         // level without its mean
);
    localparam int MW = XW + FRAC;
    localparam int DW = MW + 1;
    localparam logic [FRAC-1:0] KR = FRAC'((1 << (FRAC - 1)) + (1 << (TAU - 1)));   // the two rounding constants
    localparam logic signed [MW-1:0] MB0 = MW'(1 << (FRAC - 1));                    // mb of a zero mean

    logic signed [MW-1:0] mb, mb_n;
    logic signed [DW-1:0] d;
    logic signed [XW-1:0] mh, y_n;
    logic signed [XW:0]   v;

    always_comb begin
        d    = {x[XW-1], x, KR} - {mb[MW-1], mb};                 // (x << FRAC) - m + 2^(TAU-1)
        mb_n = mb + MW'(d >>> TAU);                               // the step is at most 2^(DW-1-TAU): it fits
        mh   = mb_n[MW-1:FRAC];                                   // (m_new + 2^(FRAC-1)) >>> FRAC
        v    = {x[XW-1], x} - {mh[XW-1], mh};
        y_n  = (v[XW] != v[XW-1]) ? {v[XW], {(XW-1){~v[XW]}}} : v[XW-1:0];   // saturation
    end

    always_ff @(posedge clk) begin
        if (rst)         begin mb <= MB0;  y <= '0;  end
        else if (sample) begin mb <= mb_n; y <= y_n; end
    end
    initial begin mb = MB0; y = '0; end
endmodule
