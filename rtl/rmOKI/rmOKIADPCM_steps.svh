// This file is part of rmOKI_MSM_ADPCM, the OKI MSM5205 / MSM5218 / MSM6258 / MSM6295 / MSM6585 ADPCM speech chips in SystemVerilog.
// Copyright (c) 2026 Umberto Parisi (rmonic79)
//
// rmOKI_MSM_ADPCM is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
// License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
// later version. It is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details: LICENSE in the root of the repository, or <https://www.gnu.org/licenses/>.
//
// A commercial license, for use without the obligations of the GPL (for example in closed-source products), is
// available from the author, who can also be contacted for other licensing needs.

// ---------------------------------------------------------------------------
// rtl/rmOKIADPCM_steps.svh  -  the step table of the OKI/MSM ADPCM family
//
// PROVENANCE OF THE 539 BITS, kept here beside the numbers:
//   49 entries [MEASURED], extracted AT THE PINS of two independent references, in
//   two different languages, with the md5 of the increments coinciding (docs/06,
//   climb B). The NUMBER of entries rests on the plateau at the top, which is a
//   behaviour of those implementations and not a printed datum.
//   CONFIRMED against the printed data by docs/07: three amplitudes of the
//   manufacturer reproduced at -0.6 %, -1.2 % and +1.6 % on a tolerance of +-10 %,
//   with an exact 6-sample periodicity.
//   The FORM of the law comes from a FAMILY OF RULES declared BEFORE the run,
//   derived from the printed formula alone ([87] p. 11), with the declared help of
//   general knowledge as a GENERATOR OF HYPOTHESES and the MEASUREMENT as the
//   discriminant: 49 steps out of 49 for the "per term" form, at most 32 out of 49
//   for the whole single-truncation family.
//   The expected interval had been declared before the run ([2, 32]) and the
//   measurement CAME OUT OF IT: the 49 was not written to please the expectation.
//   Method authorised by the author on 2026-09-29: "a black box: only the output is
//   analysed, never the code, as done with the 68000" (SPECIFICATION section 6.1).
//   Gap 0 against those references is NOT a proof of correctness (section 2.3):
//   the proof is the green gates, and docs/07.
//
// DECLARATION OF COINCIDENCE (SPECIFICATION section 7.8 point 4, goes in the release):
//   P_NSTEP = 49 coincides with one of the two dimensions exposed by accident by the
//   synthesis notes recorded in the development notes (not part of this repository). It does not come from there: it comes out of
//   climb B of docs/06, it is reproducible from the log, and it would have been
//   written the same had it been different - the expected value declared before the
//   run was [2, 32], and the measurement came out of it.
//
// The table holds S = 4D: D does NOT exist as a signal (SPECIFICATION section 0.2.1).
// ONE ROM only, shared between the channels, never replicated (SPECIFICATION section 2.2).
// This file is included ONLY by the core (rmOKIADPCM_core.sv), inside the module.
// ---------------------------------------------------------------------------

localparam int P_NSTEP  = 49;                  // [MEASURED] docs/06
localparam int P_STEP_W = 11;                  // [COMPUTED] from max = 1552 < 2048
localparam int IXW      = $clog2(P_NSTEP);     // [COMPUTED] = 6

// The 49 measured values (docs/06, identical on the two references), index 0..48.
localparam logic [P_STEP_W-1:0] P_STEP_TBL_MEAS [0:P_NSTEP-1] = '{
      11'd16,   11'd17,   11'd19,   11'd21,   11'd23,   11'd25,   11'd28,
      11'd31,   11'd34,   11'd37,   11'd41,   11'd45,   11'd50,   11'd55,
      11'd60,   11'd66,   11'd73,   11'd80,   11'd88,   11'd97,   11'd107,
      11'd118,  11'd130,  11'd143,  11'd157,  11'd173,  11'd190,  11'd209,
      11'd230,  11'd253,  11'd279,  11'd307,  11'd337,  11'd371,  11'd408,
      11'd449,  11'd494,  11'd544,  11'd598,  11'd658,  11'd724,  11'd796,
      11'd876,  11'd963,  11'd1060, 11'd1166, 11'd1282, 11'd1411, 11'd1552
};

// Index offset, indexed by the THREE MAGNITUDE BITS m = {B2,B1,B0}.
// EIGHT entries, not sixteen: [MEASURED] docs/06, the jump does NOT depend on the
// sign (342 and 350 comparisons, zero discrepancies).
localparam logic signed [4:0] P_IDX_DELTA_MEAS [0:7] = '{
      -5'sd1, -5'sd1, -5'sd1, -5'sd1, 5'sd2, 5'sd4, 5'sd6, 5'sd8
};

// DEGENERATE table of the bench only (P_TBL_SRC = TBL_FLAT, SPECIFICATION section 3.7):
// every entry at the minimum step and identity update. An elaboration guard in the
// core makes it illegal to compile it without RM_BANCO.
localparam int P_STEP_MIN = 16;                // = P_STEP_TBL_MEAS[0], D = 4 units [COMPUTED] 5 mV
localparam logic [P_STEP_W-1:0] P_STEP_TBL_FLAT [0:P_NSTEP-1] = '{default: P_STEP_W'(P_STEP_MIN)};
localparam logic signed [4:0]   P_IDX_DELTA_FLAT [0:7]        = '{default: 5'sd0};

localparam int P_RST_IDX   = 0;   // [MEASURED] on the 5205 reference, [UNKNOWN] on the chip: SPECIFICATION section 0.4
localparam bit P_IDX_CLAMP = 1;   // held at 48 [MEASURED], held at 0 [COMPUTED]: SPECIFICATION section 0.4

// Elaboration checks (SPECIFICATION section 5 step 1): if one of these does not
// hold, the table has been altered and it does not compile. They are realised in
// the core (rmOKIADPCM_core.sv, block g_chk_tbl) with the function below.
//   P_STEP_TBL[0] == 16                              (the minimum step, D = 4 units)
//   P_STEP_TBL strictly increasing over 49 entries
//   1.875 * P_STEP_TBL[48] = 2910 fits in W_ACC bits   (2910 < 4096)
function automatic bit rm_steps_ok();
    bit ok;
    ok = (P_STEP_TBL_MEAS[0] == 11'd16);
    for (int i = 1; i < P_NSTEP; i++)
        if (!(P_STEP_TBL_MEAS[i] > P_STEP_TBL_MEAS[i-1])) ok = 1'b0;
    // 2910 = 1552 + 776 + 388 + 194 < 4096 (12 bits); at 3 bits 5044 < 8192 (13 bits)
    if ((int'(P_STEP_TBL_MEAS[P_NSTEP-1]) * 15) / 8 >= 4096) ok = 1'b0;
    return ok;
endfunction
