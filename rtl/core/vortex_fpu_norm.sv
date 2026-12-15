// vortex_fpu_norm.sv: normalize a W-bit magnitude into a OUT_W-bit significand with
// its leading one at OUT_W-1, plus a sticky bit for everything below (ADR 0019).
//
// `e0` is the exponent (weight) of bit 0 of `v`; `e_lead` is the exponent of the
// leading one. `v` must be non-zero (zero results are resolved before this stage).
`ifndef VORTEX_FPU_NORM_SV
`define VORTEX_FPU_NORM_SV
module vortex_fpu_norm
  import vortex_fpu_pkg::*;
#(
  parameter int unsigned W     = 165,
  parameter int unsigned OUT_W = 64
) (
  input  logic [W-1:0]            v,
  input  logic signed [EXP_W-1:0] e0,
  input  logic                    sticky_in,
  output logic [OUT_W-1:0]        sig,
  output logic signed [EXP_W-1:0] e_lead,
  output logic                    sticky
);
  localparam int unsigned CW = $clog2(W + 1);
  logic [CW-1:0] lz;
  logic [W-1:0]  sh;

  vortex_fpu_lzc #(.W(W)) u_lzc (.v(v), .cnt(lz));

  always_comb begin
    sh     = v << lz;
    sig    = sh[W-1 -: OUT_W];
    sticky = sticky_in | (|sh[W-OUT_W-1:0]);
    e_lead = e0 + EXP_W'(W - 1) - $signed({{(EXP_W-CW){1'b0}}, lz});
  end
endmodule
`endif
