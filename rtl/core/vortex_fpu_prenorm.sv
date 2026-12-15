// vortex_fpu_prenorm.sv: normalize a (possibly subnormal) significand so its leading
// one sits at MAN_W-1, adjusting the exponent (ADR 0019). A zero input passes through.
`ifndef VORTEX_FPU_PRENORM_SV
`define VORTEX_FPU_PRENORM_SV
module vortex_fpu_prenorm
  import vortex_fpu_pkg::*;
(
  input  logic [MAN_W-1:0]        man_in,
  input  logic signed [EXP_W-1:0] exp_in,
  output logic [MAN_W-1:0]        man_out,
  output logic signed [EXP_W-1:0] exp_out
);
  localparam int unsigned CW = $clog2(MAN_W + 1);
  logic [CW-1:0] lz;

  vortex_fpu_lzc #(.W(MAN_W)) u_lzc (.v(man_in), .cnt(lz));

  always_comb begin
    if (man_in == '0) begin
      man_out = man_in;
      exp_out = exp_in;
    end else begin
      man_out = man_in << lz;
      exp_out = exp_in - $signed({{(EXP_W-CW){1'b0}}, lz});
    end
  end
endmodule
`endif
