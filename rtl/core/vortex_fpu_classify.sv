// vortex_fpu_classify.sv: decode one FP register operand (ADR 0018).
//
// A single (fmt = S) that is not NaN-boxed (upper 32 bits not all ones) reads as the
// canonical NaN, as the RISC-V spec requires. `val` is the register value as the
// operation sees it (boxed single or double), used by the ops that return an operand
// (FMIN/FMAX) or edit its sign (FSGNJ*).
//
// `man` is the significand with its hidden bit at MAN_W-1 (singles left-aligned, low
// S_PAD bits zero) and `exp` the unbiased exponent of that bit. Subnormals keep
// exp = emin with leading zeros in `man` (vortex_fpu_prenorm normalizes them).
`ifndef VORTEX_FPU_CLASSIFY_SV
`define VORTEX_FPU_CLASSIFY_SV
module vortex_fpu_classify
  import vortex_fpu_pkg::*;
(
  input  logic                    fmt,
  input  logic [FLEN-1:0]         raw,
  output logic [FLEN-1:0]         val,
  output logic                    sign,
  output logic signed [EXP_W-1:0] exp,
  output logic [MAN_W-1:0]        man,
  output logic                    is_zero,
  output logic                    is_sub,
  output logic                    is_inf,
  output logic                    is_nan,
  output logic                    is_snan
);
  logic [S_W-1:0]  s_raw;
  logic            exp_max, exp_zero, frac_zero, quiet_bit;
  logic [D_EW-1:0] bexp;      // biased exponent (singles zero-extended)
  logic [D_FW-1:0] frac;      // fraction, singles left-aligned

  always_comb begin
    s_raw = (raw[FLEN-1:S_W] == NAN_BOX) ? raw[S_W-1:0] : S_QNAN;
    if (fmt == FMT_D) begin
      val  = raw;
      sign = raw[FLEN-1];
      bexp = raw[D_FW +: D_EW];
      frac = raw[D_FW-1:0];
      exp_max = &raw[D_FW +: D_EW];
    end else begin
      val  = {NAN_BOX, s_raw};
      sign = s_raw[S_W-1];
      bexp = {{(D_EW-S_EW){1'b0}}, s_raw[S_FW +: S_EW]};
      frac = {s_raw[S_FW-1:0], {S_PAD{1'b0}}};
      exp_max = &s_raw[S_FW +: S_EW];
    end
    exp_zero  = (bexp == '0);
    frac_zero = (frac == '0);
    quiet_bit = frac[D_FW-1];
    is_zero = exp_zero & frac_zero;
    is_sub  = exp_zero & ~frac_zero;
    is_inf  = exp_max & frac_zero;
    is_nan  = exp_max & ~frac_zero;
    is_snan = is_nan & ~quiet_bit;
    man     = {~exp_zero, frac};
    if (exp_zero)
      exp = (fmt == FMT_D) ? EXP_W'(D_EMIN) : EXP_W'(S_EMIN);
    else
      exp = $signed({{(EXP_W-D_EW){1'b0}}, bexp})
          - ((fmt == FMT_D) ? EXP_W'(D_BIAS) : EXP_W'(S_BIAS));
  end
endmodule
`endif
