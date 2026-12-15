// vortex_fpu_fma_add.sv: exact addend alignment and addition for the fused
// multiply-add datapath (ADR 0019). FADD/FSUB/FMUL use it too (as x*1+z, x*y+0).
//
// Layout of the SW = 3*MAN_W + 6 bit sum (positions are bit indices):
//
//   [SW-1:SW-2]       headroom: carry and the two's-complement sign of P - C
//   [2*MAN_W+4+MAN_W-1 : 2*MAN_W+4]  the addend C when it sits far above P (clamped)
//   [2*MAN_W:1]       the exact product P (2*MAN_W bits), P[0] at bit 1
//   [0]               sticky: OR of every addend bit that aligns at or below bit 0
//
// With normalized x and y the product's leading one is at 2*MAN_W-2 or -1, so:
//   * C far above P (shift clamped at 0): at least 3 zero bits separate C's ulp from
//     P's top, so P only affects the round/sticky positions, which is all rounding needs.
//   * C far below P: C's low bits collapse into the sticky bit at position 0. Position 0
//     is below every rounding position and P[0] is never there, so the sum keeps the
//     correct bits at positions >= 1 and a correct "non-zero below" bit (also under
//     subtraction: the borrow out of position 0 is the borrow of the infinitesimal).
//   * Massive cancellation only happens when C overlaps P, where no bit was shifted out,
//     so the difference is exact.
// The magnitude goes to vortex_fpu_norm with e0 = exponent of bit 0.
`ifndef VORTEX_FPU_FMA_ADD_SV
`define VORTEX_FPU_FMA_ADD_SV
module vortex_fpu_fma_add
  import vortex_fpu_pkg::*;
#(
  parameter int unsigned SW = 3 * MAN_W + 6
) (
  input  logic [2*MAN_W-1:0]      prod,      // exact product of the significands
  input  logic signed [EXP_W-1:0] ep,        // exponent of prod bit 2*MAN_W-2
  input  logic                    sign_p,
  input  logic                    prod_zero,
  input  logic [MAN_W-1:0]        mc,        // addend significand (may be subnormal / 0)
  input  logic signed [EXP_W-1:0] ec,        // exponent of mc bit MAN_W-1
  input  logic                    sign_c,
  input  logic [2:0]              rm,
  output logic [SW-1:0]           mag,
  output logic signed [EXP_W-1:0] e0,
  output logic                    sign,
  output logic                    is_zero
);
  localparam int unsigned PW    = 2 * MAN_W;
  localparam int unsigned C_LSB = PW + 4;           // addend ulp position when unshifted
  localparam int unsigned SHW   = $clog2(SW + 1);
  localparam int unsigned DW    = EXP_W + 1;

  logic signed [DW-1:0] d, s;
  logic [SHW-1:0]       sh;
  logic [SW-1:0]        cpos, cal, cmask, y, diff;
  logic                 cst, eff_sub, clamp;
  logic signed [EXP_W-1:0] e_ref;

  always_comb begin
    // C's ulp lands at position (MAN_W + d) where d = ec - ep; unshifted it is at C_LSB.
    d = DW'(ec) - DW'(ep);
    s = DW'(C_LSB - MAN_W) - d;
    // When C sits far above P (or P is zero) the shift clamps at 0 and the reference
    // exponent moves with C: P then lands just below C's guard bits (see header).
    clamp = (mc != '0) && (prod_zero || (s < 0));   // a zero addend never moves the reference
    if (clamp)                sh = '0;
    else if (s > $signed(DW'(SW))) sh = SHW'(SW);
    else                      sh = s[SHW-1:0];
    cpos  = {{(SW-C_LSB-MAN_W){1'b0}}, mc, {C_LSB{1'b0}}};
    cmask = ~({SW{1'b1}} << sh);
    cst   = |(cpos & cmask);
    cal   = cpos >> sh;
    cal[0] = cal[0] | cst;
    y     = {{(SW-PW-1){1'b0}}, prod, 1'b0};

    eff_sub = sign_p ^ sign_c;
    sign    = sign_p;
    if (eff_sub) begin
      diff = y - cal;
      if (diff[SW-1]) begin
        mag  = ~diff + SW'(1);
        sign = sign_c;
      end else begin
        mag  = diff;
      end
    end else begin
      diff = '0;
      mag  = y + cal;
    end
    is_zero = (mag == '0);
    if (is_zero) sign = eff_sub ? (rm == RM_RDN) : sign_p;
    e_ref = clamp ? (ec - EXP_W'(C_LSB - MAN_W)) : ep;
    e0    = e_ref - EXP_W'(PW - 1);
  end
endmodule
`endif
