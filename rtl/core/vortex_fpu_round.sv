// vortex_fpu_round.sv: round a normalized value to binary32/binary64 and pack it
// (ADR 0018). Every rounded FPU result goes through this one block.
//
// Input value: (-1)^sign * (sig + sticky*eps) * 2^(e_lead - (SIG_W-1)), sig[SIG_W-1]=1.
//
//   * Subnormal results: when e_lead < emin the significand is shifted right to the
//     subnormal quantum (bits shifted out fold into sticky) before rounding.
//   * Tininess is detected AFTER rounding (RISC-V): the result is tiny when e_lead <
//     emin, unless e_lead == emin-1 and rounding the p-bit significand with an
//     unbounded exponent carries up to 2^emin. UF = tiny & inexact.
//   * Overflow returns inf or the largest finite value of the right sign by rm.
//   * Singles are returned NaN-boxed.
//
// Test-only mutants (never defined in a real build; verif/fpu/test_fpu.py uses them to
// prove the bench catches rounding bugs): FPU_MUTANT_RNE_TIES_AWAY, FPU_MUTANT_TINY_BEFORE.
`ifndef VORTEX_FPU_ROUND_SV
`define VORTEX_FPU_ROUND_SV
module vortex_fpu_round
  import vortex_fpu_pkg::*;
#(
  parameter int unsigned SIG_W = 64
) (
  input  logic                    fmt,
  input  logic [2:0]              rm,
  input  logic                    sign,
  input  logic signed [EXP_W-1:0] e_lead,
  input  logic [SIG_W-1:0]        sig,
  input  logic                    sticky,
  output logic [FLEN-1:0]         result,
  output logic [FFLAGS_W-1:0]     fflags
);
  localparam int unsigned D_LSB = SIG_W - D_P;     // position of the binary64 ulp
  localparam int unsigned S_LSB = SIG_W - S_P;     // position of the binary32 ulp
  localparam int unsigned SHW   = $clog2(2 * SIG_W);
  localparam int unsigned RW    = D_P + 1;         // rounded significand incl. carry

  function automatic logic round_up(input logic [2:0] mode, input logic s, input logic lsb,
                                    input logic rbit, input logic stk);
    case (mode)
`ifdef FPU_MUTANT_RNE_TIES_AWAY
      RM_RNE:  round_up = rbit;
`else
      RM_RNE:  round_up = rbit & (stk | lsb);
`endif
      RM_RTZ:  round_up = 1'b0;
      RM_RDN:  round_up = s & (rbit | stk);
      RM_RUP:  round_up = ~s & (rbit | stk);
      RM_RMM:  round_up = rbit;
      default: round_up = 1'b0;
    endcase
  endfunction

  logic signed [EXP_W-1:0] emin, emax, bias, e_eff, e_fin, shift_s;
  logic                    denorm, tiny, carry_unb, ones_unb;
  logic [SHW-1:0]          sh;
  logic [2*SIG_W-1:0]      shv;
  logic [SIG_W-1:0]        sd;
  logic                    st_d, lsb, rbit, stk, inc, nx, of, carry, hidden, to_inf;
  logic [RW-1:0]           m, mr;
  logic [D_EW-1:0]         bexp;
  logic [D_FW-1:0]         frac;

  always_comb begin
    emin = (fmt == FMT_D) ? EXP_W'(D_EMIN) : EXP_W'(S_EMIN);
    emax = (fmt == FMT_D) ? EXP_W'(D_EMAX) : EXP_W'(S_EMAX);
    bias = (fmt == FMT_D) ? EXP_W'(D_BIAS) : EXP_W'(S_BIAS);

    // ---- tininess after rounding (p bits, unbounded exponent) ---------------
    if (fmt == FMT_D) begin
      ones_unb  = &sig[SIG_W-1:D_LSB];
      carry_unb = ones_unb & round_up(rm, sign, sig[D_LSB], sig[D_LSB-1],
                                      (|sig[D_LSB-2:0]) | sticky);
    end else begin
      ones_unb  = &sig[SIG_W-1:S_LSB];
      carry_unb = ones_unb & round_up(rm, sign, sig[S_LSB], sig[S_LSB-1],
                                      (|sig[S_LSB-2:0]) | sticky);
    end
`ifdef FPU_MUTANT_TINY_BEFORE
    tiny = (e_lead < emin) | (carry_unb & 1'b0);
`else
    tiny = (e_lead < emin) & ~((e_lead == emin - EXP_W'(1)) & carry_unb);
`endif

    // ---- denormalize to the subnormal quantum ------------------------------
    denorm  = (e_lead < emin);
    shift_s = emin - e_lead;
    if (!denorm)                              sh = '0;
    else if (shift_s > $signed(EXP_W'(2 * SIG_W - 1))) sh = SHW'(2 * SIG_W - 1);
    else                                      sh = shift_s[SHW-1:0];
    shv   = {sig, {SIG_W{1'b0}}} >> sh;
    sd    = shv[2*SIG_W-1:SIG_W];
    st_d  = (|shv[SIG_W-1:0]) | sticky;
    e_eff = denorm ? emin : e_lead;

    // ---- round at the format's ulp -----------------------------------------
    if (fmt == FMT_D) begin
      m    = {1'b0, sd[SIG_W-1:D_LSB]};
      lsb  = sd[D_LSB];
      rbit = sd[D_LSB-1];
      stk  = (|sd[D_LSB-2:0]) | st_d;
    end else begin
      m    = {{(RW-S_P){1'b0}}, sd[SIG_W-1:S_LSB]};
      lsb  = sd[S_LSB];
      rbit = sd[S_LSB-1];
      stk  = (|sd[S_LSB-2:0]) | st_d;
    end
    inc    = round_up(rm, sign, lsb, rbit, stk);
    mr     = m + RW'(inc);
    carry  = (fmt == FMT_D) ? mr[D_P] : mr[S_P];
    hidden = (fmt == FMT_D) ? mr[D_P-1] : mr[S_P-1];
    nx     = rbit | stk;
    e_fin  = e_eff + EXP_W'(carry);
    of     = (e_fin > emax);
    to_inf = (rm == RM_RNE) | (rm == RM_RMM) | ((rm == RM_RUP) & ~sign) | ((rm == RM_RDN) & sign);

    bexp = (hidden | carry) ? D_EW'(e_fin + bias) : '0;
    frac = (fmt == FMT_D) ? mr[D_FW-1:0] : {{(D_FW-S_FW){1'b0}}, mr[S_FW-1:0]};

    fflags = '0;
    if (of) begin
      fflags[FL_OF] = 1'b1;
      fflags[FL_NX] = 1'b1;
      if (fmt == FMT_D)
        result = to_inf ? {sign, {D_EW{1'b1}}, {D_FW{1'b0}}}
                        : {sign, {(D_EW-1){1'b1}}, 1'b0, {D_FW{1'b1}}};
      else
        result = to_inf ? {NAN_BOX, sign, {S_EW{1'b1}}, {S_FW{1'b0}}}
                        : {NAN_BOX, sign, {(S_EW-1){1'b1}}, 1'b0, {S_FW{1'b1}}};
    end else begin
      fflags[FL_NX] = nx;
      fflags[FL_UF] = nx & tiny;
      if (fmt == FMT_D)
        result = {sign, bexp, frac};
      else
        result = {NAN_BOX, sign, bexp[S_EW-1:0], frac[S_FW-1:0]};
    end
  end
endmodule
`endif
