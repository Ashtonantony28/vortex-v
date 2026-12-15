// vortex_fpu_misc.sv: the non-arithmetic F/D ops (ADR 0019), purely combinational:
// FSGNJ/FSGNJN/FSGNJX, FMIN/FMAX (IEEE 754-2019 minimumNumber/maximumNumber as the
// RISC-V spec defines them), FEQ/FLT/FLE, FCLASS, FMV.X.W/D and FMV.W/D.X.
`ifndef VORTEX_FPU_MISC_SV
`define VORTEX_FPU_MISC_SV
module vortex_fpu_misc
  import vortex_fpu_pkg::*;
(
  input  fpu_op_t              op,
  input  logic                 fmt,
  input  logic [FLEN-1:0]      raw_a,     // register value (FMV.X.*, FMV.*.X)
  input  logic [FLEN-1:0]      val_a,     // operand as seen by the op (boxing applied)
  input  logic [FLEN-1:0]      val_b,
  input  logic                 a_sign, a_zero, a_sub, a_inf, a_nan, a_snan,
  input  logic                 b_sign, b_zero, b_nan, b_snan,
  output logic [FLEN-1:0]      result,
  output logic [FFLAGS_W-1:0]  fflags
);
  localparam int unsigned CLASS_W = 10;
  // FCLASS result bits (RISC-V spec table "Format of result of FCLASS instruction")
  localparam int unsigned C_NINF = 0, C_NNORM = 1, C_NSUB = 2, C_NZERO = 3, C_PZERO = 4;
  localparam int unsigned C_PSUB = 5, C_PNORM = 6, C_PINF = 7, C_SNAN = 8, C_QNAN = 9;
  localparam int unsigned XL = 64;

  logic [FLEN-2:0]   mag_a, mag_b;      // magnitudes, singles left-aligned
  logic              lt, eq, a_lt_b, sgn;
  logic [FLEN-1:0]   qnan;
  logic [CLASS_W-1:0] cls;

  always_comb begin
    if (fmt == FMT_D) begin
      mag_a = val_a[FLEN-2:0];
      mag_b = val_b[FLEN-2:0];
      qnan  = D_QNAN;
    end else begin
      mag_a = {val_a[S_W-2:0], {(FLEN-S_W){1'b0}}};
      mag_b = {val_b[S_W-2:0], {(FLEN-S_W){1'b0}}};
      qnan  = {NAN_BOX, S_QNAN};
    end
    // ordered comparison of non-NaN values (+0 == -0)
    eq = (a_zero & b_zero) | ((a_sign == b_sign) & (mag_a == mag_b));
    if (a_sign != b_sign) lt = a_sign & ~(a_zero & b_zero);
    else if (a_sign)      lt = (mag_a > mag_b);
    else                  lt = (mag_a < mag_b);
    a_lt_b = lt | (a_zero & b_zero & a_sign & ~b_sign);   // -0 orders below +0

    cls = '0;
    if (a_nan)       cls[a_snan ? C_SNAN  : C_QNAN]  = 1'b1;
    else if (a_inf)  cls[a_sign ? C_NINF  : C_PINF]  = 1'b1;
    else if (a_zero) cls[a_sign ? C_NZERO : C_PZERO] = 1'b1;
    else if (a_sub)  cls[a_sign ? C_NSUB  : C_PSUB]  = 1'b1;
    else             cls[a_sign ? C_NNORM : C_PNORM] = 1'b1;

    sgn    = b_sign;
    result = '0;
    fflags = '0;
    case (op)
      FPU_FSGNJ, FPU_FSGNJN, FPU_FSGNJX: begin
        if (op == FPU_FSGNJN)      sgn = ~b_sign;
        else if (op == FPU_FSGNJX) sgn = a_sign ^ b_sign;
        result = val_a;
        if (fmt == FMT_D) result[FLEN-1] = sgn;
        else              result[S_W-1]  = sgn;
      end
      FPU_FMIN, FPU_FMAX: begin
        fflags[FL_NV] = a_snan | b_snan;
        if (a_nan & b_nan)        result = qnan;
        else if (a_nan)           result = val_b;
        else if (b_nan)           result = val_a;
        else if (op == FPU_FMIN)  result = a_lt_b ? val_a : val_b;
        else                      result = a_lt_b ? val_b : val_a;
      end
      FPU_FEQ: begin
        fflags[FL_NV] = a_snan | b_snan;
        result = {{(XL-1){1'b0}}, ~(a_nan | b_nan) & eq};
      end
      FPU_FLT: begin
        fflags[FL_NV] = a_nan | b_nan;
        result = {{(XL-1){1'b0}}, ~(a_nan | b_nan) & lt & ~eq};
      end
      FPU_FLE: begin
        fflags[FL_NV] = a_nan | b_nan;
        result = {{(XL-1){1'b0}}, ~(a_nan | b_nan) & (lt | eq)};
      end
      FPU_FCLASS: result = {{(XL-CLASS_W){1'b0}}, cls};
      FPU_FMV_X_F: result = (fmt == FMT_D) ? raw_a : {{(XL-S_W){raw_a[S_W-1]}}, raw_a[S_W-1:0]};
      FPU_FMV_F_X: result = (fmt == FMT_D) ? raw_a : {NAN_BOX, raw_a[S_W-1:0]};
      default: ;
    endcase
  end
endmodule
`endif
