// vortex_fpu_pkg.sv: shared constants of the RV64 F/D floating-point unit (ADR 0019).
//
// Op codes are mirrored by model/fpu_model.py (OP_*); model/test_fpu_model.py checks
// that the two lists agree. Like vortex_pkg, this package lives next to the core RTL
// (rtl/core/) rather than rtl/pkg/, following the repo's existing layout.
`ifndef VORTEX_FPU_PKG_SV
`define VORTEX_FPU_PKG_SV
package vortex_fpu_pkg;
  // Not every top uses every constant (the out-of-order cores use none of them).
  /* verilator lint_off UNUSEDPARAM */

  // ---- operations ---------------------------------------------------------
  localparam int unsigned FPU_OP_W = 5;
  typedef logic [FPU_OP_W-1:0] fpu_op_t;
  localparam fpu_op_t FPU_FADD      = 5'd0;
  localparam fpu_op_t FPU_FSUB      = 5'd1;
  localparam fpu_op_t FPU_FMUL      = 5'd2;
  localparam fpu_op_t FPU_FDIV      = 5'd3;
  localparam fpu_op_t FPU_FSQRT     = 5'd4;
  localparam fpu_op_t FPU_FMADD     = 5'd5;
  localparam fpu_op_t FPU_FMSUB     = 5'd6;
  localparam fpu_op_t FPU_FNMSUB    = 5'd7;
  localparam fpu_op_t FPU_FNMADD    = 5'd8;
  localparam fpu_op_t FPU_FMIN      = 5'd9;
  localparam fpu_op_t FPU_FMAX      = 5'd10;
  localparam fpu_op_t FPU_FSGNJ     = 5'd11;
  localparam fpu_op_t FPU_FSGNJN    = 5'd12;
  localparam fpu_op_t FPU_FSGNJX    = 5'd13;
  localparam fpu_op_t FPU_FEQ       = 5'd14;
  localparam fpu_op_t FPU_FLT       = 5'd15;
  localparam fpu_op_t FPU_FLE       = 5'd16;
  localparam fpu_op_t FPU_FCLASS    = 5'd17;
  localparam fpu_op_t FPU_FCVT_W_F  = 5'd18;  // FCVT.W.S / FCVT.W.D
  localparam fpu_op_t FPU_FCVT_WU_F = 5'd19;
  localparam fpu_op_t FPU_FCVT_L_F  = 5'd20;
  localparam fpu_op_t FPU_FCVT_LU_F = 5'd21;
  localparam fpu_op_t FPU_FCVT_F_W  = 5'd22;  // FCVT.S.W / FCVT.D.W
  localparam fpu_op_t FPU_FCVT_F_WU = 5'd23;
  localparam fpu_op_t FPU_FCVT_F_L  = 5'd24;
  localparam fpu_op_t FPU_FCVT_F_LU = 5'd25;
  localparam fpu_op_t FPU_FCVT_F_F  = 5'd26;  // FCVT.S.D (fmt=S) / FCVT.D.S (fmt=D)
  localparam fpu_op_t FPU_FMV_X_F   = 5'd27;  // FMV.X.W / FMV.X.D
  localparam fpu_op_t FPU_FMV_F_X   = 5'd28;  // FMV.W.X / FMV.D.X

  // ---- formats ------------------------------------------------------------
  localparam logic FMT_S = 1'b0;
  localparam logic FMT_D = 1'b1;

  // ---- rounding modes (frm / instruction rm encodings) --------------------
  localparam logic [2:0] RM_RNE = 3'd0;
  localparam logic [2:0] RM_RTZ = 3'd1;
  localparam logic [2:0] RM_RDN = 3'd2;
  localparam logic [2:0] RM_RUP = 3'd3;
  localparam logic [2:0] RM_RMM = 3'd4;
  localparam logic [2:0] RM_DYN = 3'd7;

  // ---- fflags bit positions (fcsr[4:0]) -----------------------------------
  localparam int unsigned FFLAGS_W = 5;
  localparam int unsigned FL_NX = 0;
  localparam int unsigned FL_UF = 1;
  localparam int unsigned FL_OF = 2;
  localparam int unsigned FL_DZ = 3;
  localparam int unsigned FL_NV = 4;

  // ---- IEEE 754 binary32 / binary64 ---------------------------------------
  localparam int unsigned FLEN    = 64;
  localparam int unsigned S_W     = 32;     // binary32 width
  localparam int unsigned S_EW    = 8;
  localparam int unsigned S_FW    = 23;
  localparam int unsigned S_P     = S_FW + 1;
  localparam int unsigned D_EW    = 11;
  localparam int unsigned D_FW    = 52;
  localparam int unsigned D_P     = D_FW + 1;
  localparam int          S_BIAS  = 127;
  localparam int          D_BIAS  = 1023;
  localparam int          S_EMIN  = 1 - S_BIAS;
  localparam int          D_EMIN  = 1 - D_BIAS;
  localparam int          S_EMAX  = S_BIAS;
  localparam int          D_EMAX  = D_BIAS;

  // Internal significand: binary64 precision, singles left-aligned (low bits zero).
  localparam int unsigned MAN_W   = D_P;
  localparam int unsigned S_PAD   = D_FW - S_FW;           // 29 zero bits below a single
  // Internal signed exponent width: covers products/quotients of subnormal doubles.
  localparam int unsigned EXP_W   = 14;

  localparam logic [S_W-1:0]  S_QNAN = 32'h7FC0_0000;      // canonical NaN
  localparam logic [FLEN-1:0] D_QNAN = 64'h7FF8_0000_0000_0000;
  localparam logic [S_W-1:0]  NAN_BOX = 32'hFFFF_FFFF;

  /* verilator lint_on UNUSEDPARAM */
endpackage
`endif
