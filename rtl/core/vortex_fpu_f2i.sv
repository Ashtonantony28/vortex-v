// vortex_fpu_f2i.sv: FCVT.{W,WU,L,LU}.{S,D}: floating point to integer (ADR 0019).
//
// Input: the operand's class bits and its normalized significand/exponent. The value
// is rounded to an integer with `rm`, then range checked:
//   * NaN                    -> largest positive (2^31-1, 2^32-1, 2^63-1, 2^64-1), NV
//   * +/-inf or out of range -> largest / smallest value of the type, NV (no NX)
//   * otherwise              -> the rounded integer; NX when inexact
// 32-bit results are sign-extended to 64 bits (also FCVT.WU, as RV64 requires).
`ifndef VORTEX_FPU_F2I_SV
`define VORTEX_FPU_F2I_SV
module vortex_fpu_f2i
  import vortex_fpu_pkg::*;
(
  input  logic                    is_word,     // W/WU (32-bit) vs L/LU
  input  logic                    is_signed,   // W/L vs WU/LU
  input  logic [2:0]              rm,
  input  logic                    sign,
  input  logic                    is_zero,
  input  logic                    is_inf,
  input  logic                    is_nan,
  input  logic [MAN_W-1:0]        man,         // normalized (leading one at MAN_W-1)
  input  logic signed [EXP_W-1:0] exp,
  output logic [FLEN-1:0]         result,
  output logic [FFLAGS_W-1:0]     fflags
);
  localparam int unsigned XL   = 64;                 // integer register width
  localparam int unsigned WL   = 32;                 // word width
  localparam int unsigned SHW  = $clog2(2 * XL);
  localparam logic [XL:0] MAX_L  = {2'b00, {(XL-1){1'b1}}};      // 2^63-1
  localparam logic [XL:0] MIN_LM = {2'b01, {(XL-1){1'b0}}};      // |-2^63|
  localparam logic [XL:0] MAX_W  = {{(XL-WL+2){1'b0}}, {(WL-1){1'b1}}};
  localparam logic [XL:0] MIN_WM = {{(XL-WL+1){1'b0}}, 1'b1, {(WL-1){1'b0}}};
  localparam logic [XL:0] MAX_WU = {{(XL-WL+1){1'b0}}, {WL{1'b1}}};

  logic [SHW-1:0]    sh;
  logic [2*XL-1:0]   shv;
  logic [XL-1:0]     ip;
  logic              rbit, stk, inc, big, ovf, nv;
  logic [XL:0]       mag;
  logic [XL-1:0]     sres, maxv, minv;
  logic signed [EXP_W-1:0] r;

  always_comb begin
    // value = {man, 0...} * 2^(exp - (XL-1)); integer part = that >> (XL-1-exp)
    big = (exp > $signed(EXP_W'(XL - 1)));
    r   = EXP_W'(XL - 1) - exp;
    if (big)                          sh = '0;
    else if (r > $signed(EXP_W'(2 * XL - 1)))  sh = SHW'(2 * XL - 1);
    else                              sh = r[SHW-1:0];
    shv  = {man, {(2*XL-MAN_W){1'b0}}} >> sh;
    ip   = shv[2*XL-1:XL];
    rbit = shv[XL-1];
    stk  = |shv[XL-2:0];
    case (rm)
      RM_RNE:  inc = rbit & (stk | ip[0]);
      RM_RTZ:  inc = 1'b0;
      RM_RDN:  inc = sign & (rbit | stk);
      RM_RUP:  inc = ~sign & (rbit | stk);
      RM_RMM:  inc = rbit;
      default: inc = 1'b0;
    endcase
    mag = {1'b0, ip} + {{XL{1'b0}}, inc};

    if (is_word && is_signed)       ovf = sign ? (mag > MIN_WM) : (mag > MAX_W);
    else if (is_word)               ovf = sign ? (mag != '0)    : (mag > MAX_WU);
    else if (is_signed)             ovf = sign ? (mag > MIN_LM) : (mag > MAX_L);
    else                            ovf = sign ? (mag != '0)    : mag[XL];
    ovf = ovf | big | is_inf;

    if (is_word && is_signed) begin
      maxv = {{(XL-WL+1){1'b0}}, {(WL-1){1'b1}}};
      minv = {{(XL-WL+1){1'b1}}, {(WL-1){1'b0}}};
    end else if (is_word) begin
      maxv = {XL{1'b1}};                              // sext(0xFFFF_FFFF)
      minv = '0;
    end else if (is_signed) begin
      maxv = {1'b0, {(XL-1){1'b1}}};
      minv = {1'b1, {(XL-1){1'b0}}};
    end else begin
      maxv = {XL{1'b1}};
      minv = '0;
    end

    sres = sign ? (~mag[XL-1:0] + XL'(1)) : mag[XL-1:0];
    if (is_word) sres = {{(XL-WL){sres[WL-1]}}, sres[WL-1:0]};

    nv     = is_nan | ovf;
    fflags = '0;
    if (is_nan) begin
      result = maxv;
    end else if (is_zero) begin
      result = '0;
    end else if (ovf) begin
      result = sign ? minv : maxv;
    end else begin
      result = sres;
      fflags[FL_NX] = rbit | stk;
    end
    if (!is_zero) fflags[FL_NV] = nv;
  end
endmodule
`endif
