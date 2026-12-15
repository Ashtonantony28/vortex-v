// vortex_fpu.sv: RV64 F + D floating-point unit (ADR 0019).
//
// IEEE 754 binary32/binary64 with RISC-V semantics: canonical NaN results, NaN-boxed
// singles (an improperly boxed single input reads as the canonical NaN), RNE/RTZ/RDN/
// RUP/RMM plus dynamic rounding from frm, the accrued flags NV/DZ/OF/UF/NX with
// tininess detected after rounding, subnormals in hardware, and RISC-V saturating
// float->int conversions. The golden model is model/fpu_model.py (bit-exact).
//
// Microarchitecture (area over speed; one operation in flight):
//   IDLE   accept (in_valid & in_ready), latch op/fmt/rm/operands
//   PRE    classify + normalize the operands; resolve NaN/inf/zero special cases and
//          finish the non-arithmetic ops (sign injection, min/max, compares, class, moves)
//   MUL    radix-2^MUL_DIGIT_W shift-and-add significand multiply, ceil(53/k) cycles
//   ADD    exact alignment + add of the product and the addend (vortex_fpu_fma_add)
//   DIV    restoring divide, one quotient bit per cycle (S: 26, D: 55 cycles)
//   SQRT   restoring square root, one root bit per cycle (S: 26, D: 54 cycles)
//   F2I    float -> integer conversion (vortex_fpu_f2i)
//   NORM   leading-zero normalize to 64 bits + sticky (vortex_fpu_norm)
//   ROUND  round and pack (vortex_fpu_round)
//   DONE   hold the result until out_ready
//
// Latency, accept edge to out_valid (MUL_DIGIT_W = 4; verif/fpu/test_fpu.py checks it):
//   sign-injection/min/max/compare/class/move and every NaN/inf/zero special case: 1
//   FCVT.int.fmt: 2      FCVT.fmt.int, FCVT.S.D, FCVT.D.S: 3
//   FADD/FSUB: 4 (2 when the exact sum is zero)
//   FMUL, FMADD/FMSUB/FNMSUB/FNMADD: 1 + ceil(53/MUL_DIGIT_W) + 3 = 18
//   FDIV: S 29, D 58     FSQRT: S 29, D 57
// After out_valid & out_ready the unit returns to IDLE; the next op is accepted one
// cycle later.
`ifndef VORTEX_FPU_SV
`define VORTEX_FPU_SV
module vortex_fpu
  import vortex_fpu_pkg::*;
#(
  // Multiplier bits retired per MUL cycle (1..MAN_W). 4 -> 14 cycles of a 53x4 multiplier.
  parameter int unsigned MUL_DIGIT_W = 4
) (
  input  logic                clk,
  input  logic                rst_n,

  input  logic                in_valid,
  output logic                in_ready,
  input  fpu_op_t             in_op,
  input  logic                in_fmt,      // FMT_S / FMT_D (destination fmt for FCVT_F_F)
  input  logic [2:0]          in_rm,       // instruction rm field (RM_DYN -> frm)
  input  logic [2:0]          frm,         // fcsr.frm
  input  logic [FLEN-1:0]     in_a,        // rs1 (FP or integer register)
  input  logic [FLEN-1:0]     in_b,        // rs2
  input  logic [FLEN-1:0]     in_c,        // rs3
  output logic                in_rm_illegal, // decode helper: op rounds and rm resolves to 5..7

  output logic                out_valid,
  input  logic                out_ready,
  output logic [FLEN-1:0]     out_result,
  output logic [FFLAGS_W-1:0] out_fflags
);
  // ---------------------------------------------------------------- sizes
  localparam int unsigned PW      = 2 * MAN_W;                       // product width
  localparam int unsigned SW      = 3 * MAN_W + 6;                   // FMA sum width
  localparam int unsigned MUL_N   = (MAN_W + MUL_DIGIT_W - 1) / MUL_DIGIT_W;
  localparam int unsigned MB_W    = MUL_N * MUL_DIGIT_W;             // padded multiplier
  localparam int unsigned ACC_W   = MAN_W + MB_W;                    // multiply accumulator
  localparam int unsigned NQ_D    = D_P + 2;                         // quotient bits
  localparam int unsigned NQ_S    = S_P + 2;
  localparam int unsigned NR_D    = D_P + 1;                         // root bits
  localparam int unsigned NR_S    = S_P + 2;
  localparam int unsigned SQ_OFF_D = 2 * D_P;                        // see SQRT below
  localparam int unsigned SQ_OFF_S = 2 * S_P + 2;
  localparam int unsigned AUX_W   = (MB_W > MAN_W + 3) ? MB_W : MAN_W + 3;
  localparam int unsigned REM_W   = MAN_W + 6;
  localparam int unsigned ROOT_W  = NR_D;
  localparam int unsigned CNT_W   = $clog2(NQ_D + 1);
  localparam int unsigned NSIG_W  = 64;
  localparam int unsigned XL      = 64;
  localparam int unsigned WL      = 32;
  localparam int unsigned SQ_SH_ODD  = 3;   // radicand alignment for an odd exponent
  localparam int unsigned SQ_SH_EVEN = 2;

  initial begin
    if (MUL_DIGIT_W < 1 || MUL_DIGIT_W > MAN_W) $error("MUL_DIGIT_W out of range");
  end

  typedef enum logic [3:0] {
    S_IDLE, S_PRE, S_MUL, S_ADD, S_DIV, S_SQRT, S_F2I, S_NORM, S_ROUND, S_DONE
  } state_e;

  // ---------------------------------------------------------------- registers
  state_e                  state_q;
  fpu_op_t                 op_q;
  logic                    fmt_q;
  logic [2:0]              rm_q;
  logic [FLEN-1:0]         a_q, b_q, c_q;
  logic [MAN_W-1:0]        ma_q, mb_q, mc_q;
  logic signed [EXP_W-1:0] ea_q, ec_q, ep_q, e0_q, ne_q;
  logic                    sp_q, sc_q, pz_q, sign_q, sticky_q, nst_q;
  logic [SW-1:0]           wide_q;
  logic [AUX_W-1:0]        aux_q;
  logic [REM_W-1:0]        rem_q;
  logic [CNT_W-1:0]        cnt_q;
  logic [NSIG_W-1:0]       nsig_q;
  logic [FLEN-1:0]         res_q;
  logic [FFLAGS_W-1:0]     flags_q;

  // ---------------------------------------------------------------- decode helpers
  function automatic logic op_rounds(input fpu_op_t op);
    case (op)
      FPU_FADD, FPU_FSUB, FPU_FMUL, FPU_FDIV, FPU_FSQRT, FPU_FMADD, FPU_FMSUB, FPU_FNMSUB,
      FPU_FNMADD, FPU_FCVT_W_F, FPU_FCVT_WU_F, FPU_FCVT_L_F, FPU_FCVT_LU_F, FPU_FCVT_F_W,
      FPU_FCVT_F_WU, FPU_FCVT_F_L, FPU_FCVT_F_LU, FPU_FCVT_F_F: op_rounds = 1'b1;
      default: op_rounds = 1'b0;
    endcase
  endfunction

  logic [2:0] rm_eff;
  always_comb begin
    rm_eff        = (in_rm == RM_DYN) ? frm : in_rm;
    in_rm_illegal = op_rounds(in_op) && (rm_eff > RM_RMM);
  end

  assign in_ready   = (state_q == S_IDLE);
  assign out_valid  = (state_q == S_DONE);
  assign out_result = res_q;
  assign out_fflags = flags_q;

  // ---------------------------------------------------------------- operand decode
  logic is_fma3, is_addsub, is_mul, is_f2f, is_i2f, is_misc;   // else: FCVT.int.fmt
  logic fmt_a;      // format operand A is read in (FCVT_F_F reads the other format)
  always_comb begin
    is_fma3   = (op_q == FPU_FMADD) || (op_q == FPU_FMSUB) || (op_q == FPU_FNMSUB)
             || (op_q == FPU_FNMADD);
    is_addsub = (op_q == FPU_FADD) || (op_q == FPU_FSUB);
    is_mul    = (op_q == FPU_FMUL);
    is_f2f    = (op_q == FPU_FCVT_F_F);
    is_i2f    = (op_q == FPU_FCVT_F_W) || (op_q == FPU_FCVT_F_WU) || (op_q == FPU_FCVT_F_L)
             || (op_q == FPU_FCVT_F_LU);
    is_misc   = (op_q == FPU_FMIN) || (op_q == FPU_FMAX) || (op_q == FPU_FSGNJ)
             || (op_q == FPU_FSGNJN) || (op_q == FPU_FSGNJX) || (op_q == FPU_FEQ)
             || (op_q == FPU_FLT) || (op_q == FPU_FLE) || (op_q == FPU_FCLASS)
             || (op_q == FPU_FMV_X_F) || (op_q == FPU_FMV_F_X);
    fmt_a     = is_f2f ? ~fmt_q : fmt_q;
  end

  logic [FLEN-1:0]         val_a, val_b;
  /* verilator lint_off UNUSEDSIGNAL */
  logic [FLEN-1:0]         val_c;      // rs3 is never returned as-is
  logic                    ub, uc, zc; // FCLASS needs only a; a zero addend is exact anyway
  /* verilator lint_on UNUSEDSIGNAL */
  logic                    sa, sb, scc;
  logic signed [EXP_W-1:0] xa, xb, xc, na_e, nb_e;
  logic [MAN_W-1:0]        man_a, man_b, man_c, na_m, nb_m;
  logic                    za, zb, ua, ia, ib, ic, qa, qb, qc, sna, snb, snc;

  vortex_fpu_classify u_cls_a (.fmt(fmt_a), .raw(a_q), .val(val_a), .sign(sa), .exp(xa),
    .man(man_a), .is_zero(za), .is_sub(ua), .is_inf(ia), .is_nan(qa), .is_snan(sna));
  vortex_fpu_classify u_cls_b (.fmt(fmt_q), .raw(b_q), .val(val_b), .sign(sb), .exp(xb),
    .man(man_b), .is_zero(zb), .is_sub(ub), .is_inf(ib), .is_nan(qb), .is_snan(snb));
  vortex_fpu_classify u_cls_c (.fmt(fmt_q), .raw(c_q), .val(val_c), .sign(scc), .exp(xc),
    .man(man_c), .is_zero(zc), .is_sub(uc), .is_inf(ic), .is_nan(qc), .is_snan(snc));
  vortex_fpu_prenorm u_pn_a (.man_in(man_a), .exp_in(xa), .man_out(na_m), .exp_out(na_e));
  vortex_fpu_prenorm u_pn_b (.man_in(man_b), .exp_in(xb), .man_out(nb_m), .exp_out(nb_e));

  // ---------------------------------------------------------------- misc ops
  logic [FLEN-1:0]     misc_res;
  logic [FFLAGS_W-1:0] misc_fl;
  vortex_fpu_misc u_misc (.op(op_q), .fmt(fmt_q), .raw_a(a_q), .val_a(val_a), .val_b(val_b),
    .a_sign(sa), .a_zero(za), .a_sub(ua), .a_inf(ia), .a_nan(qa), .a_snan(sna),
    .b_sign(sb), .b_zero(zb), .b_nan(qb), .b_snan(snb), .result(misc_res), .fflags(misc_fl));

  // ---------------------------------------------------------------- special cases
  // FMA view of the arithmetic ops: x*y + z, FADD/FSUB use y = 1.0, FMUL z = +/-0.
  logic                xs, ys, zs, xz, yz, xi, yi, zi, xn, yn, zn, xsn, ysn, zsn;
  logic                neg_prod, neg_add, sp, sc, inv_mul;
  logic                spec;                 // result fully decided in PRE
  logic [FLEN-1:0]     spec_res, qnan_f, inf_p, inf_c, zero_r;
  logic [FFLAGS_W-1:0] spec_fl;

  function automatic logic [FLEN-1:0] f_inf(input logic fmt, input logic s);
    f_inf = (fmt == FMT_D) ? {s, {D_EW{1'b1}}, {D_FW{1'b0}}}
                           : {NAN_BOX, s, {S_EW{1'b1}}, {S_FW{1'b0}}};
  endfunction
  function automatic logic [FLEN-1:0] f_zero(input logic fmt, input logic s);
    f_zero = (fmt == FMT_D) ? {s, {(FLEN-1){1'b0}}} : {NAN_BOX, s, {(S_W-1){1'b0}}};
  endfunction

  always_comb begin
    xs = sa;  xz = za;  xi = ia;  xn = qa;  xsn = sna;
    ys = is_addsub ? 1'b0 : sb;  yz = is_addsub ? 1'b0 : zb;  yi = is_addsub ? 1'b0 : ib;
    yn = is_addsub ? 1'b0 : qb;  ysn = is_addsub ? 1'b0 : snb;
    neg_prod = (op_q == FPU_FNMSUB) || (op_q == FPU_FNMADD);
    neg_add  = (op_q == FPU_FSUB) || (op_q == FPU_FMSUB) || (op_q == FPU_FNMADD);
    sp = xs ^ ys ^ neg_prod;
    if (is_addsub) begin
      zs = sb;  zi = ib;  zn = qb;  zsn = snb;
    end else if (is_mul) begin
      zs = sp;  zi = 1'b0;  zn = 1'b0;  zsn = 1'b0;
    end else begin
      zs = scc; zi = ic;  zn = qc;  zsn = snc;
    end
    sc = zs ^ (neg_add & ~is_mul);
    inv_mul = (xi & yz) | (xz & yi);

    qnan_f = (fmt_q == FMT_D) ? D_QNAN : {NAN_BOX, S_QNAN};
    inf_p  = f_inf(fmt_q, sp);
    inf_c  = f_inf(fmt_q, sc);
    zero_r = f_zero(fmt_q, sa ^ sb);

    spec     = 1'b0;
    spec_res = qnan_f;
    spec_fl  = '0;
    if (is_misc) begin
      spec = 1'b1;  spec_res = misc_res;  spec_fl = misc_fl;
    end else if (is_addsub || is_mul || is_fma3) begin
      if (xn || yn || zn) begin
        spec = 1'b1;  spec_fl[FL_NV] = xsn | ysn | zsn | inv_mul;
      end else if (inv_mul) begin
        spec = 1'b1;  spec_fl[FL_NV] = 1'b1;
      end else if (xi || yi) begin
        spec = 1'b1;
        if (zi && (sc != sp)) spec_fl[FL_NV] = 1'b1;
        else                  spec_res = inf_p;
      end else if (zi) begin
        spec = 1'b1;  spec_res = inf_c;
      end
    end else if (op_q == FPU_FDIV) begin
      if (qa || qb) begin
        spec = 1'b1;  spec_fl[FL_NV] = sna | snb;
      end else if ((ia && ib) || (za && zb)) begin
        spec = 1'b1;  spec_fl[FL_NV] = 1'b1;
      end else if (ia || zb) begin
        spec = 1'b1;  spec_res = f_inf(fmt_q, sa ^ sb);  spec_fl[FL_DZ] = zb & ~ia;
      end else if (za || ib) begin
        spec = 1'b1;  spec_res = zero_r;
      end
    end else if (op_q == FPU_FSQRT) begin
      if (qa) begin
        spec = 1'b1;  spec_fl[FL_NV] = sna;
      end else if (za) begin
        spec = 1'b1;  spec_res = val_a;
      end else if (sa) begin
        spec = 1'b1;  spec_fl[FL_NV] = 1'b1;
      end else if (ia) begin
        spec = 1'b1;  spec_res = val_a;
      end
    end else if (is_f2f) begin
      if (qa) begin
        spec = 1'b1;  spec_fl[FL_NV] = sna;
      end else if (ia) begin
        spec = 1'b1;  spec_res = f_inf(fmt_q, sa);
      end else if (za) begin
        spec = 1'b1;  spec_res = f_zero(fmt_q, sa);
      end
    end
  end

  // ---------------------------------------------------------------- integer source
  logic          i_word, i_signed, i_neg;
  logic [XL-1:0] i_ext, i_abs;
  always_comb begin
    i_word   = (op_q == FPU_FCVT_F_W) || (op_q == FPU_FCVT_F_WU)
            || (op_q == FPU_FCVT_W_F) || (op_q == FPU_FCVT_WU_F);
    i_signed = (op_q == FPU_FCVT_F_W) || (op_q == FPU_FCVT_F_L)
            || (op_q == FPU_FCVT_W_F) || (op_q == FPU_FCVT_L_F);
    i_ext    = i_word ? (i_signed ? {{(XL-WL){a_q[WL-1]}}, a_q[WL-1:0]}
                                  : {{(XL-WL){1'b0}}, a_q[WL-1:0]})
                      : a_q;
    i_neg    = i_signed & i_ext[XL-1];
    i_abs    = i_neg ? (~i_ext + XL'(1)) : i_ext;
  end

  // ---------------------------------------------------------------- MUL datapath
  /* verilator lint_off UNUSEDSIGNAL */
  logic [ACC_W+MUL_DIGIT_W:0] mul_sum;   // low digit is always shifted out, top bit is 0
  /* verilator lint_on UNUSEDSIGNAL */
  logic [ACC_W-1:0]           mul_next;
  always_comb begin
    mul_sum  = {{(MUL_DIGIT_W+1){1'b0}}, wide_q[ACC_W-1:0]}
             + ({{(ACC_W+1){1'b0}}, aux_q[MUL_DIGIT_W-1:0]} * {{(ACC_W+MUL_DIGIT_W+1-MAN_W){1'b0}}, ma_q}
                << MB_W);
    mul_next = mul_sum[ACC_W+MUL_DIGIT_W-1:MUL_DIGIT_W];
  end

  // ---------------------------------------------------------------- ADD datapath
  logic [SW-1:0]           add_mag;
  logic signed [EXP_W-1:0] add_e0;
  logic                    add_sign, add_zero;
  vortex_fpu_fma_add #(.SW(SW)) u_add (
    .prod(wide_q[PW-1:0]), .ep(ep_q), .sign_p(sp_q), .prod_zero(pz_q),
    .mc(mc_q), .ec(ec_q), .sign_c(sc_q), .rm(rm_q),
    .mag(add_mag), .e0(add_e0), .sign(add_sign), .is_zero(add_zero));

  // ---------------------------------------------------------------- DIV / SQRT datapath
  // One shared subtractor. DIV: rem - divisor, rem <<= 1. SQRT: (rem<<2 | next 2 radicand
  // bits) - (root<<2 | 1).
  logic             is_sqrt_q;
  logic [REM_W-1:0] sub_a, sub_b, sub_d, rem_next;
  logic             sub_ge;
  always_comb begin
    is_sqrt_q = (op_q == FPU_FSQRT);
    if (is_sqrt_q) begin
      sub_a = {rem_q[REM_W-3:0], aux_q[AUX_W-1 -: 2]};
      sub_b = {{(REM_W-ROOT_W-2){1'b0}}, wide_q[ROOT_W-1:0], 2'b01};
    end else begin
      sub_a = rem_q;
      sub_b = {{(REM_W-MAN_W){1'b0}}, mb_q};
    end
    sub_d    = sub_a - sub_b;
    sub_ge   = (sub_a >= sub_b);
    rem_next = sub_ge ? sub_d : sub_a;
    if (!is_sqrt_q) rem_next = rem_next << 1;
  end

  // ---------------------------------------------------------------- F2I
  logic [FLEN-1:0]     f2i_res;
  logic [FFLAGS_W-1:0] f2i_fl;
  vortex_fpu_f2i u_f2i (.is_word(i_word), .is_signed(i_signed), .rm(rm_q), .sign(sa),
    .is_zero(za), .is_inf(ia), .is_nan(qa), .man(ma_q), .exp(ea_q),
    .result(f2i_res), .fflags(f2i_fl));

  // ---------------------------------------------------------------- NORM / ROUND
  logic [NSIG_W-1:0]       nrm_sig;
  logic signed [EXP_W-1:0] nrm_e;
  logic                    nrm_st;
  vortex_fpu_norm #(.W(SW), .OUT_W(NSIG_W)) u_norm (.v(wide_q), .e0(e0_q),
    .sticky_in(sticky_q), .sig(nrm_sig), .e_lead(nrm_e), .sticky(nrm_st));

  logic [FLEN-1:0]     rnd_res;
  logic [FFLAGS_W-1:0] rnd_fl;
  vortex_fpu_round #(.SIG_W(NSIG_W)) u_round (.fmt(fmt_q), .rm(rm_q), .sign(sign_q),
    .e_lead(ne_q), .sig(nsig_q), .sticky(nst_q), .result(rnd_res), .fflags(rnd_fl));

  // ---------------------------------------------------------------- sequencer
  logic signed [EXP_W-1:0] sq_e0;
  always_comb begin
    sq_e0 = (na_e - ((fmt_q == FMT_D) ? $signed(EXP_W'(SQ_OFF_D)) : $signed(EXP_W'(SQ_OFF_S))))
            >>> 1;
  end

  // Asynchronous active-low reset, like the core that instantiates the unit.
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state_q  <= S_IDLE;
      op_q     <= FPU_FADD;
      fmt_q    <= FMT_S;
      rm_q     <= RM_RNE;
      a_q      <= '0;  b_q  <= '0;  c_q  <= '0;
      ma_q     <= '0;  mb_q <= '0;  mc_q <= '0;
      ea_q     <= '0;  ec_q <= '0;  ep_q <= '0;  e0_q <= '0;  ne_q <= '0;
      sp_q     <= 1'b0; sc_q <= 1'b0; pz_q <= 1'b0; sign_q <= 1'b0;
      sticky_q <= 1'b0; nst_q <= 1'b0;
      wide_q   <= '0;  aux_q <= '0;  rem_q <= '0;  cnt_q <= '0;  nsig_q <= '0;
      res_q    <= '0;  flags_q <= '0;
    end else begin
      case (state_q)
        S_IDLE: if (in_valid) begin
          op_q  <= in_op;
          fmt_q <= in_fmt;
          rm_q  <= rm_eff;
          a_q   <= in_a;
          b_q   <= in_b;
          c_q   <= in_c;
          state_q <= S_PRE;
        end

        S_PRE: begin
          ma_q <= na_m;  ea_q <= na_e;
          mb_q <= nb_m;
          sp_q <= sp;
          sc_q <= sc;
          sticky_q <= 1'b0;
          if (spec) begin
            res_q   <= spec_res;
            flags_q <= spec_fl;
            state_q <= S_DONE;
          end else if (is_addsub) begin
            // product bypass: x * 1.0 == x << (MAN_W-1)
            wide_q  <= {{(SW-PW+1){1'b0}}, na_m, {(MAN_W-1){1'b0}}};
            ep_q    <= na_e;
            pz_q    <= za;
            mc_q    <= man_b;
            ec_q    <= xb;
            state_q <= S_ADD;
          end else if (is_mul || is_fma3) begin
            wide_q  <= '0;
            aux_q   <= {{(AUX_W-MAN_W){1'b0}}, nb_m};
            ep_q    <= na_e + nb_e;
            pz_q    <= za | zb;
            mc_q    <= is_mul ? '0 : man_c;
            ec_q    <= xc;
            cnt_q   <= CNT_W'(MUL_N);
            state_q <= S_MUL;
          end else if (op_q == FPU_FDIV) begin
            wide_q  <= '0;
            rem_q   <= {{(REM_W-MAN_W){1'b0}}, na_m};
            sign_q  <= sa ^ sb;
            e0_q    <= na_e - nb_e - ((fmt_q == FMT_D) ? EXP_W'(NQ_D - 1) : EXP_W'(NQ_S - 1));
            cnt_q   <= (fmt_q == FMT_D) ? CNT_W'(NQ_D) : CNT_W'(NQ_S);
            state_q <= S_DIV;
          end else if (op_q == FPU_FSQRT) begin
            wide_q  <= '0;
            rem_q   <= '0;
            // radicand top-aligned: odd exponent -> X = man << 3 (in D terms), even -> << 2
            aux_q   <= {na_m, {(AUX_W-MAN_W){1'b0}}} >> (na_e[0] ? 0 : SQ_SH_ODD - SQ_SH_EVEN);
            sign_q  <= 1'b0;
            e0_q    <= sq_e0;
            cnt_q   <= (fmt_q == FMT_D) ? CNT_W'(NR_D) : CNT_W'(NR_S);
            state_q <= S_SQRT;
          end else if (is_i2f) begin
            if (i_ext == '0) begin
              res_q   <= f_zero(fmt_q, 1'b0);
              flags_q <= '0;
              state_q <= S_DONE;
            end else begin
              wide_q  <= {{(SW-XL){1'b0}}, i_abs};
              e0_q    <= '0;
              sign_q  <= i_neg;
              state_q <= S_NORM;
            end
          end else if (is_f2f) begin
            wide_q  <= {{(SW-MAN_W){1'b0}}, na_m};
            e0_q    <= na_e - EXP_W'(D_FW);
            sign_q  <= sa;
            state_q <= S_NORM;
          end else begin            // FCVT.W/WU/L/LU
            state_q <= S_F2I;
          end
        end

        S_MUL: begin
          wide_q <= {{(SW-ACC_W){1'b0}}, mul_next};
          aux_q  <= aux_q >> MUL_DIGIT_W;
          cnt_q  <= cnt_q - CNT_W'(1);
          if (cnt_q == CNT_W'(1)) state_q <= S_ADD;
        end

        S_ADD: begin
          if (add_zero) begin
            res_q   <= f_zero(fmt_q, add_sign);
            flags_q <= '0;
            state_q <= S_DONE;
          end else begin
            wide_q  <= add_mag;
            e0_q    <= add_e0;
            sign_q  <= add_sign;
            state_q <= S_NORM;
          end
        end

        S_DIV, S_SQRT: begin
          rem_q  <= rem_next;
          wide_q <= {wide_q[SW-2:0], sub_ge};
          if (state_q == S_SQRT) aux_q <= aux_q << 2;
          cnt_q  <= cnt_q - CNT_W'(1);
          if (cnt_q == CNT_W'(1)) begin
            sticky_q <= (rem_next != '0);
            state_q  <= S_NORM;
          end
        end

        S_F2I: begin
          res_q   <= f2i_res;
          flags_q <= f2i_fl;
          state_q <= S_DONE;
        end

        S_NORM: begin
          nsig_q  <= nrm_sig;
          ne_q    <= nrm_e;
          nst_q   <= nrm_st;
          state_q <= S_ROUND;
        end

        S_ROUND: begin
          res_q   <= rnd_res;
          flags_q <= rnd_fl;
          state_q <= S_DONE;
        end

        S_DONE: if (out_ready) state_q <= S_IDLE;

        default: state_q <= S_IDLE;
      endcase
    end
  end
endmodule
`endif
