// vortex_fpu_decode.sv — RV64 F/D instruction decode for the PRIV=1 hart (ADR 0019).
//
// Maps a 32-bit instruction with an FP major opcode (LOAD-FP, STORE-FP, FMADD,
// FMSUB, FNMSUB, FNMADD, OP-FP) to a vortex_fpu operation, or says it is not a
// legal F/D instruction (`valid` = 0: the H and Q formats, reserved funct fields).
// The reference for this table is model/fpu_model.py::decode_fp; the FP co-sim
// (verif/priv/test_fp_random.py) fuzzes the two against each other over random
// funct7/rs2/rm fields. Rounding-mode legality (rm 5/6, DYN with frm > 4) is not
// decided here: vortex_fpu's in_rm_illegal does it, with frm.
//
// rd_int: the result goes to x[rd] (compares, FCLASS, FCVT.W/L.fmt, FMV.X.fmt).
// rs1_int: rs1 is an x register (loads/stores, FCVT.fmt.W/L, FMV.fmt.X).
`ifndef VORTEX_FPU_DECODE_SV
`define VORTEX_FPU_DECODE_SV
module vortex_fpu_decode
  import vortex_fpu_pkg::*;
(
  /* verilator lint_off UNUSEDSIGNAL */   // rs1 and rd are register numbers only
  input  logic [31:0] inst,
  /* verilator lint_on UNUSEDSIGNAL */
  output logic        valid,
  output logic        is_load,     // FLW / FLD
  output logic        is_store,    // FSW / FSD
  output fpu_op_t     op,
  output logic        fmt,         // FMT_S / FMT_D (the access width for loads and stores)
  output logic        rd_int,
  output logic        rs1_int
);
  localparam logic [6:0] OPC_LOAD_FP  = 7'b0000111;
  localparam logic [6:0] OPC_STORE_FP = 7'b0100111;
  localparam logic [6:0] OPC_FMADD    = 7'b1000011;
  localparam logic [6:0] OPC_FMSUB    = 7'b1000111;
  localparam logic [6:0] OPC_FNMSUB   = 7'b1001011;
  localparam logic [6:0] OPC_FNMADD   = 7'b1001111;
  localparam logic [6:0] OPC_OP_FP    = 7'b1010011;
  localparam logic [2:0] F3_W         = 3'b010;     // FLW / FSW
  localparam logic [2:0] F3_D         = 3'b011;     // FLD / FSD
  // OP-FP funct5 (inst[31:27])
  localparam logic [4:0] F5_FADD   = 5'b00000;
  localparam logic [4:0] F5_FSUB   = 5'b00001;
  localparam logic [4:0] F5_FMUL   = 5'b00010;
  localparam logic [4:0] F5_FDIV   = 5'b00011;
  localparam logic [4:0] F5_FSGNJ  = 5'b00100;
  localparam logic [4:0] F5_FMINMAX = 5'b00101;
  localparam logic [4:0] F5_FCVT_FF = 5'b01000;
  localparam logic [4:0] F5_FSQRT  = 5'b01011;
  localparam logic [4:0] F5_FCMP   = 5'b10100;
  localparam logic [4:0] F5_FCVT_IF = 5'b11000;     // float -> integer
  localparam logic [4:0] F5_FCVT_FI = 5'b11010;     // integer -> float
  localparam logic [4:0] F5_FMV_XF = 5'b11100;      // FMV.X.fmt (funct3 0), FCLASS (funct3 1)
  localparam logic [4:0] F5_FMV_FX = 5'b11110;
  localparam logic [4:0] RS2_MAX_CVT = 5'd3;        // W, WU, L, LU

  logic [6:0] opc;
  logic [2:0] f3;
  logic [4:0] rs2, f5;
  logic [1:0] fmt2;
  assign opc  = inst[6:0];
  assign f3   = inst[14:12];
  assign rs2  = inst[24:20];
  assign f5   = inst[31:27];
  assign fmt2 = inst[26:25];

  always_comb begin
    valid    = 1'b0;
    is_load  = 1'b0;
    is_store = 1'b0;
    rd_int   = 1'b0;
    rs1_int  = 1'b0;
    op       = FPU_FADD;
    fmt      = fmt2[0];
    unique case (opc)
      OPC_LOAD_FP, OPC_STORE_FP: begin
        valid    = (f3 == F3_W) || (f3 == F3_D);
        is_load  = (opc == OPC_LOAD_FP);
        is_store = (opc == OPC_STORE_FP);
        rs1_int  = 1'b1;
        fmt      = f3[0];
      end
      OPC_FMADD : begin valid = !fmt2[1]; op = FPU_FMADD;  end
      OPC_FMSUB : begin valid = !fmt2[1]; op = FPU_FMSUB;  end
      OPC_FNMSUB: begin valid = !fmt2[1]; op = FPU_FNMSUB; end
      OPC_FNMADD: begin valid = !fmt2[1]; op = FPU_FNMADD; end
      OPC_OP_FP: begin
        unique case (f5)
          F5_FADD: begin valid = 1'b1; op = FPU_FADD; end
          F5_FSUB: begin valid = 1'b1; op = FPU_FSUB; end
          F5_FMUL: begin valid = 1'b1; op = FPU_FMUL; end
          F5_FDIV: begin valid = 1'b1; op = FPU_FDIV; end
          F5_FSQRT: begin valid = (rs2 == 5'd0); op = FPU_FSQRT; end
          F5_FSGNJ: begin
            valid = (f3 <= 3'd2);
            op    = (f3 == 3'd0) ? FPU_FSGNJ : (f3 == 3'd1) ? FPU_FSGNJN : FPU_FSGNJX;
          end
          F5_FMINMAX: begin
            valid = (f3 <= 3'd1);
            op    = (f3 == 3'd0) ? FPU_FMIN : FPU_FMAX;
          end
          F5_FCVT_FF: begin             // FCVT.S.D (fmt S, rs2 = 1) / FCVT.D.S (fmt D, rs2 = 0)
            valid = (rs2 == {4'd0, !fmt2[0]});
            op    = FPU_FCVT_F_F;
          end
          F5_FCMP: begin
            valid  = (f3 <= 3'd2);
            op     = (f3 == 3'd0) ? FPU_FLE : (f3 == 3'd1) ? FPU_FLT : FPU_FEQ;
            rd_int = 1'b1;
          end
          F5_FMV_XF: begin
            valid  = (rs2 == 5'd0) && (f3 <= 3'd1);
            op     = (f3 == 3'd1) ? FPU_FCLASS : FPU_FMV_X_F;
            rd_int = 1'b1;
          end
          F5_FMV_FX: begin
            valid   = (rs2 == 5'd0) && (f3 == 3'd0);
            op      = FPU_FMV_F_X;
            rs1_int = 1'b1;
          end
          F5_FCVT_IF: begin
            valid  = (rs2 <= RS2_MAX_CVT);
            op     = FPU_FCVT_W_F + fpu_op_t'(rs2[1:0]);
            rd_int = 1'b1;
          end
          F5_FCVT_FI: begin
            valid   = (rs2 <= RS2_MAX_CVT);
            op      = FPU_FCVT_F_W + fpu_op_t'(rs2[1:0]);
            rs1_int = 1'b1;
          end
          default: valid = 1'b0;
        endcase
        if (fmt2[1]) valid = 1'b0;      // H and Q: not implemented
      end
      default: valid = 1'b0;
    endcase
  end
endmodule : vortex_fpu_decode
`endif
