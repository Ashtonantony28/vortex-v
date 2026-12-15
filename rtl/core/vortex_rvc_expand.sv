// vortex_rvc_expand.sv — RV64C compressed instruction expander (ADR 0018).
//
// Turns a 16-bit RVC encoding (c[1:0] != 2'b11) into the equivalent 32-bit
// instruction, which the ordinary decoder then decodes. Reserved encodings, and
// the floating-point loads/stores (C.FLD, C.FSD, C.FLDSP, C.FSDSP) while no FPU
// is attached (FP_EN = 0), raise `illegal`; the output word is then don't-care.
//
// HINT encodings (rd = x0 forms of C.ADDI/C.LI/C.LUI/C.SLLI/C.MV/C.ADD, shamt 0)
// expand to the base instruction they alias, which writes x0: a no-op.
//
// FPU hook (ADR 0018 sec. "F/D integration"): with FP_EN = 1 the four FP
// load/store forms expand to FLD/FSD; the core then routes them to vortex_fpu.
`ifndef VORTEX_RVC_EXPAND_SV
`define VORTEX_RVC_EXPAND_SV
module vortex_rvc_expand
  import vortex_pkg::*;
#(
  parameter bit FP_EN = 1'b0
) (
  input  logic [15:0] c,
  output logic [31:0] inst,
  output logic        illegal
);
  localparam logic [6:0] OPC_LOAD_FP  = 7'b0000111;
  localparam logic [6:0] OPC_STORE_FP = 7'b0100111;
  localparam logic [4:0] X0 = 5'd0;
  localparam logic [4:0] X1 = 5'd1;
  localparam logic [4:0] X2 = 5'd2;

  function automatic logic [31:0] enc_i(input logic [11:0] imm, input logic [4:0] rs1,
                                        input logic [2:0] f3, input logic [4:0] rd,
                                        input logic [6:0] opc);
    return {imm, rs1, f3, rd, opc};
  endfunction
  function automatic logic [31:0] enc_s(input logic [11:0] imm, input logic [4:0] rs2,
                                        input logic [4:0] rs1, input logic [2:0] f3,
                                        input logic [6:0] opc);
    return {imm[11:5], rs2, rs1, f3, imm[4:0], opc};
  endfunction
  function automatic logic [31:0] enc_r(input logic [6:0] f7, input logic [4:0] rs2,
                                        input logic [4:0] rs1, input logic [2:0] f3,
                                        input logic [4:0] rd, input logic [6:0] opc);
    return {f7, rs2, rs1, f3, rd, opc};
  endfunction
  /* verilator lint_off UNUSEDSIGNAL */   // offset bit 0 is implicit in B/J formats
  function automatic logic [31:0] enc_b(input logic [12:0] imm, input logic [4:0] rs2,
                                        input logic [4:0] rs1, input logic [2:0] f3);
    return {imm[12], imm[10:5], rs2, rs1, f3, imm[4:1], imm[11], OPC_BRANCH};
  endfunction
  function automatic logic [31:0] enc_j(input logic [20:0] imm, input logic [4:0] rd);
    return {imm[20], imm[10:1], imm[11], imm[19:12], rd, OPC_JAL};
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  logic [2:0]  f3;
  logic [4:0]  rd, rs2, rdp, rs1p, rs2p;
  logic [11:0] imm6;            // sext({c[12], c[6:2]}): C.ADDI/ADDIW/LI/ANDI
  logic [5:0]  shamt;
  logic [11:0] lw_off, ld_off, lwsp_off, ldsp_off, swsp_off, sdsp_off, addi4spn_imm, addi16sp_imm;
  logic [19:0] lui_imm;
  logic [12:0] b_off;
  logic [20:0] j_off;

  assign f3    = c[15:13];
  assign rd    = c[11:7];
  assign rs2   = c[6:2];
  assign rdp   = {2'b01, c[4:2]};
  assign rs1p  = {2'b01, c[9:7]};
  assign rs2p  = {2'b01, c[4:2]};
  assign imm6  = {{6{c[12]}}, c[12], c[6:2]};
  assign shamt = {c[12], c[6:2]};
  assign lw_off       = {5'd0, c[5], c[12:10], c[6], 2'b00};
  assign ld_off       = {4'd0, c[6:5], c[12:10], 3'b000};
  assign lwsp_off     = {4'd0, c[3:2], c[12], c[6:4], 2'b00};
  assign ldsp_off     = {3'd0, c[4:2], c[12], c[6:5], 3'b000};
  assign swsp_off     = {4'd0, c[8:7], c[12:9], 2'b00};
  assign sdsp_off     = {3'd0, c[9:7], c[12:10], 3'b000};
  assign addi4spn_imm = {2'd0, c[10:7], c[12:11], c[5], c[6], 2'b00};
  assign addi16sp_imm = {{3{c[12]}}, c[4:3], c[5], c[2], c[6], 4'b0000};
  assign lui_imm      = {{15{c[12]}}, c[6:2]};
  assign b_off        = {{5{c[12]}}, c[6:5], c[2], c[11:10], c[4:3], 1'b0};
  assign j_off        = {{10{c[12]}}, c[8], c[10:9], c[6], c[7], c[2], c[11], c[5:3], 1'b0};

  always_comb begin
    inst    = 32'h0000_0013;      // nop
    illegal = 1'b0;
    unique case (c[1:0])
      2'b00: begin
        unique case (f3)
          3'b000: begin                                           // C.ADDI4SPN
            inst    = enc_i(addi4spn_imm, X2, 3'b000, rdp, OPC_OP_IMM);
            illegal = (addi4spn_imm == 12'd0);
          end
          3'b001: begin                                           // C.FLD
            inst    = enc_i(ld_off, rs1p, 3'b011, rdp, OPC_LOAD_FP);
            illegal = !FP_EN;
          end
          3'b010: inst = enc_i(lw_off, rs1p, 3'b010, rdp, OPC_LOAD);    // C.LW
          3'b011: inst = enc_i(ld_off, rs1p, 3'b011, rdp, OPC_LOAD);    // C.LD
          3'b101: begin                                           // C.FSD
            inst    = enc_s(ld_off, rs2p, rs1p, 3'b011, OPC_STORE_FP);
            illegal = !FP_EN;
          end
          3'b110: inst = enc_s(lw_off, rs2p, rs1p, 3'b010, OPC_STORE);  // C.SW
          3'b111: inst = enc_s(ld_off, rs2p, rs1p, 3'b011, OPC_STORE);  // C.SD
          default: illegal = 1'b1;                                // 100: reserved
        endcase
      end
      2'b01: begin
        unique case (f3)
          3'b000: inst = enc_i(imm6, rd, 3'b000, rd, OPC_OP_IMM);       // C.ADDI
          3'b001: begin                                           // C.ADDIW
            inst    = enc_i(imm6, rd, 3'b000, rd, OPC_OP_IMM_W);
            illegal = (rd == X0);
          end
          3'b010: inst = enc_i(imm6, X0, 3'b000, rd, OPC_OP_IMM);       // C.LI
          3'b011: begin
            if (rd == X2) begin                                   // C.ADDI16SP
              inst    = enc_i(addi16sp_imm, X2, 3'b000, X2, OPC_OP_IMM);
              illegal = (addi16sp_imm == 12'd0);
            end else begin                                        // C.LUI
              inst    = {lui_imm, rd, OPC_LUI};
              illegal = ({c[12], c[6:2]} == 6'd0);
            end
          end
          3'b100: begin
            unique case (c[11:10])
              2'b00: inst = enc_r({1'b0, 6'b000000}, shamt[4:0], rs1p, 3'b101, rs1p, OPC_OP_IMM)
                          | (32'(shamt[5]) << 25);                // C.SRLI
              2'b01: inst = enc_r({1'b0, 6'b100000}, shamt[4:0], rs1p, 3'b101, rs1p, OPC_OP_IMM)
                          | (32'(shamt[5]) << 25);                // C.SRAI
              2'b10: inst = enc_i(imm6, rs1p, 3'b111, rs1p, OPC_OP_IMM); // C.ANDI
              default: begin
                if (!c[12]) begin
                  unique case (c[6:5])
                    2'b00: inst = enc_r(7'b0100000, rs2p, rs1p, 3'b000, rs1p, OPC_OP); // C.SUB
                    2'b01: inst = enc_r(7'b0000000, rs2p, rs1p, 3'b100, rs1p, OPC_OP); // C.XOR
                    2'b10: inst = enc_r(7'b0000000, rs2p, rs1p, 3'b110, rs1p, OPC_OP); // C.OR
                    default: inst = enc_r(7'b0000000, rs2p, rs1p, 3'b111, rs1p, OPC_OP); // C.AND
                  endcase
                end else begin
                  unique case (c[6:5])
                    2'b00: inst = enc_r(7'b0100000, rs2p, rs1p, 3'b000, rs1p, OPC_OP_W); // C.SUBW
                    2'b01: inst = enc_r(7'b0000000, rs2p, rs1p, 3'b000, rs1p, OPC_OP_W); // C.ADDW
                    default: illegal = 1'b1;                      // reserved
                  endcase
                end
              end
            endcase
          end
          3'b101: inst = enc_j(j_off, X0);         // C.J
          3'b110: inst = enc_b(b_off, X0, rs1p, 3'b000);          // C.BEQZ
          default: inst = enc_b(b_off, X0, rs1p, 3'b001);         // C.BNEZ
        endcase
      end
      2'b10: begin
        unique case (f3)
          3'b000: inst = enc_r({1'b0, 6'b000000}, shamt[4:0], rd, 3'b001, rd, OPC_OP_IMM)
                       | (32'(shamt[5]) << 25);                   // C.SLLI
          3'b001: begin                                           // C.FLDSP
            inst    = enc_i(ldsp_off, X2, 3'b011, rd, OPC_LOAD_FP);
            illegal = !FP_EN;
          end
          3'b010: begin                                           // C.LWSP
            inst    = enc_i(lwsp_off, X2, 3'b010, rd, OPC_LOAD);
            illegal = (rd == X0);
          end
          3'b011: begin                                           // C.LDSP
            inst    = enc_i(ldsp_off, X2, 3'b011, rd, OPC_LOAD);
            illegal = (rd == X0);
          end
          3'b100: begin
            if (!c[12]) begin
              if (rs2 == X0) begin                                // C.JR
                inst    = enc_i(12'd0, rd, 3'b000, X0, OPC_JALR);
                illegal = (rd == X0);
              end else begin                                      // C.MV
                inst = enc_r(7'b0000000, rs2, X0, 3'b000, rd, OPC_OP);
              end
            end else begin
              if ((rd == X0) && (rs2 == X0)) begin                // C.EBREAK
                inst = INST_EBREAK;
              end else if (rs2 == X0) begin                       // C.JALR
                inst = enc_i(12'd0, rd, 3'b000, X1, OPC_JALR);
              end else begin                                      // C.ADD
                inst = enc_r(7'b0000000, rs2, rd, 3'b000, rd, OPC_OP);
              end
            end
          end
          3'b101: begin                                           // C.FSDSP
            inst    = enc_s(sdsp_off, rs2, X2, 3'b011, OPC_STORE_FP);
            illegal = !FP_EN;
          end
          3'b110: inst = enc_s(swsp_off, rs2, X2, 3'b010, OPC_STORE);   // C.SWSP
          default: inst = enc_s(sdsp_off, rs2, X2, 3'b011, OPC_STORE);  // C.SDSP
        endcase
      end
      default: illegal = 1'b1;                                    // not a compressed encoding
    endcase
  end
endmodule : vortex_rvc_expand
`endif
