// vortex_fpregfile.sv — the 32 x FLEN floating-point register file (ADR 0019).
//
// f0-f31, no hard-wired zero. Three combinational read ports (rs1, rs2 and rs3 of
// the fused multiply-adds), one synchronous write port. Values are stored raw: a
// single is NaN-boxed by whoever writes it (vortex_fpu, or the core for FLW).
// Asynchronous active-low reset to zero, like the integer register file.
`ifndef VORTEX_FPREGFILE_SV
`define VORTEX_FPREGFILE_SV
module vortex_fpregfile #(
  parameter int unsigned FLEN  = 64,
  parameter int unsigned NREGS = 32,
  parameter int unsigned AW    = $clog2(NREGS)
) (
  input  logic              clk,
  input  logic              rst_n,

  input  logic [AW-1:0]     rs1_addr,
  output logic [FLEN-1:0]   rs1_data,
  input  logic [AW-1:0]     rs2_addr,
  output logic [FLEN-1:0]   rs2_data,
  input  logic [AW-1:0]     rs3_addr,
  output logic [FLEN-1:0]   rs3_data,

  input  logic              we,
  input  logic [AW-1:0]     rd_addr,
  input  logic [FLEN-1:0]   rd_data
);
  logic [FLEN-1:0] regs [NREGS-1:0];

  assign rs1_data = regs[rs1_addr];
  assign rs2_data = regs[rs2_addr];
  assign rs3_data = regs[rs3_addr];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int unsigned i = 0; i < NREGS; i++) begin
        regs[i] <= '0;
      end
    end else if (we) begin
      regs[rd_addr] <= rd_data;
    end
  end
endmodule : vortex_fpregfile
`endif
