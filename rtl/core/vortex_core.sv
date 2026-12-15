// vortex_core.sv — Vortex-V in-order core (top level).
//
// PRIV selects the build (ADR 0018):
//   * PRIV = 0 (default): the M1 machine-mode RV64IM + Xmlacc core
//     (vortex_core_m, docs/M1-INTERFACE-v1.md), bit-for-bit as before. The ports
//     added for PRIV = 1 are ignored (inputs) or tied off (imem_req = 1,
//     fencei = 0, dbg_priv = M).
//   * PRIV = 1: the OS-capable hart (vortex_core_priv): M/S/U, Sv39 MMU, RV64IMAC,
//     and the M2 memory contract (stall, access faults, fence.i pulse,
//     docs/M2-INTERFACE.md).
//   * PRIV = 1, FPU = 1: the same hart with F and D, i.e. RV64GC (ADR 0019). FPU is
//     only valid with PRIV = 1.
`ifndef VORTEX_CORE_SV
`define VORTEX_CORE_SV
module vortex_core
  import vortex_pkg::*;
#(
  parameter int unsigned      XLEN         = 64,
  parameter logic [XLEN-1:0]  RESET_PC     = 64'h8000_0000,
  parameter logic [XLEN-1:0]  TOHOST_ADDR  = 64'h8000_1000,
  parameter bit               PRIV         = 1'b0,
  parameter int unsigned      HARTID       = 0,
  parameter int unsigned      ITLB_ENTRIES = 4,
  parameter int unsigned      DTLB_ENTRIES = 8,
  parameter bit               FPU          = 1'b0,   // F/D; needs PRIV = 1 (ADR 0019)
  parameter int unsigned      FPU_MUL_DIGIT_W = 4    // FMA multiplier bits per cycle
) (
  input  logic              clk,
  input  logic              rst_n,

  // Instruction fetch (imem_addr is 4-byte aligned)
  output logic [XLEN-1:0]   imem_addr,
  output logic              imem_req,      // M2: the core uses imem_rdata this cycle
  input  logic [31:0]       imem_rdata,
  input  logic              imem_err,      // M2: fetch access fault

  // Data memory
  output logic              dmem_req,
  output logic              dmem_we,
  output logic [XLEN-1:0]   dmem_addr,
  output logic [1:0]        dmem_size,
  output logic [XLEN-1:0]   dmem_wdata,
  input  logic [XLEN-1:0]   dmem_rdata,
  input  logic              dmem_err,      // M2: load/store access fault

  // M2 memory contract
  input  logic              stall,         // hold: nothing changes this cycle
  output logic              fencei,        // one-cycle pulse after a fence.i retires

  // Interrupts and time
  input  logic              irq_timer,     // M1 v1.2: mip.MTIP (OR'd with irq_mtip in PRIV=1)
  input  logic              irq_ext,       // M1 v1.3: mip.MEIP (OR'd with irq_meip in PRIV=1)
  input  logic [63:0]       mtime,         // M2: the `time` CSR
  input  logic              irq_msip,
  input  logic              irq_mtip,
  input  logic              irq_meip,
  input  logic              irq_seip,

  // Debug / retire introspection (co-sim oracle)
  output logic              dbg_retire_valid,
  output logic [XLEN-1:0]   dbg_retire_pc,
  output logic              dbg_wb_valid,
  output logic [4:0]        dbg_wb_rd,
  output logic [XLEN-1:0]   dbg_wb_data,
  output logic              dbg_mlstat_sat,
  output logic              dbg_irq,
  output logic [1:0]        dbg_priv,      // M2: current privilege level
  output logic              dbg_wb_fp,     // FPU = 1: the write-back is to f[dbg_wb_rd]
  output logic [FFLAGS_BITS-1:0] dbg_fflags // FPU = 1: fcsr.fflags
);
  initial begin
    if (FPU && !PRIV) $error("vortex_core: FPU = 1 needs PRIV = 1");
  end

  if (PRIV == 1'b0) begin : g_m
    vortex_core_m #(
      .XLEN        (XLEN),
      .RESET_PC    (RESET_PC),
      .TOHOST_ADDR (TOHOST_ADDR)
    ) u_core (
      .clk              (clk),
      .rst_n            (rst_n),
      .imem_addr        (imem_addr),
      .imem_rdata       (imem_rdata),
      .dmem_req         (dmem_req),
      .dmem_we          (dmem_we),
      .dmem_addr        (dmem_addr),
      .dmem_size        (dmem_size),
      .dmem_wdata       (dmem_wdata),
      .dmem_rdata       (dmem_rdata),
      .irq_timer        (irq_timer),
      .irq_ext          (irq_ext),
      .dbg_retire_valid (dbg_retire_valid),
      .dbg_retire_pc    (dbg_retire_pc),
      .dbg_wb_valid     (dbg_wb_valid),
      .dbg_wb_rd        (dbg_wb_rd),
      .dbg_wb_data      (dbg_wb_data),
      .dbg_mlstat_sat   (dbg_mlstat_sat),
      .dbg_irq          (dbg_irq)
    );
    assign imem_req = 1'b1;
    assign fencei   = 1'b0;
    assign dbg_priv = PRV_M;
    assign dbg_wb_fp  = 1'b0;
    assign dbg_fflags = '0;
    /* verilator lint_off UNUSEDSIGNAL */   // M2 inputs: PRIV = 0 ignores them
    logic unused_m2;
    assign unused_m2 = ^{imem_err, dmem_err, stall, mtime, irq_msip, irq_mtip, irq_meip,
                         irq_seip};
    /* verilator lint_on UNUSEDSIGNAL */
  end else begin : g_priv
    vortex_core_priv #(
      .XLEN         (XLEN),
      .RESET_PC     (RESET_PC),
      .TOHOST_ADDR  (TOHOST_ADDR),
      .HARTID       (HARTID),
      .ITLB_ENTRIES (ITLB_ENTRIES),
      .DTLB_ENTRIES (DTLB_ENTRIES),
      .FPU          (FPU),
      .FPU_MUL_DIGIT_W (FPU_MUL_DIGIT_W)
    ) u_core (
      .clk              (clk),
      .rst_n            (rst_n),
      .imem_addr        (imem_addr),
      .imem_req         (imem_req),
      .imem_rdata       (imem_rdata),
      .imem_err         (imem_err),
      .dmem_req         (dmem_req),
      .dmem_we          (dmem_we),
      .dmem_addr        (dmem_addr),
      .dmem_size        (dmem_size),
      .dmem_wdata       (dmem_wdata),
      .dmem_rdata       (dmem_rdata),
      .dmem_err         (dmem_err),
      .stall            (stall),
      .fencei           (fencei),
      .mtime            (mtime),
      .irq_msip         (irq_msip),
      .irq_mtip         (irq_mtip),
      .irq_meip         (irq_meip),
      .irq_seip         (irq_seip),
      .irq_timer        (irq_timer),
      .irq_ext          (irq_ext),
      .dbg_retire_valid (dbg_retire_valid),
      .dbg_retire_pc    (dbg_retire_pc),
      .dbg_wb_valid     (dbg_wb_valid),
      .dbg_wb_rd        (dbg_wb_rd),
      .dbg_wb_data      (dbg_wb_data),
      .dbg_mlstat_sat   (dbg_mlstat_sat),
      .dbg_irq          (dbg_irq),
      .dbg_priv         (dbg_priv),
      .dbg_wb_fp        (dbg_wb_fp),
      .dbg_fflags       (dbg_fflags)
    );
  end

endmodule : vortex_core
`endif
