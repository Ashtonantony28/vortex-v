// vortex_core_priv.sv — the PRIV=1 build of vortex_core: an in-order RV64IMAC
// (+ Xmlacc) hart with M/S/U modes, Sv39 virtual memory and the M2 memory stall
// contract, able to run a standard RISC-V OS (ADR 0018, docs/M2-INTERFACE.md).
//
// Instantiated by vortex_core when PRIV != 0; vortex_core with PRIV = 0 is the M1
// core, unchanged.
//
// Microarchitecture. Like the M1 core, one instruction is fetched, decoded and
// executed in a cycle from combinational memory. Some instructions take more
// cycles, each a separate memory request, with no architectural change until
// the last:
//   * a 32-bit instruction at pc[1] = 1 (it straddles a word): cycle 1 keeps the
//     upper half of the word at pc, cycle 2 fetches the word at pc + 2, which is
//     translated on its own, so a page-straddling instruction translates both pages;
//   * an ITLB or DTLB miss, or a store to a page whose TLB entry has D = 0: the
//     hardware page-table walker reads one PTE per cycle over the data port, then
//     writes A (and D) back if they need setting, fills the TLB and the
//     instruction starts again;
//   * AMOs: a read cycle, then a write cycle (uninterruptible read-modify-write);
//   * RV64M ops: the multi-cycle divider, as in M1.
// Interrupts are taken only between instructions (never once an instruction has
// made a request that did not end it), so page-table A/D updates are never
// speculative and a completed device read is never discarded.
//
// Stall contract (M2): while `stall` is high nothing changes (mcycle still counts)
// and the request outputs hold; see docs/M2-INTERFACE.md for the full contract.
//
// F and D (FPU = 1, ADR 0019): a 32 x 64 FP register file, fcsr and mstatus.FS in
// the CSR file, FLW/FLD/FSW/FSD (and C.FLD/C.FSD/C.FLDSP/C.FSDSP) through the same
// data path as the integer loads and stores, and every other F/D instruction in
// the sequential vortex_fpu: issued in its first cycle, the core waits (like the
// divider, no interrupt once issued) until the unit presents the result, then
// writes x[rd] or f[rd], accrues the flags and retires. With FPU = 0, or with
// mstatus.FS = Off, every F/D encoding is an illegal instruction.
`ifndef VORTEX_CORE_PRIV_SV
`define VORTEX_CORE_PRIV_SV
module vortex_core_priv
  import vortex_pkg::*;
#(
  parameter int unsigned      XLEN         = 64,
  parameter logic [XLEN-1:0]  RESET_PC     = 64'h8000_0000,
  parameter logic [XLEN-1:0]  TOHOST_ADDR  = 64'h8000_1000,
  parameter int unsigned      HARTID       = 0,
  parameter int unsigned      ITLB_ENTRIES = 4,
  parameter int unsigned      DTLB_ENTRIES = 8,
  parameter bit               FPU          = 1'b0,   // F and D (ADR 0019)
  parameter int unsigned      FPU_MUL_DIGIT_W = 4    // vortex_fpu multiplier bits per cycle
) (
  input  logic              clk,
  input  logic              rst_n,

  output logic [XLEN-1:0]   imem_addr,
  output logic              imem_req,
  input  logic [31:0]       imem_rdata,
  input  logic              imem_err,

  output logic              dmem_req,
  output logic              dmem_we,
  output logic [XLEN-1:0]   dmem_addr,
  output logic [1:0]        dmem_size,
  output logic [XLEN-1:0]   dmem_wdata,
  input  logic [XLEN-1:0]   dmem_rdata,
  input  logic              dmem_err,

  input  logic              stall,
  output logic              fencei,

  input  logic [63:0]       mtime,
  input  logic              irq_msip,
  input  logic              irq_mtip,
  input  logic              irq_meip,
  input  logic              irq_seip,
  input  logic              irq_timer,
  input  logic              irq_ext,

  output logic              dbg_retire_valid,
  output logic [XLEN-1:0]   dbg_retire_pc,
  output logic              dbg_wb_valid,
  output logic [4:0]        dbg_wb_rd,
  output logic [XLEN-1:0]   dbg_wb_data,
  output logic              dbg_mlstat_sat,
  output logic              dbg_irq,
  output logic [1:0]        dbg_priv,
  output logic              dbg_wb_fp,       // the reported write-back went to f[dbg_wb_rd]
  output logic [FFLAGS_BITS-1:0] dbg_fflags  // fcsr.fflags
);
  localparam logic [6:0] OPC_LOAD_FP  = 7'b0000111;
  localparam logic [6:0] OPC_STORE_FP = 7'b0100111;
  localparam logic [6:0] OPC_FMADD    = 7'b1000011;
  localparam logic [6:0] OPC_FMSUB    = 7'b1000111;
  localparam logic [6:0] OPC_FNMSUB   = 7'b1001011;
  localparam logic [6:0] OPC_FNMADD   = 7'b1001111;
  localparam logic [6:0] OPC_OP_FP    = 7'b1010011;
  localparam int unsigned VA_BITS     = 39;      // Sv39
  localparam int unsigned PG_BITS     = 12;
  localparam int unsigned LVLW        = 9;
  localparam int unsigned PTE_BYTES_LOG = 3;
  localparam int unsigned PTE_RSV_LO  = 54;      // PTE bits 63:54 must be zero
  localparam int unsigned PTE_PPN_LO  = 10;

  // ---------------------------------------------------------------------------
  // Architectural and sequencing state
  // ---------------------------------------------------------------------------
  logic [XLEN-1:0] pc;
  logic            halted, running;
  logic            fphase;           // second fetch cycle of a straddling instruction
  logic [15:0]     fhalf;            // its lower half
  logic            inst_busy;        // the instruction at pc has made progress
  logic            stalled_q;        // the previous cycle was stalled
  logic            wfi_sleep;
  logic            amo_phase;        // AMO write cycle
  logic [XLEN-1:0] amo_old;
  logic            resv_valid;
  logic [XLEN-1:0] resv_addr;
  logic            md_res_valid;
  logic [XLEN-1:0] md_res_q;
  // Page-table walker
  logic            walk_busy, walk_ad;
  logic [1:0]      walk_lvl, walk_acc;
  logic [XLEN-1:0] walk_va, walk_addr, walk_pte;

  assign running = !halted;
  logic en;                          // state may change this cycle
  assign en = !stall;

  // ---------------------------------------------------------------------------
  // CSR file (privilege, traps, interrupts)
  // ---------------------------------------------------------------------------
  logic [1:0]      priv, st_mpp;
  logic            satp_sv39, st_mprv, st_sum, st_mxr, st_tvm, st_tw, st_tsr;
  logic [PPNW-1:0] satp_ppn;
  logic            irq_pending, irq_wake;
  logic [5:0]      irq_code;
  assign dbg_priv = priv;

  // ---------------------------------------------------------------------------
  // Fetch and ITLB
  // ---------------------------------------------------------------------------
  logic [XLEN-1:0] fetch_va, fetch_pa;
  logic            itr_on, i_va_ok, i_hit, i_r, i_w, i_x, i_u, i_d;
  logic [PPNW-1:0] i_ppn;
  logic            fetch_pf, fetch_miss;
  assign fetch_va = fphase ? (pc + XLEN'(2)) : pc;
  assign itr_on   = satp_sv39 && (priv != PRV_M);
  assign i_va_ok  = (fetch_va[XLEN-1:VA_BITS-1] == {(XLEN-VA_BITS+1){fetch_va[VA_BITS-1]}});
  assign fetch_pf   = itr_on && (!i_va_ok
                    || (i_hit && !(i_x && ((priv == PRV_U) ? i_u : !i_u))));
  assign fetch_miss = itr_on && i_va_ok && !i_hit;
  assign fetch_pa   = itr_on ? XLEN'({i_ppn, fetch_va[PG_BITS-1:0]}) : fetch_va;
  assign imem_addr  = {fetch_pa[XLEN-1:2], 2'b00};

  logic walk_fill, tlb_flush, walk_is_fetch;
  // (Computed here, not in the port lists below: Icarus makes an implicit net of a
  // package constant whose first use is inside a port connection.)
  assign walk_is_fetch = (walk_acc == ACC_FETCH);
  logic [VPNW-1:0] walk_vpn;
  logic [PPNW-1:0] walk_ppn;
  logic [XLEN-1:0] fill_pte;          // the leaf as it now is in memory
  assign walk_vpn = walk_va[VA_BITS-1:PG_BITS];
  assign walk_ppn = fill_pte[PTE_PPN_LO +: PPNW];

  /* verilator lint_off UNUSEDSIGNAL */   // a fetch never needs W or D
  logic i_w_unused, i_d_unused;
  assign i_w_unused = i_w;
  assign i_d_unused = i_d;
  /* verilator lint_on UNUSEDSIGNAL */

  vortex_tlb #(.ENTRIES(ITLB_ENTRIES)) u_itlb (
    .clk        (clk),
    .rst_n      (rst_n),
    .vpn        (fetch_va[VA_BITS-1:PG_BITS]),
    .hit        (i_hit),
    .ppn        (i_ppn),
    .r          (i_r),
    .w          (i_w),
    .x          (i_x),
    .u          (i_u),
    .d          (i_d),
    .fill       (walk_fill && walk_is_fetch),
    .fill_vpn   (walk_vpn),
    .fill_lvl   (walk_lvl),
    .fill_ppn   (walk_ppn),
    .fill_flags (fill_pte[7:0]),
    .flush      (tlb_flush)
  );

  // Instruction assembly: a compressed instruction is the halfword at pc; a
  // 32-bit one at pc[1] = 1 needs the next word (fphase).
  logic [15:0] half0;
  logic        is_c, straddle;
  logic [31:0] inst_raw, inst, c_inst;
  logic        c_illegal;
  assign half0    = pc[1] ? imem_rdata[31:16] : imem_rdata[15:0];
  assign is_c     = !fphase && (half0[1:0] != 2'b11);
  assign straddle = !fphase && pc[1] && !is_c;
  assign inst_raw = fphase ? {imem_rdata[15:0], fhalf} : imem_rdata;

  vortex_rvc_expand #(.FP_EN(FPU)) u_rvc (
    .c       (half0),
    .inst    (c_inst),
    .illegal (c_illegal)
  );
  assign inst = is_c ? c_inst : inst_raw;

  // ---------------------------------------------------------------------------
  // Decode
  // ---------------------------------------------------------------------------
  logic [4:0]       rs1_addr, rs2_addr, rs3_addr, rd_addr;
  logic [XLEN-1:0]  imm;
  alu_op_e          alu_op;
  logic             alu_a_pc, alu_b_imm;
  wb_src_e          wb_src;
  logic             base_reg_we;
  logic             is_load, is_store;
  logic [1:0]       ls_size;
  logic             load_unsigned;
  logic             is_branch;
  logic [2:0]       branch_f3;
  logic             is_jal, is_jalr;
  logic             is_muldiv;
  md_op_e           md_op;
  logic             md_word;
  logic             is_xmlacc;
  xmlacc_op_e       xm_op;
  logic             base_illegal;
  /* verilator lint_off UNUSEDSIGNAL */   // SYSTEM is decoded below; no renaming here
  logic             base_is_sys;
  sys_op_e          base_sys_op;
  logic             use_rs1, use_rs2, use_rs3;
  /* verilator lint_on UNUSEDSIGNAL */

  vortex_decoder #(.XLEN(XLEN)) u_decoder (
    .inst          (inst),
    .rs1_addr      (rs1_addr),
    .rs2_addr      (rs2_addr),
    .rs3_addr      (rs3_addr),
    .rd_addr       (rd_addr),
    .use_rs1       (use_rs1),
    .use_rs2       (use_rs2),
    .use_rs3       (use_rs3),
    .imm           (imm),
    .alu_op        (alu_op),
    .alu_a_pc      (alu_a_pc),
    .alu_b_imm     (alu_b_imm),
    .wb_src        (wb_src),
    .reg_we        (base_reg_we),
    .is_load       (is_load),
    .is_store      (is_store),
    .mem_size      (ls_size),
    .load_unsigned (load_unsigned),
    .is_branch     (is_branch),
    .branch_f3     (branch_f3),
    .is_jal        (is_jal),
    .is_jalr       (is_jalr),
    .is_muldiv     (is_muldiv),
    .md_op         (md_op),
    .md_word       (md_word),
    .is_xmlacc     (is_xmlacc),
    .xm_op         (xm_op),
    .is_sys        (base_is_sys),
    .sys_op        (base_sys_op),
    .illegal       (base_illegal)
  );

  // SYSTEM, AMO and FENCE.I are decoded here (the shared decoder knows M mode only).
  logic [6:0] opc;
  logic [2:0] f3;
  logic [4:0] amo_f5;
  assign opc    = inst[6:0];
  assign f3     = inst[14:12];
  assign amo_f5 = inst[31:27];

  logic is_system, is_amo_opc, is_fencei, fp_op;
  logic is_ecall, is_ebreak, is_mret, is_sret, is_wfi, is_sfence, is_csr;
  logic is_lr, is_sc, is_amo_rmw, amo_ok;
  assign is_system  = (opc == OPC_SYSTEM);
  assign is_amo_opc = (opc == OPC_AMO);
  assign is_fencei  = (opc == OPC_MISC_MEM) && (f3 == F3_FENCEI);
  // F/D major opcodes: decoded by vortex_fpu_decode below when FPU = 1.
  assign fp_op      = (opc == OPC_LOAD_FP) || (opc == OPC_STORE_FP) || (opc == OPC_OP_FP)
                   || (opc == OPC_FMADD) || (opc == OPC_FMSUB) || (opc == OPC_FNMSUB)
                   || (opc == OPC_FNMADD);
  assign is_ecall   = (inst == INST_ECALL);
  assign is_ebreak  = (inst == INST_EBREAK);
  assign is_mret    = (inst == INST_MRET);
  assign is_sret    = (inst == INST_SRET);
  assign is_wfi     = (inst == INST_WFI);
  assign is_sfence  = is_system && (inst[31:25] == F7_SFENCE_VMA) && (inst[14:7] == 8'd0);
  assign is_csr     = is_system && (f3[1:0] != 2'b00);
  assign is_lr      = is_amo_opc && (amo_f5 == AMO_LR);
  assign is_sc      = is_amo_opc && (amo_f5 == AMO_SC);
  assign is_amo_rmw = is_amo_opc && !is_lr && !is_sc;
  always_comb begin
    unique case (amo_f5)
      AMO_LR                                      : amo_ok = (inst[24:20] == 5'd0);
      AMO_SC, AMO_SWAP, AMO_ADD, AMO_XOR, AMO_AND,
      AMO_OR, AMO_MIN, AMO_MAX, AMO_MINU, AMO_MAXU : amo_ok = 1'b1;
      default                                     : amo_ok = 1'b0;
    endcase
  end

  logic csr_illegal, sys_illegal, illegal;
  always_comb begin
    sys_illegal = 1'b0;
    if (is_system) begin
      if (f3 == F3_PRIV) begin
        sys_illegal = !(is_ecall || is_ebreak
          || (is_mret   && (priv == PRV_M))
          || (is_sret   && ((priv == PRV_M) || ((priv == PRV_S) && !st_tsr)))
          || (is_wfi    && ((priv == PRV_M) || ((priv == PRV_S) && !st_tw)))
          || (is_sfence && ((priv == PRV_M) || ((priv == PRV_S) && !st_tvm))));
      end else if (f3[1:0] == 2'b00) begin
        sys_illegal = 1'b1;                       // funct3 = 100
      end else begin
        sys_illegal = csr_illegal;
      end
    end else if (is_amo_opc) begin
      sys_illegal = !(((f3 == F3_LW) || (f3 == F3_LD)) && amo_ok);
    end
  end
  // ---------------------------------------------------------------------------
  // F/D decode (ADR 0019)
  // ---------------------------------------------------------------------------
  logic                    fp_valid, fp_dec_load, fp_dec_store, fp_rd_int, fp_rs1_int, fp_fmt;
  vortex_fpu_pkg::fpu_op_t fp_fop;
  logic                    fp_rm_ill, fs_off, fp_illegal, fp_ld, fp_st, fp_ar;
  logic [FRM_BITS-1:0]     frm;
  logic [XLEN-1:0]         frs1, frs2, frs3, fpu_a, fpu_result, fp_imm;
  logic [FFLAGS_BITS-1:0]  fpu_flags;
  logic                    fpu_in_valid, fpu_in_ready, fpu_out_valid, fpu_out_ready;
  logic                    f_we;
  logic [XLEN-1:0]         f_wdata;
  logic                    fp_busy;          // the FPU is working on the instruction at pc

  assign fp_illegal = !fp_valid || fs_off || (!fp_dec_load && !fp_dec_store && fp_rm_ill);
  assign illegal = (is_c && c_illegal)
                || ((is_system || is_amo_opc) ? sys_illegal
                    : fp_op ? fp_illegal : base_illegal);
  assign fp_ld  = fp_op && !illegal && fp_dec_load;
  assign fp_st  = fp_op && !illegal && fp_dec_store;
  assign fp_ar  = fp_op && !illegal && !fp_dec_load && !fp_dec_store;
  assign fp_imm = fp_dec_store ? {{(XLEN-12){inst[31]}}, inst[31:25], inst[11:7]}
                               : {{(XLEN-12){inst[31]}}, inst[31:20]};

  // ---------------------------------------------------------------------------
  // Register file
  // ---------------------------------------------------------------------------
  logic [XLEN-1:0] rs1_data, rs2_data, rs3_data, wb_data;
  logic            rf_we;
  vortex_regfile #(.XLEN(XLEN), .NREGS(32)) u_regfile (
    .clk      (clk),
    .rst_n    (rst_n),
    .rs1_addr (rs1_addr),
    .rs1_data (rs1_data),
    .rs2_addr (rs2_addr),
    .rs2_data (rs2_data),
    .rs3_addr (rs3_addr),
    .rs3_data (rs3_data),
    .we       (rf_we),
    .rd_addr  (rd_addr),
    .rd_data  (wb_data)
  );

  // ---------------------------------------------------------------------------
  // Execute: ALU, branch, Xmlacc, mul/div
  // ---------------------------------------------------------------------------
  logic [XLEN-1:0] alu_a, alu_b, alu_y, xm_result, md_result;
  logic            xm_sat, branch_taken, md_start, md_busy, md_done;
  assign alu_a = alu_a_pc  ? pc  : rs1_data;
  assign alu_b = alu_b_imm ? imm : rs2_data;
  vortex_alu #(.XLEN(XLEN)) u_alu (.op(alu_op), .a(alu_a), .b(alu_b), .y(alu_y));
  vortex_xmlacc #(.XLEN(XLEN)) u_xmlacc (
    .op(xm_op), .rs1(rs1_data), .rs2(rs2_data), .rs3(rs3_data), .result(xm_result), .sat(xm_sat));
  vortex_branch_cmp #(.XLEN(XLEN)) u_branch_cmp (
    .f3(branch_f3), .a(rs1_data), .b(rs2_data), .taken(branch_taken));
  vortex_muldiv #(.XLEN(XLEN)) u_muldiv (
    .clk(clk), .rst_n(rst_n), .start(md_start), .op(md_op), .is_word(md_word),
    .a(rs1_data), .b(rs2_data), .busy(md_busy), .done(md_done), .result(md_result));

  logic [XLEN-1:0] pc_next_seq, br_target, jalr_target;
  assign pc_next_seq = pc + (is_c ? XLEN'(2) : XLEN'(4));
  assign br_target   = pc + imm;
  assign jalr_target = (rs1_data + imm) & ~XLEN'(1);

  // ---------------------------------------------------------------------------
  // Data access: address, translation (DTLB), permissions
  // ---------------------------------------------------------------------------
  logic            is_amo, mem_op, mem_wr, mem_mis;
  logic [1:0]      mem_size, dpriv;
  logic [XLEN-1:0] mem_va, d_pa;
  assign is_amo   = is_amo_opc && !illegal;
  assign mem_op   = is_load || is_store || is_amo || fp_ld || fp_st;  // all clear if illegal
  assign mem_wr   = is_store || is_sc || is_amo_rmw || fp_st;  // store permission and causes
  assign mem_size = (is_amo || fp_ld || fp_st) ? (f3[0] ? SZ_DOUBLE : SZ_WORD) : ls_size;
  assign mem_va   = is_amo ? rs1_data : (fp_ld || fp_st) ? (rs1_data + fp_imm) : alu_y;
  assign mem_mis  = mem_op && ((mem_va[2:0] & ((3'd1 << mem_size) - 3'd1)) != 3'd0);
  assign dpriv    = (st_mprv && (priv == PRV_M)) ? st_mpp : priv;

  logic            dtr_on, d_va_ok, d_hit, d_r, d_w, d_x, d_u, d_d, d_uok, d_pok;
  logic [PPNW-1:0] d_ppn;
  logic            d_pf, d_miss;
  assign dtr_on  = satp_sv39 && (dpriv != PRV_M);
  assign d_va_ok = (mem_va[XLEN-1:VA_BITS-1] == {(XLEN-VA_BITS+1){mem_va[VA_BITS-1]}});
  assign d_uok   = (dpriv == PRV_U) ? d_u : (!d_u || st_sum);
  assign d_pok   = d_uok && (mem_wr ? d_w : (d_r || (st_mxr && d_x)));
  assign d_pf    = dtr_on && (!d_va_ok || (d_hit && !d_pok));
  assign d_miss  = dtr_on && d_va_ok && (!d_hit || (d_pok && mem_wr && !d_d));
  assign d_pa    = dtr_on ? XLEN'({d_ppn, mem_va[PG_BITS-1:0]}) : mem_va;

  vortex_tlb #(.ENTRIES(DTLB_ENTRIES)) u_dtlb (
    .clk        (clk),
    .rst_n      (rst_n),
    .vpn        (mem_va[VA_BITS-1:PG_BITS]),
    .hit        (d_hit),
    .ppn        (d_ppn),
    .r          (d_r),
    .w          (d_w),
    .x          (d_x),
    .u          (d_u),
    .d          (d_d),
    .fill       (walk_fill && !walk_is_fetch),
    .fill_vpn   (walk_vpn),
    .fill_lvl   (walk_lvl),
    .fill_ppn   (walk_ppn),
    .fill_flags (fill_pte[7:0]),
    .flush      (tlb_flush)
  );

  // ---------------------------------------------------------------------------
  // What happens this cycle
  // ---------------------------------------------------------------------------
  // take_irq depends only on registers and the interrupt pins, never on `stall`
  // or the memory's answers, so the request outputs do not either.
  logic take_irq;
  assign take_irq = running && irq_pending && !inst_busy && !stalled_q && !walk_busy;

  logic active;        // the instruction at pc is being worked on this cycle
  assign active   = running && !take_irq && !walk_busy && !wfi_sleep;
  assign imem_req = active && !fetch_miss && !fetch_pf;

  logic f_ok, x_ok;    // the fetch delivered an instruction; it may execute
  assign f_ok = imem_req && !imem_err && !straddle;

  logic exc_sync, sc_ok, d_req_ok;
  logic [5:0]      exc_code;
  logic [XLEN-1:0] exc_tval;
  assign sc_ok = resv_valid && (resv_addr == d_pa);

  // Exceptions of the instruction, in the priority of privileged spec table 3.7
  // (misaligned before translation; no misaligned jumps exist with C).
  always_comb begin
    exc_sync = 1'b0;
    exc_code = EXC_ILLEGAL;
    exc_tval = '0;
    if (active && fetch_pf) begin
      exc_sync = 1'b1; exc_code = EXC_FETCH_PAGE; exc_tval = fetch_va;
    end else if (imem_req && imem_err) begin
      exc_sync = 1'b1; exc_code = EXC_FETCH_ACCESS; exc_tval = fetch_va;
    end else if (f_ok) begin
      if (illegal) begin
        exc_sync = 1'b1; exc_code = EXC_ILLEGAL;
        exc_tval = is_c ? XLEN'(half0) : XLEN'(inst_raw);
      end else if (is_system && is_ecall) begin
        exc_sync = 1'b1; exc_code = EXC_ECALL_U + 6'(priv);
      end else if (is_system && is_ebreak) begin
        exc_sync = 1'b1; exc_code = EXC_BREAKPOINT; exc_tval = pc;
      end else if (mem_mis) begin
        exc_sync = 1'b1; exc_code = mem_wr ? EXC_STORE_MISALIGNED : EXC_LOAD_MISALIGNED;
        exc_tval = mem_va;
      end else if (mem_op && d_pf) begin
        exc_sync = 1'b1; exc_code = mem_wr ? EXC_STORE_PAGE : EXC_LOAD_PAGE;
        exc_tval = mem_va;
      end else if (dmem_req && dmem_err) begin
        exc_sync = 1'b1; exc_code = mem_wr ? EXC_STORE_ACCESS : EXC_LOAD_ACCESS;
        exc_tval = mem_va;
      end
    end
  end

  // The instruction may use the data port this cycle (no exception before it).
  assign d_req_ok = f_ok && !illegal && !mem_mis && !(mem_op && (d_pf || d_miss));
  assign x_ok     = f_ok && !exc_sync && !(mem_op && d_miss);

  // ---------------------------------------------------------------------------
  // Page-table walker
  // ---------------------------------------------------------------------------
  logic            walk_start;
  logic [1:0]      walk_start_acc;
  logic [XLEN-1:0] walk_start_va;
  assign walk_start     = (active && fetch_miss) || (f_ok && !illegal && !mem_mis
                                                      && mem_op && d_miss);
  assign walk_start_acc = (active && fetch_miss) ? ACC_FETCH : (mem_wr ? ACC_STORE : ACC_LOAD);
  assign walk_start_va  = (active && fetch_miss) ? fetch_va : mem_va;

  // PTE evaluation (the walker's read cycle).
  logic [XLEN-1:0] pte;
  logic            pte_leaf, pte_bad, pte_misaligned, pte_perm, pte_need_ad, pte_u;
  logic [1:0]      w_priv;
  assign pte      = dmem_rdata;
  assign pte_leaf = pte[PTE_R] || pte[PTE_X];
  assign pte_u    = pte[PTE_U];
  assign w_priv   = (walk_acc == ACC_FETCH) ? priv : dpriv;
  assign pte_bad  = !pte[PTE_V] || (!pte[PTE_R] && pte[PTE_W])
                 || (pte[XLEN-1:PTE_RSV_LO] != '0)
                 || (!pte_leaf && ((walk_lvl == 2'd0)
                                   || pte[PTE_A] || pte[PTE_D] || pte[PTE_U]));
  assign pte_misaligned = ((walk_lvl >= 2'd1) && (pte[PTE_PPN_LO +: LVLW] != '0))
                       || ((walk_lvl >= 2'd2) && (pte[PTE_PPN_LO + LVLW +: LVLW] != '0));
  always_comb begin
    unique case (walk_acc)
      ACC_FETCH: pte_perm = pte[PTE_X] && ((w_priv == PRV_U) ? pte_u : !pte_u);
      ACC_LOAD : pte_perm = (pte[PTE_R] || (st_mxr && pte[PTE_X]))
                         && ((w_priv == PRV_U) ? pte_u : (!pte_u || st_sum));
      default  : pte_perm = pte[PTE_W]
                         && ((w_priv == PRV_U) ? pte_u : (!pte_u || st_sum));
    endcase
  end
  assign pte_need_ad = !pte[PTE_A] || ((walk_acc == ACC_STORE) && !pte[PTE_D]);

  // VPN field indexing the next-level table
  logic [LVLW-1:0] vpn_next;
  assign vpn_next = (walk_lvl == 2'd2) ? walk_va[PG_BITS + LVLW +: LVLW]
                                       : walk_va[PG_BITS +: LVLW];

  logic walk_fault, walk_pf, walk_err;
  assign walk_err   = walk_busy && dmem_err;
  assign walk_pf    = walk_busy && !walk_ad && !dmem_err
                   && (pte_bad || (pte_leaf && (pte_misaligned || !pte_perm)));
  assign walk_fault = walk_err || walk_pf;

  logic [XLEN-1:0] walk_ad_pte;
  assign walk_ad_pte = walk_pte | (XLEN'(1) << PTE_A)
                     | (XLEN'(walk_acc == ACC_STORE) << PTE_D);

  // ---------------------------------------------------------------------------
  // AMO arithmetic
  // ---------------------------------------------------------------------------
  logic [XLEN-1:0] amo_a, amo_b, amo_res;
  logic            amo_w;
  assign amo_w = !f3[0];
  assign amo_a = amo_w ? {{32{amo_old[31]}}, amo_old[31:0]} : amo_old;
  assign amo_b = amo_w ? {{32{rs2_data[31]}}, rs2_data[31:0]} : rs2_data;
  always_comb begin
    unique case (amo_f5)
      AMO_SWAP: amo_res = amo_b;
      AMO_ADD : amo_res = amo_a + amo_b;
      AMO_XOR : amo_res = amo_a ^ amo_b;
      AMO_AND : amo_res = amo_a & amo_b;
      AMO_OR  : amo_res = amo_a | amo_b;
      AMO_MIN : amo_res = ($signed(amo_a) < $signed(amo_b)) ? amo_a : amo_b;
      AMO_MAX : amo_res = ($signed(amo_a) > $signed(amo_b)) ? amo_a : amo_b;
      AMO_MINU: amo_res = (amo_a < amo_b) ? amo_a : amo_b;
      default : amo_res = (amo_a > amo_b) ? amo_a : amo_b;   // AMO_MAXU
    endcase
  end

  // ---------------------------------------------------------------------------
  // Data port
  // ---------------------------------------------------------------------------
  always_comb begin
    if (walk_busy) begin
      dmem_req   = 1'b1;
      dmem_we    = walk_ad;
      dmem_addr  = walk_addr;
      dmem_size  = SZ_DOUBLE;
      dmem_wdata = walk_ad_pte;
    end else begin
      dmem_req   = d_req_ok && (is_load || is_store || is_lr || (is_sc && sc_ok) || is_amo_rmw
                                || fp_ld || fp_st);
      dmem_we    = is_store || is_sc || (is_amo_rmw && amo_phase) || fp_st;
      dmem_addr  = d_pa;
      dmem_size  = mem_size;
      dmem_wdata = is_amo_rmw ? amo_res : fp_st ? frs2 : rs2_data;   // FSW: the low word
    end
  end

  logic [XLEN-1:0] load_ext;
  vortex_load_ext #(.XLEN(XLEN)) u_load_ext (
    .size(ls_size), .is_unsigned(load_unsigned), .raw(dmem_rdata), .data(load_ext));

  // ---------------------------------------------------------------------------
  // Multi-cycle steps, retire, redirect
  // ---------------------------------------------------------------------------
  logic md_ready, amo_read, retire, trap, trap_irq;
  assign md_ready = md_done || md_res_valid;
  assign md_start = en && x_ok && is_muldiv && !md_busy && !md_ready;
  assign amo_read = x_ok && is_amo_rmw && !amo_phase;
  assign retire   = x_ok && !(is_muldiv && !md_ready) && !amo_read && !(fp_ar && !fpu_out_valid);

  // F/D execute (ADR 0019): issue once, wait for the result, take it at retire.
  assign fpu_in_valid  = en && x_ok && fp_ar && !fp_busy;
  assign fpu_out_ready = en && retire && fp_ar;
  assign fpu_a   = fp_rs1_int ? rs1_data : frs1;
  assign f_we    = en && retire && (fp_ld || (fp_ar && !fp_rd_int));
  assign f_wdata = fp_ld ? (f3[0] ? dmem_rdata : {{(XLEN-32){1'b1}}, dmem_rdata[31:0]})  // FLW boxes
                         : fpu_result;
  logic [FFLAGS_BITS-1:0] fp_flags_set;
  assign fp_flags_set = (en && retire && fp_ar) ? fpu_flags : '0;

  if (FPU) begin : g_fpu
    vortex_fpu_decode u_fpdec (
      .inst     (inst),
      .valid    (fp_valid),
      .is_load  (fp_dec_load),
      .is_store (fp_dec_store),
      .op       (fp_fop),
      .fmt      (fp_fmt),
      .rd_int   (fp_rd_int),
      .rs1_int  (fp_rs1_int)
    );
    vortex_fpregfile #(.FLEN(XLEN), .NREGS(32)) u_fpregfile (
      .clk      (clk),
      .rst_n    (rst_n),
      .rs1_addr (rs1_addr),
      .rs1_data (frs1),
      .rs2_addr (rs2_addr),
      .rs2_data (frs2),
      .rs3_addr (rs3_addr),
      .rs3_data (frs3),
      .we       (f_we),
      .rd_addr  (rd_addr),
      .rd_data  (f_wdata)
    );
    vortex_fpu #(.MUL_DIGIT_W(FPU_MUL_DIGIT_W)) u_fpu (
      .clk           (clk),
      .rst_n         (rst_n),
      .in_valid      (fpu_in_valid),
      .in_ready      (fpu_in_ready),
      .in_op         (fp_fop),
      .in_fmt        (fp_fmt),
      .in_rm         (f3),
      .frm           (frm),
      .in_a          (fpu_a),
      .in_b          (frs2),
      .in_c          (frs3),
      .in_rm_illegal (fp_rm_ill),
      .out_valid     (fpu_out_valid),
      .out_ready     (fpu_out_ready),
      .out_result    (fpu_result),
      .out_fflags    (fpu_flags)
    );
  end else begin : g_nofpu
    assign fp_valid      = 1'b0;
    assign fp_dec_load   = 1'b0;
    assign fp_dec_store  = 1'b0;
    assign fp_rd_int     = 1'b0;
    assign fp_rs1_int    = 1'b0;
    assign fp_fmt        = 1'b0;
    assign fp_fop        = '0;
    assign fp_rm_ill     = 1'b0;
    assign frs1          = '0;
    assign frs2          = '0;
    assign frs3          = '0;
    assign fpu_in_ready  = 1'b0;
    assign fpu_out_valid = 1'b0;
    assign fpu_result    = '0;
    assign fpu_flags     = '0;
    /* verilator lint_off UNUSEDSIGNAL */   // the FPU's inputs have no reader
    logic unused_fpu;
    assign unused_fpu = ^{fpu_in_valid, fpu_out_ready, fpu_a, fp_fop, fp_fmt, frm, f_we,
                          f_wdata, fp_busy, fpu_in_ready, fp_rm_ill, frs1, frs3};
    /* verilator lint_on UNUSEDSIGNAL */
  end
  assign trap_irq = take_irq;
  assign trap     = take_irq || exc_sync || walk_fault;

  logic [5:0]      trap_code;
  logic [XLEN-1:0] trap_tval, trap_target, mepc, sepc;
  always_comb begin
    if (take_irq) begin
      trap_code = irq_code;
      trap_tval = '0;
    end else if (walk_fault) begin
      unique case (walk_acc)
        ACC_FETCH: trap_code = walk_err ? EXC_FETCH_ACCESS : EXC_FETCH_PAGE;
        ACC_LOAD : trap_code = walk_err ? EXC_LOAD_ACCESS  : EXC_LOAD_PAGE;
        default  : trap_code = walk_err ? EXC_STORE_ACCESS : EXC_STORE_PAGE;
      endcase
      trap_tval = walk_va;
    end else begin
      trap_code = exc_code;
      trap_tval = exc_tval;
    end
  end

  // CSR access
  logic [XLEN-1:0] csr_src, csr_rdata;
  logic            csr_wr, csr_exec, csr_no_count, csr_flush, sat_set;
  assign csr_src  = f3[2] ? XLEN'(inst[19:15]) : rs1_data;
  assign csr_wr   = (f3[1:0] == CSR_OP_RW) || (inst[19:15] != 5'd0);
  assign csr_exec = en && retire && is_csr;
  assign sat_set  = en && retire && is_xmlacc && (xm_op == XM_RQS) && xm_sat;

  vortex_csr_priv #(.XLEN(XLEN), .HARTID(HARTID), .FPU(FPU)) u_csr (
    .clk          (clk),
    .rst_n        (rst_n),
    .en           (en),
    .csr_addr     (inst[31:20]),
    .csr_op       (f3[1:0]),
    .csr_src      (csr_src),
    .csr_wr       (csr_wr),
    .csr_illegal  (csr_illegal),
    .csr_rdata    (csr_rdata),
    .csr_exec     (csr_exec),
    .csr_no_count (csr_no_count),
    .csr_flush    (csr_flush),
    .mret         (retire && is_system && is_mret),
    .sret         (retire && is_system && is_sret),
    .mepc_o       (mepc),
    .sepc_o       (sepc),
    .trap         (trap),
    .trap_irq     (trap_irq),
    .trap_code    (trap_code),
    .trap_tval    (trap_tval),
    .trap_epc     (pc),
    .trap_target  (trap_target),
    .irq_msip     (irq_msip),
    .irq_mtip     (irq_mtip || irq_timer),
    .irq_meip     (irq_meip || irq_ext),
    .irq_seip     (irq_seip),
    .mtime        (mtime),
    .irq_pending  (irq_pending),
    .irq_code     (irq_code),
    .irq_wake     (irq_wake),
    .fp_flags     (fp_flags_set),
    .fp_dirty     (f_we),
    .fs_off       (fs_off),
    .frm          (frm),
    .fflags       (dbg_fflags),
    .retire       (retire && !csr_no_count),
    .sat_set      (sat_set),
    .mlstat_sat   (dbg_mlstat_sat),
    .priv         (priv),
    .satp_sv39    (satp_sv39),
    .satp_ppn     (satp_ppn),
    .st_mprv      (st_mprv),
    .st_mpp       (st_mpp),
    .st_sum       (st_sum),
    .st_mxr       (st_mxr),
    .st_tvm       (st_tvm),
    .st_tw        (st_tw),
    .st_tsr       (st_tsr)
  );

  assign tlb_flush = en && ((retire && is_sfence) || csr_flush);

  // Writeback
  logic reg_we;
  assign reg_we = is_csr || is_amo || base_reg_we || (fp_ar && fp_rd_int);
  always_comb begin
    unique case (wb_src)
      WB_ALU   : wb_data = alu_y;
      WB_MEM   : wb_data = load_ext;
      WB_PC4   : wb_data = pc_next_seq;
      WB_MULDIV: wb_data = md_done ? md_result : md_res_q;
      WB_XMLACC: wb_data = xm_result;
      default  : wb_data = alu_y;
    endcase
    if (is_csr) wb_data = csr_rdata;
    if (is_amo) begin
      if (is_sc)       wb_data = XLEN'(!sc_ok);
      else if (is_lr)  wb_data = amo_w ? {{32{dmem_rdata[31]}}, dmem_rdata[31:0]} : dmem_rdata;
      else             wb_data = amo_a;
    end
    if (fp_ar) wb_data = fpu_result;
  end
  assign rf_we = en && retire && reg_we;

  logic [XLEN-1:0] next_pc;
  always_comb begin
    if (trap)                                next_pc = trap_target;
    else if (is_system && is_mret)           next_pc = mepc;
    else if (is_system && is_sret)           next_pc = sepc;
    else if (is_jal)                         next_pc = br_target;
    else if (is_jalr)                        next_pc = jalr_target;
    else if (is_branch && branch_taken)      next_pc = br_target;
    else                                     next_pc = pc_next_seq;
  end

  logic tohost_store;
  assign tohost_store = dmem_req && dmem_we && !walk_busy && (dmem_addr == TOHOST_ADDR);

  // ---------------------------------------------------------------------------
  // Sequential state
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pc               <= RESET_PC;
      halted           <= 1'b0;
      fphase           <= 1'b0;
      fhalf            <= '0;
      inst_busy        <= 1'b0;
      stalled_q        <= 1'b0;
      wfi_sleep        <= 1'b0;
      amo_phase        <= 1'b0;
      amo_old          <= '0;
      resv_valid       <= 1'b0;
      resv_addr        <= '0;
      md_res_valid     <= 1'b0;
      md_res_q         <= '0;
      fp_busy          <= 1'b0;
      dbg_wb_fp        <= 1'b0;
      walk_busy        <= 1'b0;
      walk_ad          <= 1'b0;
      walk_lvl         <= '0;
      walk_acc         <= ACC_FETCH;
      walk_va          <= '0;
      walk_addr        <= '0;
      walk_pte         <= '0;
      fencei           <= 1'b0;
      dbg_retire_valid <= 1'b0;
      dbg_retire_pc    <= '0;
      dbg_wb_valid     <= 1'b0;
      dbg_wb_rd        <= '0;
      dbg_wb_data      <= '0;
      dbg_irq          <= 1'b0;
    end else begin
      stalled_q <= stall;
      // The divider's one-cycle result pulse is kept if the core cannot retire it.
      if (md_done && !(en && retire)) begin
        md_res_valid <= 1'b1;
        md_res_q     <= md_result;
      end
      if (!en) begin
        dbg_retire_valid <= 1'b0;
        dbg_wb_valid     <= 1'b0;
        dbg_wb_fp        <= 1'b0;
        dbg_irq          <= 1'b0;
        fencei           <= 1'b0;
      end else begin
        dbg_retire_valid <= 1'b0;
        dbg_wb_valid     <= 1'b0;
        dbg_wb_fp        <= 1'b0;
        dbg_irq          <= 1'b0;
        fencei           <= 1'b0;
        if (halted) begin
          // nothing
        end else if (trap) begin
          pc           <= trap_target;
          fphase       <= 1'b0;
          inst_busy    <= 1'b0;
          amo_phase    <= 1'b0;
          walk_busy    <= 1'b0;
          walk_ad      <= 1'b0;
          wfi_sleep    <= 1'b0;
          resv_valid   <= 1'b0;
          md_res_valid <= 1'b0;
          fp_busy      <= 1'b0;
          dbg_irq      <= take_irq;
          dbg_retire_valid <= !take_irq;     // a trapping instruction is reported
          dbg_retire_pc    <= pc;
        end else if (walk_busy) begin
          if (walk_ad) begin
            walk_busy <= 1'b0;               // A/D written: fill and restart
            walk_ad   <= 1'b0;
          end else if (pte_leaf) begin
            walk_pte <= pte;
            if (pte_need_ad) begin
              walk_ad <= 1'b1;
            end else begin
              walk_busy <= 1'b0;
            end
          end else begin
            walk_lvl  <= walk_lvl - 2'd1;
            walk_addr <= XLEN'({pte[PTE_PPN_LO +: PPNW], PG_BITS'(0)})
                       + (XLEN'(vpn_next) << PTE_BYTES_LOG);
          end
        end else if (wfi_sleep) begin
          if (irq_wake) wfi_sleep <= 1'b0;
        end else if (walk_start) begin
          walk_busy <= 1'b1;
          walk_ad   <= 1'b0;
          walk_lvl  <= 2'd2;
          walk_acc  <= walk_start_acc;
          walk_va   <= walk_start_va;
          walk_addr <= XLEN'({satp_ppn, PG_BITS'(0)})
                     + (XLEN'(walk_start_va[VA_BITS-1 -: LVLW]) << PTE_BYTES_LOG);
          inst_busy <= 1'b1;
        end else if (active && straddle && !imem_err) begin
          fphase    <= 1'b1;
          fhalf     <= imem_rdata[31:16];
          inst_busy <= 1'b1;
        end else if (amo_read) begin
          amo_old   <= dmem_rdata;
          amo_phase <= 1'b1;
          inst_busy <= 1'b1;
        end else if (retire) begin
          pc           <= next_pc;
          fphase       <= 1'b0;
          inst_busy    <= 1'b0;
          amo_phase    <= 1'b0;
          md_res_valid <= 1'b0;
          fp_busy      <= 1'b0;
          dbg_retire_valid <= 1'b1;
          dbg_retire_pc    <= pc;
          dbg_wb_valid     <= f_we || (reg_we && (rd_addr != 5'd0));
          dbg_wb_fp        <= f_we;
          dbg_wb_rd        <= rd_addr;
          dbg_wb_data      <= f_we ? f_wdata : (reg_we && (rd_addr != 5'd0)) ? wb_data : '0;
          if (is_lr) begin
            resv_valid <= 1'b1;
            resv_addr  <= d_pa;
          end
          if (is_sc) resv_valid <= 1'b0;
          if (is_system && is_wfi) wfi_sleep <= 1'b1;
          if (is_fencei) fencei <= 1'b1;
          if (tohost_store) halted <= 1'b1;
        end else if (x_ok && is_muldiv) begin
          inst_busy <= 1'b1;                 // divider running
        end else if (x_ok && fp_ar) begin
          inst_busy <= 1'b1;                 // FPU running
          if (fpu_in_valid && fpu_in_ready) fp_busy <= 1'b1;
        end
      end
    end
  end

  // The walker's PTE read latches the leaf; the A/D write cycle reuses it.
  assign walk_fill = en && walk_busy && !walk_fault
                  && (walk_ad || (pte_leaf && !pte_need_ad));
  // Fill with the PTE as it now is in memory (A, and D for a store, set).
  assign fill_pte = walk_ad ? walk_ad_pte : pte;

  /* verilator lint_off UNUSEDSIGNAL */
  logic unused_ok;
  assign unused_ok = ^{i_r, fetch_pa[1:0], fill_pte[XLEN-1:PTE_PPN_LO+PPNW], fill_pte[9:8]};
  /* verilator lint_on UNUSEDSIGNAL */
endmodule : vortex_core_priv
`endif
