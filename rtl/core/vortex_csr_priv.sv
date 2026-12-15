// vortex_csr_priv.sv — M/S/U privileged CSR file, trap delegation and xRET
// for the PRIV=1 build of vortex_core (ADR 0018). RISC-V privileged spec v1.12.
//
// The core asks, combinationally, whether a CSR access is legal (`csr_illegal`)
// and what it reads (`csr_rdata`); it applies the access with `csr_exec` in the
// cycle the instruction retires. Traps (`trap`) and xRET (`mret`, `sret`) are
// applied in their cycle; `trap_target` is the handler pc for the trap given on
// the trap inputs (delegation and vectored mode resolved here).
//
// Nothing changes while `en` is low (the stall contract, docs/M2-INTERFACE.md),
// except mcycle, which counts clock cycles.
//
// Implemented: mstatus/sstatus (SIE MIE SPIE MPIE SPP MPP MPRV SUM MXR TVM TW TSR;
// UXL = SXL = 64-bit; FS = 0 until the FPU lands), misa, medeleg/mideleg, mie/mip
// and sie/sip, mtvec/stvec (direct or vectored), mscratch/sscratch, mepc/sepc,
// mcause/scause, mtval/stval, satp (Bare or Sv39; ASID read-only zero),
// mcounteren/scounteren (CY, TM, IR), cycle/time/instret and mcycle/minstret,
// mhartid = HARTID, and read-zero / write-ignored menvcfg, senvcfg,
// mcountinhibit, mhpmevent3-31, mhpmcounter3-31, hpmcounter3-31, pmpcfg0/2,
// pmpaddr0-15, tselect/tdata1-3 (no triggers), the ID registers and mconfigptr.
// Xmlacc's mlcfg/mlstat as before. With FPU = 1: fflags/frm/fcsr, mstatus.FS and SD.
//
// mip: MSIP, MTIP and MEIP follow the input pins; SEIP reads as the software bit
// OR the irq_seip pin (read-modify-writes use the software bit alone); STIP and
// SSIP are software bits (no Sstc).
`ifndef VORTEX_CSR_PRIV_SV
`define VORTEX_CSR_PRIV_SV

module vortex_csr_priv
  import vortex_pkg::*;
#(
  parameter int unsigned XLEN   = 64,
  parameter int unsigned HARTID = 0,
  parameter bit          FPU    = 1'b0     // F/D: fcsr, mstatus.FS/SD, misa.F/D (ADR 0019)
) (
  input  logic            clk,
  input  logic            rst_n,
  input  logic            en,
  // CSR instruction
  input  logic [11:0]     csr_addr,
  input  logic [1:0]      csr_op,
  input  logic [XLEN-1:0] csr_src,
  input  logic            csr_wr,          // the access writes (CSRRW, or rs1/zimm != 0)
  output logic            csr_illegal,
  output logic [XLEN-1:0] csr_rdata,
  input  logic            csr_exec,
  output logic            csr_no_count,    // the access writes minstret
  output logic            csr_flush,       // the access writes satp (flush the TLBs)
  // xRET
  input  logic            mret,
  input  logic            sret,
  output logic [XLEN-1:0] mepc_o,
  output logic [XLEN-1:0] sepc_o,
  // Trap entry
  input  logic            trap,
  input  logic            trap_irq,
  input  logic [5:0]      trap_code,
  input  logic [XLEN-1:0] trap_tval,
  input  logic [XLEN-1:0] trap_epc,
  output logic [XLEN-1:0] trap_target,
  // Interrupts
  input  logic            irq_msip,
  input  logic            irq_mtip,
  input  logic            irq_meip,
  input  logic            irq_seip,
  input  logic [63:0]     mtime,
  output logic            irq_pending,     // an enabled interrupt is pending
  output logic [5:0]      irq_code,        // the one to take
  output logic            irq_wake,        // mip & mie != 0 (ends WFI)
  // F/D (ADR 0019); tie fp_flags and fp_dirty to zero when FPU = 0
  input  logic [FFLAGS_BITS-1:0] fp_flags, // flags accrued by the FP op retiring this cycle
  input  logic            fp_dirty,        // an f register is written this cycle
  output logic            fs_off,          // mstatus.FS = Off: F/D instructions are illegal
  output logic [FRM_BITS-1:0]    frm,
  output logic [FFLAGS_BITS-1:0] fflags,
  // Retirement and Xmlacc status
  input  logic            retire,
  input  logic            sat_set,
  output logic            mlstat_sat,
  // State for translation and decode
  output logic [1:0]      priv,
  output logic            satp_sv39,
  output logic [PPNW-1:0] satp_ppn,
  output logic            st_mprv,
  output logic [1:0]      st_mpp,
  output logic            st_sum,
  output logic            st_mxr,
  output logic            st_tvm,
  output logic            st_tw,
  output logic            st_tsr
);
  localparam logic [XLEN-1:0] EPC_MASK   = ~XLEN'(1);   // IALIGN = 16 (C)
  localparam logic [XLEN-1:0] TVEC_MASK  = ~XLEN'(2);   // modes 0 (direct) and 1 (vectored)
  localparam logic [XLEN-1:0] MEDELEG_WMASK = XLEN'(16'hB3FF);  // not 10, 11 (ecall M), 14
  localparam logic [XLEN-1:0] S_IRQ_MASK = (XLEN'(1) << IRQ_S_SOFT) | (XLEN'(1) << IRQ_S_TIMER)
                                         | (XLEN'(1) << IRQ_S_EXT);
  localparam logic [XLEN-1:0] M_IRQ_MASK = (XLEN'(1) << IRQ_M_SOFT) | (XLEN'(1) << IRQ_M_TIMER)
                                         | (XLEN'(1) << IRQ_M_EXT);
  localparam logic [XLEN-1:0] MIE_WMASK  = S_IRQ_MASK | M_IRQ_MASK;
  localparam logic [XLEN-1:0] MIP_WMASK  = S_IRQ_MASK;          // SSIP, STIP, SEIP (software)
  localparam logic [XLEN-1:0] SSIP_MASK  = XLEN'(1) << IRQ_S_SOFT;
  localparam logic [XLEN-1:0] SEIP_MASK  = XLEN'(1) << IRQ_S_EXT;
  localparam logic [XLEN-1:0] MSTATUS_WMASK =
      (XLEN'(1) << MSTATUS_SIE_BIT) | (XLEN'(1) << MSTATUS_MIE_BIT)
    | (XLEN'(1) << MSTATUS_SPIE_BIT) | (XLEN'(1) << MSTATUS_MPIE_BIT)
    | (XLEN'(1) << MSTATUS_SPP_BIT) | (XLEN'(3) << MSTATUS_MPP_LO)
    | (XLEN'(1) << MSTATUS_MPRV_BIT) | (XLEN'(1) << MSTATUS_SUM_BIT)
    | (XLEN'(1) << MSTATUS_MXR_BIT) | (XLEN'(1) << MSTATUS_TVM_BIT)
    | (XLEN'(1) << MSTATUS_TW_BIT) | (XLEN'(1) << MSTATUS_TSR_BIT)
    | (FPU ? (XLEN'(3) << MSTATUS_FS_LO) : '0);
  localparam logic [XLEN-1:0] SSTATUS_WMASK =
      (XLEN'(1) << MSTATUS_SIE_BIT) | (XLEN'(1) << MSTATUS_SPIE_BIT)
    | (XLEN'(1) << MSTATUS_SPP_BIT) | (XLEN'(1) << MSTATUS_SUM_BIT)
    | (XLEN'(1) << MSTATUS_MXR_BIT)
    | (FPU ? (XLEN'(3) << MSTATUS_FS_LO) : '0);
  // sstatus also shows UXL and SD (and UBE, VS, XS, all zero here).
  localparam logic [XLEN-1:0] SSTATUS_RMASK = SSTATUS_WMASK | (XLEN'(3) << 32)
                                            | (XLEN'(1) << MSTATUS_SD_BIT);
  localparam logic [XLEN-1:0] MISA_RD = XLEN'(MISA_PRIV_VALUE) | (FPU ? XLEN'(MISA_FD_BITS) : '0);
  localparam logic [XLEN-1:0] COUNTEREN_WMASK = XLEN'(3'b111);    // CY, TM, IR
  localparam int unsigned     CNT_LO = 32'hC00;
  localparam int unsigned     N_HPM_LO = 3;                     // first hpm counter index
  localparam int unsigned     SATP_MODE_LO = 60;

  // ---- State ----
  logic [1:0]      priv_r;
  logic [XLEN-1:0] mstatus_r;          // only the MSTATUS_WMASK bits are stored
  logic [XLEN-1:0] medeleg_r, mideleg_r, mie_r, mip_sw_r;
  logic [XLEN-1:0] mtvec_r, mscratch_r, mepc_r, mcause_r, mtval_r;
  logic [XLEN-1:0] stvec_r, sscratch_r, sepc_r, scause_r, stval_r;
  logic [3:0]      satp_mode_r;
  logic [PPNW-1:0] satp_ppn_r;
  logic [XLEN-1:0] mcounteren_r, scounteren_r;
  logic [XLEN-1:0] mcycle_r, minstret_r;
  logic            mlstat_r;
  logic [FRM_BITS+FFLAGS_BITS-1:0] fcsr_r;   // frm, fflags

  logic [1:0] st_fs;
  logic       is_fp_csr;
  assign st_fs     = mstatus_r[MSTATUS_FS_LO +: 2];
  assign fs_off    = !FPU || (st_fs == FS_OFF);
  assign frm       = fcsr_r[FFLAGS_BITS +: FRM_BITS];
  assign fflags    = fcsr_r[FFLAGS_BITS-1:0];
  assign is_fp_csr = (csr_addr == CSR_FFLAGS) || (csr_addr == CSR_FRM) || (csr_addr == CSR_FCSR);

  assign priv      = priv_r;
  assign satp_sv39 = (satp_mode_r == SATP_MODE_SV39);
  assign satp_ppn  = satp_ppn_r;
  assign st_mprv   = mstatus_r[MSTATUS_MPRV_BIT];
  assign st_mpp    = mstatus_r[MSTATUS_MPP_LO +: 2];
  assign st_sum    = mstatus_r[MSTATUS_SUM_BIT];
  assign st_mxr    = mstatus_r[MSTATUS_MXR_BIT];
  assign st_tvm    = mstatus_r[MSTATUS_TVM_BIT];
  assign st_tw     = mstatus_r[MSTATUS_TW_BIT];
  assign st_tsr    = mstatus_r[MSTATUS_TSR_BIT];
  assign mepc_o    = mepc_r;
  assign sepc_o    = sepc_r;
  assign mlstat_sat = mlstat_r;

  logic [XLEN-1:0] mstatus_rd, mip_rd, mip_rmw, satp_rd;
  assign mstatus_rd = mstatus_r | MSTATUS_UXL_SXL
                    | (XLEN'(FPU && (st_fs == FS_DIRTY)) << MSTATUS_SD_BIT);
  assign mip_rd  = mip_sw_r | (XLEN'(irq_seip) << IRQ_S_EXT) | (XLEN'(irq_msip) << IRQ_M_SOFT)
                 | (XLEN'(irq_mtip) << IRQ_M_TIMER) | (XLEN'(irq_meip) << IRQ_M_EXT);
  assign mip_rmw = (mip_rd & ~SEIP_MASK) | (mip_sw_r & SEIP_MASK);
  assign satp_rd = (XLEN'(satp_mode_r) << SATP_MODE_LO) | XLEN'(satp_ppn_r);

  // ---- Access check ----
  logic is_cnt, is_hpm, cnt_ok, exists;
  logic [5:0] cnt_idx;
  assign is_cnt  = (csr_addr[11:5] == 7'(CNT_LO >> 5));          // 0xC00..0xC1F
  assign cnt_idx = {1'b0, csr_addr[4:0]};
  assign is_hpm  = ((csr_addr[11:5] == 7'h58) || is_cnt) && (cnt_idx >= 6'(N_HPM_LO));  // B03.., C03..
  assign cnt_ok  = (priv_r == PRV_M)
                || ((priv_r == PRV_S) && mcounteren_r[cnt_idx])
                || ((priv_r == PRV_U) && mcounteren_r[cnt_idx] && scounteren_r[cnt_idx]);

  always_comb begin
    unique case (csr_addr)
      CSR_SSTATUS, CSR_SIE, CSR_STVEC, CSR_SCOUNTEREN, CSR_SENVCFG, CSR_SSCRATCH, CSR_SEPC,
      CSR_SCAUSE, CSR_STVAL, CSR_SIP, CSR_SATP,
      CSR_MSTATUS, CSR_MISA, CSR_MEDELEG, CSR_MIDELEG, CSR_MIE, CSR_MTVEC, CSR_MCOUNTEREN,
      CSR_MENVCFG, CSR_MCOUNTINHIBIT, CSR_MSCRATCH, CSR_MEPC, CSR_MCAUSE, CSR_MTVAL, CSR_MIP,
      CSR_PMPCFG0, CSR_PMPCFG2, CSR_MCYCLE, CSR_MINSTRET, CSR_CYCLE, CSR_TIME, CSR_INSTRET,
      CSR_MVENDORID, CSR_MARCHID, CSR_MIMPID, CSR_MHARTID, CSR_MCONFIGPTR,
      CSR_MLCFG, CSR_MLSTAT: exists = 1'b1;
      CSR_FFLAGS, CSR_FRM, CSR_FCSR: exists = FPU;
      default: exists = is_hpm
                     || (csr_addr[11:4] == CSR_PMPADDR0[11:4])               // pmpaddr0-15
                     || (csr_addr[11:N_TRIGGER_CSRS_LOG]
                         == CSR_TSELECT[11:N_TRIGGER_CSRS_LOG])              // tselect, tdata1-3
                     || ((csr_addr[11:5] == CSR_MCOUNTINHIBIT[11:5])
                         && (csr_addr[4:0] >= 5'(N_HPM_LO)));               // mhpmevent3-31
    endcase
  end

  assign csr_illegal = !exists
                    || (csr_addr[9:8] > priv_r)
                    || (csr_wr && (csr_addr[11:10] == 2'b11))
                    || (is_cnt && !cnt_ok)
                    || ((csr_addr == CSR_SATP) && (priv_r == PRV_S) && st_tvm)
                    || (is_fp_csr && fs_off);

  // ---- Read ----
  always_comb begin
    unique case (csr_addr)
      CSR_SSTATUS   : csr_rdata = mstatus_rd & SSTATUS_RMASK;
      CSR_SIE       : csr_rdata = mie_r & mideleg_r;
      CSR_STVEC     : csr_rdata = stvec_r;
      CSR_SCOUNTEREN: csr_rdata = scounteren_r;
      CSR_SSCRATCH  : csr_rdata = sscratch_r;
      CSR_SEPC      : csr_rdata = sepc_r;
      CSR_SCAUSE    : csr_rdata = scause_r;
      CSR_STVAL     : csr_rdata = stval_r;
      CSR_SIP       : csr_rdata = mip_rd & mideleg_r;
      CSR_SATP      : csr_rdata = satp_rd;
      CSR_MSTATUS   : csr_rdata = mstatus_rd;
      CSR_MISA      : csr_rdata = MISA_RD;
      CSR_FFLAGS    : csr_rdata = XLEN'(fflags);
      CSR_FRM       : csr_rdata = XLEN'(frm);
      CSR_FCSR      : csr_rdata = XLEN'(fcsr_r);
      CSR_MEDELEG   : csr_rdata = medeleg_r;
      CSR_MIDELEG   : csr_rdata = mideleg_r;
      CSR_MIE       : csr_rdata = mie_r;
      CSR_MTVEC     : csr_rdata = mtvec_r;
      CSR_MCOUNTEREN: csr_rdata = mcounteren_r;
      CSR_MSCRATCH  : csr_rdata = mscratch_r;
      CSR_MEPC      : csr_rdata = mepc_r;
      CSR_MCAUSE    : csr_rdata = mcause_r;
      CSR_MTVAL     : csr_rdata = mtval_r;
      CSR_MIP       : csr_rdata = mip_rd;
      CSR_MCYCLE, CSR_CYCLE    : csr_rdata = mcycle_r;
      CSR_MINSTRET, CSR_INSTRET: csr_rdata = minstret_r;
      CSR_TIME      : csr_rdata = XLEN'(mtime);
      CSR_MHARTID   : csr_rdata = XLEN'(HARTID);
      CSR_MLSTAT    : csr_rdata = XLEN'(mlstat_r);
      default       : csr_rdata = '0;    // RAZ: envcfg, pmp, hpm, IDs, mlcfg
    endcase
  end

  logic [XLEN-1:0] rmw_old, wval;
  assign rmw_old = ((csr_addr == CSR_MIP) || (csr_addr == CSR_SIP))
                 ? (((csr_addr == CSR_SIP) ? (mip_rmw & mideleg_r) : mip_rmw)) : csr_rdata;
  always_comb begin
    unique case (csr_op)
      CSR_OP_RS: wval = rmw_old | csr_src;
      CSR_OP_RC: wval = rmw_old & ~csr_src;
      default  : wval = csr_src;
    endcase
  end

  logic writes;
  assign writes       = csr_exec && csr_wr;
  assign csr_no_count = writes && (csr_addr == CSR_MINSTRET);
  assign csr_flush    = writes && (csr_addr == CSR_SATP);

  // MPP is WARL: 2 (reserved) reads back as U, like Spike.
  function automatic logic [XLEN-1:0] legal_mpp(input logic [XLEN-1:0] v);
    logic [XLEN-1:0] o;
    o = v;
    if (v[MSTATUS_MPP_LO +: 2] == 2'b10) o[MSTATUS_MPP_LO +: 2] = PRV_U;
    return o;
  endfunction

  // ---- Interrupt selection (priority MEI, MSI, MTI, SEI, SSI, STI) ----
  logic [XLEN-1:0] pend, m_set, s_set;
  logic            m_en, s_en;
  assign pend  = mip_rd & mie_r;
  assign m_en  = (priv_r != PRV_M) || mstatus_r[MSTATUS_MIE_BIT];
  assign s_en  = (priv_r == PRV_U) || ((priv_r == PRV_S) && mstatus_r[MSTATUS_SIE_BIT]);
  assign m_set = m_en ? (pend & ~mideleg_r) : '0;
  assign s_set = s_en ? (pend & mideleg_r) : '0;
  assign irq_wake = (pend != '0);

  function automatic logic [5:0] pick(input logic [XLEN-1:0] set);
    if (set[IRQ_M_EXT])        return 6'(IRQ_M_EXT);
    else if (set[IRQ_M_SOFT])  return 6'(IRQ_M_SOFT);
    else if (set[IRQ_M_TIMER]) return 6'(IRQ_M_TIMER);
    else if (set[IRQ_S_EXT])   return 6'(IRQ_S_EXT);
    else if (set[IRQ_S_SOFT])  return 6'(IRQ_S_SOFT);
    else                       return 6'(IRQ_S_TIMER);
  endfunction

  assign irq_pending = (m_set != '0) || (s_set != '0);
  assign irq_code    = (m_set != '0) ? pick(m_set) : pick(s_set);

  // ---- Trap target ----
  logic            deleg;
  logic [XLEN-1:0] tvec, tbase, cause;
  assign deleg = (priv_r != PRV_M) && (trap_irq ? mideleg_r[trap_code] : medeleg_r[trap_code]);
  assign tvec  = deleg ? stvec_r : mtvec_r;
  assign tbase = tvec & ~XLEN'(3);
  assign trap_target = (trap_irq && tvec[0]) ? (tbase + (XLEN'(trap_code) << 2)) : tbase;
  assign cause = (XLEN'(trap_irq) << (XLEN - 1)) | XLEN'(trap_code);

  // ---- State update ----
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      priv_r       <= PRV_M;
      mstatus_r    <= XLEN'(MSTATUS_MPP_M);
      medeleg_r    <= '0;
      mideleg_r    <= '0;
      mie_r        <= '0;
      mip_sw_r     <= '0;
      mtvec_r      <= '0;
      mscratch_r   <= '0;
      mepc_r       <= '0;
      mcause_r     <= '0;
      mtval_r      <= '0;
      stvec_r      <= '0;
      sscratch_r   <= '0;
      sepc_r       <= '0;
      scause_r     <= '0;
      stval_r      <= '0;
      satp_mode_r  <= SATP_MODE_BARE;
      satp_ppn_r   <= '0;
      mcounteren_r <= '0;
      scounteren_r <= '0;
      mcycle_r     <= '0;
      minstret_r   <= '0;
      mlstat_r     <= 1'b0;
      fcsr_r       <= '0;
    end else begin
      mcycle_r <= mcycle_r + XLEN'(1);
      if (en) begin
        if (writes && (csr_addr == CSR_MCYCLE)) mcycle_r <= wval;
        if (writes && (csr_addr == CSR_MINSTRET)) minstret_r <= wval;
        else if (retire)                          minstret_r <= minstret_r + XLEN'(1);

        if (writes) begin
          unique case (csr_addr)
            CSR_SSTATUS   : mstatus_r <= (mstatus_r & ~SSTATUS_WMASK) | (wval & SSTATUS_WMASK);
            CSR_SIE       : mie_r <= (mie_r & ~mideleg_r) | (wval & mideleg_r);
            CSR_STVEC     : stvec_r <= wval & TVEC_MASK;
            CSR_SCOUNTEREN: scounteren_r <= wval & COUNTEREN_WMASK;
            CSR_SSCRATCH  : sscratch_r <= wval;
            CSR_SEPC      : sepc_r <= wval & EPC_MASK;
            CSR_SCAUSE    : scause_r <= wval;
            CSR_STVAL     : stval_r <= wval;
            CSR_SIP       : mip_sw_r <= (mip_sw_r & ~(mideleg_r & SSIP_MASK))
                                      | (wval & mideleg_r & SSIP_MASK);
            CSR_SATP      : begin
              // An unsupported MODE leaves satp unchanged (privileged spec 4.1.11).
              if ((wval[XLEN-1:SATP_MODE_LO] == SATP_MODE_BARE)
                  || (wval[XLEN-1:SATP_MODE_LO] == SATP_MODE_SV39)) begin
                satp_mode_r <= wval[XLEN-1:SATP_MODE_LO];
                satp_ppn_r  <= wval[PPNW-1:0];
              end
            end
            CSR_MSTATUS   : mstatus_r <= legal_mpp(wval & MSTATUS_WMASK);
            CSR_MEDELEG   : medeleg_r <= wval & MEDELEG_WMASK;
            CSR_MIDELEG   : mideleg_r <= wval & S_IRQ_MASK;
            CSR_MIE       : mie_r <= wval & MIE_WMASK;
            CSR_MTVEC     : mtvec_r <= wval & TVEC_MASK;
            CSR_MCOUNTEREN: mcounteren_r <= wval & COUNTEREN_WMASK;
            CSR_MSCRATCH  : mscratch_r <= wval;
            CSR_MEPC      : mepc_r <= wval & EPC_MASK;
            CSR_MCAUSE    : mcause_r <= wval;
            CSR_MTVAL     : mtval_r <= wval;
            CSR_MIP       : mip_sw_r <= wval & MIP_WMASK;
            CSR_FFLAGS    : fcsr_r[FFLAGS_BITS-1:0] <= wval[FFLAGS_BITS-1:0];
            CSR_FRM       : fcsr_r[FFLAGS_BITS +: FRM_BITS] <= wval[FRM_BITS-1:0];
            CSR_FCSR      : fcsr_r <= wval[FRM_BITS+FFLAGS_BITS-1:0];
            default       : ;
          endcase
        end

        // F/D: flags accrue; writing an f register, accruing a flag or writing
        // fflags/frm/fcsr makes FS Dirty (never together with a write of mstatus).
        if (FPU) begin
          if (fp_flags != '0) fcsr_r[FFLAGS_BITS-1:0] <= fflags | fp_flags;
          if (fp_dirty || (fp_flags != '0) || (writes && is_fp_csr))
            mstatus_r[MSTATUS_FS_LO +: 2] <= FS_DIRTY;
        end

        // mlstat: W1C on CSRRW/CSRRS, then a retiring saturating rqs sets it.
        if (writes && (csr_addr == CSR_MLSTAT) && (csr_op != CSR_OP_RC))
          mlstat_r <= (mlstat_r && !csr_src[0]) || sat_set;
        else if (sat_set)
          mlstat_r <= 1'b1;

        if (trap) begin
          if (deleg) begin
            sepc_r   <= trap_epc & EPC_MASK;
            scause_r <= cause;
            stval_r  <= trap_tval;
            mstatus_r[MSTATUS_SPIE_BIT] <= mstatus_r[MSTATUS_SIE_BIT];
            mstatus_r[MSTATUS_SIE_BIT]  <= 1'b0;
            mstatus_r[MSTATUS_SPP_BIT]  <= priv_r[0];
            priv_r <= PRV_S;
          end else begin
            mepc_r   <= trap_epc & EPC_MASK;
            mcause_r <= cause;
            mtval_r  <= trap_tval;
            mstatus_r[MSTATUS_MPIE_BIT] <= mstatus_r[MSTATUS_MIE_BIT];
            mstatus_r[MSTATUS_MIE_BIT]  <= 1'b0;
            mstatus_r[MSTATUS_MPP_LO +: 2] <= priv_r;
            priv_r <= PRV_M;
          end
        end else if (mret) begin
          priv_r <= st_mpp;
          mstatus_r[MSTATUS_MIE_BIT]  <= mstatus_r[MSTATUS_MPIE_BIT];
          mstatus_r[MSTATUS_MPIE_BIT] <= 1'b1;
          mstatus_r[MSTATUS_MPP_LO +: 2] <= PRV_U;
          if (st_mpp != PRV_M) mstatus_r[MSTATUS_MPRV_BIT] <= 1'b0;
        end else if (sret) begin
          priv_r <= {1'b0, mstatus_r[MSTATUS_SPP_BIT]};
          mstatus_r[MSTATUS_SIE_BIT]  <= mstatus_r[MSTATUS_SPIE_BIT];
          mstatus_r[MSTATUS_SPIE_BIT] <= 1'b1;
          mstatus_r[MSTATUS_SPP_BIT]  <= 1'b0;
          mstatus_r[MSTATUS_MPRV_BIT] <= 1'b0;
        end
      end
    end
  end
endmodule : vortex_csr_priv

`endif
