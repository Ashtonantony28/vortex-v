// vortex_tlb.sv — small fully-associative Sv39 TLB (ADR 0018).
//
// One lookup port (combinational) and one fill port. An entry maps a 4 KiB page
// (level 0), a 2 MiB megapage (level 1) or a 1 GiB gigapage (level 2); the
// lookup returns the effective PPN for the looked-up VPN (superpage low PPN
// fields taken from the VPN) and the leaf PTE permission bits. Permissions are
// checked by the core at use, so one entry serves every privilege mode.
//
// No ASIDs (satp.ASID is read-only zero): `flush` invalidates every entry
// (sfence.vma of any form, and satp writes). A fill replaces the entry that
// already matches the VPN (a store re-walking to set D), else a round-robin
// victim. Asynchronous reset like the rest of the core.
`ifndef VORTEX_TLB_SV
`define VORTEX_TLB_SV
module vortex_tlb
  import vortex_pkg::*;
#(
  parameter int unsigned ENTRIES = 4
) (
  input  logic              clk,
  input  logic              rst_n,
  // Lookup
  input  logic [VPNW-1:0]   vpn,
  output logic              hit,
  output logic [PPNW-1:0]   ppn,
  output logic              r, w, x, u, d,
  // Fill (from the page-table walker)
  input  logic              fill,
  input  logic [VPNW-1:0]   fill_vpn,
  input  logic [1:0]        fill_lvl,
  input  logic [PPNW-1:0]   fill_ppn,
  input  logic [7:0]        fill_flags,    // leaf PTE bits 7:0
  // Invalidate all
  input  logic              flush
);
  localparam int unsigned IW = (ENTRIES > 1) ? $clog2(ENTRIES) : 1;
  localparam int unsigned LVLW = 9;           // VPN/PPN bits per level

  logic [ENTRIES-1:0]   valid;
  logic [VPNW-1:0]      e_vpn  [ENTRIES];
  logic [1:0]           e_lvl  [ENTRIES];
  logic [PPNW-1:0]      e_ppn  [ENTRIES];
  logic [7:0]           e_flg  [ENTRIES];
  logic [IW-1:0]        victim;

  function automatic logic match(input logic [VPNW-1:0] a, input logic [VPNW-1:0] b,
                                 input logic [1:0] lvl);
    return (a[VPNW-1:2*LVLW] == b[VPNW-1:2*LVLW])
        && ((lvl >= 2'd2) || (a[2*LVLW-1:LVLW] == b[2*LVLW-1:LVLW]))
        && ((lvl >= 2'd1) || (a[LVLW-1:0] == b[LVLW-1:0]));
  endfunction

  // ---- Lookup ----
  // Match vectors first, then a priority pick that never reads its own outputs
  // (Icarus re-triggers an always_comb that reads a variable it assigns).
  logic [ENTRIES-1:0] lk_match, fl_match;
  always_comb begin
    for (int unsigned i = 0; i < ENTRIES; i++) begin
      lk_match[i] = valid[i] && match(vpn, e_vpn[i], e_lvl[i]);
      fl_match[i] = valid[i] && match(fill_vpn, e_vpn[i], e_lvl[i]);
    end
  end

  logic [IW-1:0] hit_idx;
  assign hit = |lk_match;
  always_comb begin
    hit_idx = '0;
    for (int i = int'(ENTRIES) - 1; i >= 0; i--) begin
      if (lk_match[i]) hit_idx = IW'(i);       // the lowest matching index wins
    end
  end

  logic [1:0]      h_lvl;
  logic [PPNW-1:0] h_ppn;
  /* verilator lint_off UNUSEDSIGNAL */   // V, G, A: every entry is valid and accessed
  logic [7:0]      h_flg;
  /* verilator lint_on UNUSEDSIGNAL */
  assign h_lvl = e_lvl[hit_idx];
  assign h_ppn = e_ppn[hit_idx];
  assign h_flg = e_flg[hit_idx];
  assign ppn = {h_ppn[PPNW-1:2*LVLW],
                (h_lvl >= 2'd2) ? vpn[2*LVLW-1:LVLW] : h_ppn[2*LVLW-1:LVLW],
                (h_lvl >= 2'd1) ? vpn[LVLW-1:0]      : h_ppn[LVLW-1:0]};
  assign r = h_flg[PTE_R];
  assign w = h_flg[PTE_W];
  assign x = h_flg[PTE_X];
  assign u = h_flg[PTE_U];
  assign d = h_flg[PTE_D];

  // ---- Fill target ----
  logic          fmatch;
  logic [IW-1:0] fidx;
  assign fmatch = |fl_match;
  always_comb begin
    fidx = victim;
    for (int i = int'(ENTRIES) - 1; i >= 0; i--) begin
      if (fl_match[i]) fidx = IW'(i);
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      valid  <= '0;
      victim <= '0;
      for (int unsigned i = 0; i < ENTRIES; i++) begin
        e_vpn[i] <= '0;
        e_lvl[i] <= '0;
        e_ppn[i] <= '0;
        e_flg[i] <= '0;
      end
    end else if (flush) begin
      valid <= '0;
    end else if (fill) begin
      valid[fidx] <= 1'b1;
      e_vpn[fidx] <= fill_vpn;
      e_lvl[fidx] <= fill_lvl;
      e_ppn[fidx] <= fill_ppn;
      e_flg[fidx] <= fill_flags;
      if (!fmatch) victim <= (victim == IW'(ENTRIES - 1)) ? '0 : victim + IW'(1);
    end
  end
endmodule : vortex_tlb
`endif
