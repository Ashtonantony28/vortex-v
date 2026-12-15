// vortex_fpu_lzc.sv: leading-zero count of a W-bit vector (ADR 0019).
// cnt = number of zeros above the most significant set bit; W when v == 0.
`ifndef VORTEX_FPU_LZC_SV
`define VORTEX_FPU_LZC_SV
module vortex_fpu_lzc #(
  parameter int unsigned W  = 53,
  parameter int unsigned CW = $clog2(W + 1)
) (
  input  logic [W-1:0]  v,
  output logic [CW-1:0] cnt
);
  always_comb begin
    cnt = CW'(W);
    for (int unsigned i = 0; i < W; i++) begin
      if (v[i]) cnt = CW'(W - 1 - i);   // the highest set bit is visited last
    end
  end
endmodule
`endif
