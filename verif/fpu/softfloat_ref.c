/* softfloat_ref.c: Berkeley SoftFloat-3e (RISCV specialization) driver used as the
 * independent reference for the Vortex-V FPU golden model (ADR 0019).
 *
 * Reads lines "op fmt rm a b c" (op/fmt/rm decimal, a/b/c hex 64-bit register values,
 * rm already resolved, i.e. never DYN) on stdin and prints "result flags" (hex) per line.
 * Op codes are those of model/fpu_model.py / rtl/core/vortex_fpu_pkg.sv.
 *
 * The arithmetic, conversions and compares are SoftFloat. FMIN/FMAX, FSGNJ*, FCLASS
 * and FMV are not in SoftFloat; they are written here the way Spike (riscv-isa-sim)
 * writes them, as a second, independent implementation of the spec text.
 *
 * Build: see scripts/fpu_softfloat_fixture.py (gcc, links softfloat.a built with
 * SPECIALIZE_TYPE=RISCV).
 */
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include "softfloat.h"

enum {
  OP_FADD, OP_FSUB, OP_FMUL, OP_FDIV, OP_FSQRT, OP_FMADD, OP_FMSUB, OP_FNMSUB, OP_FNMADD,
  OP_FMIN, OP_FMAX, OP_FSGNJ, OP_FSGNJN, OP_FSGNJX, OP_FEQ, OP_FLT, OP_FLE, OP_FCLASS,
  OP_FCVT_W_F, OP_FCVT_WU_F, OP_FCVT_L_F, OP_FCVT_LU_F, OP_FCVT_F_W, OP_FCVT_F_WU,
  OP_FCVT_F_L, OP_FCVT_F_LU, OP_FCVT_F_F, OP_FMV_X_F, OP_FMV_F_X
};

#define BOX 0xFFFFFFFF00000000ULL
#define QNAN32 0x7FC00000U
#define QNAN64 0x7FF8000000000000ULL

static uint64_t sext32(uint32_t v) { return (uint64_t)(int64_t)(int32_t)v; }

static float32_t f32(uint64_t reg) {
  float32_t r;
  r.v = ((reg >> 32) == 0xFFFFFFFFU) ? (uint32_t)reg : QNAN32;
  return r;
}
static float64_t f64(uint64_t reg) { float64_t r; r.v = reg; return r; }
static uint64_t box32(float32_t v) { return BOX | v.v; }

static int isnan32(float32_t a) { return ((a.v >> 23) & 0xFF) == 0xFF && (a.v & 0x7FFFFF); }
static int isnan64(float64_t a) {
  return ((a.v >> 52) & 0x7FF) == 0x7FF && (a.v & 0xFFFFFFFFFFFFFULL);
}

static uint64_t classify(uint64_t v, int ew, int fw) {
  int s = (int)(v >> (ew + fw)) & 1;
  uint64_t e = (v >> fw) & ((1ULL << ew) - 1);
  uint64_t m = v & ((1ULL << fw) - 1);
  uint64_t emax = (1ULL << ew) - 1;
  if (e == emax) {
    if (m == 0) return s ? 1u << 0 : 1u << 7;
    return (m >> (fw - 1)) ? 1u << 9 : 1u << 8;
  }
  if (e == 0) {
    if (m == 0) return s ? 1u << 3 : 1u << 4;
    return s ? 1u << 2 : 1u << 5;
  }
  return s ? 1u << 1 : 1u << 6;
}

static uint64_t exec_s(int op, uint64_t ra, uint64_t rb, uint64_t rc) {
  float32_t a = f32(ra), b = f32(rb), c = f32(rc);
  float32_t na = a, nc = c;
  na.v ^= 0x80000000U;
  nc.v ^= 0x80000000U;
  switch (op) {
    case OP_FADD: return box32(f32_add(a, b));
    case OP_FSUB: return box32(f32_sub(a, b));
    case OP_FMUL: return box32(f32_mul(a, b));
    case OP_FDIV: return box32(f32_div(a, b));
    case OP_FSQRT: return box32(f32_sqrt(a));
    case OP_FMADD: return box32(f32_mulAdd(a, b, c));
    case OP_FMSUB: return box32(f32_mulAdd(a, b, nc));
    case OP_FNMSUB: return box32(f32_mulAdd(na, b, c));
    case OP_FNMADD: return box32(f32_mulAdd(na, b, nc));
    case OP_FMIN:
    case OP_FMAX: {
      int less = f32_lt_quiet(a, b) || (f32_eq(a, b) && (a.v & 0x80000000U));
      float32_t r;
      if (isnan32(a) && isnan32(b)) r.v = QNAN32;
      else if (isnan32(a)) r = b;
      else if (isnan32(b)) r = a;
      else r = ((op == OP_FMIN) == (less != 0)) ? a : b;
      if (f32_isSignalingNaN(a) || f32_isSignalingNaN(b))
        softfloat_exceptionFlags |= softfloat_flag_invalid;
      return box32(r);
    }
    case OP_FSGNJ: { float32_t r = a; r.v = (a.v & 0x7FFFFFFFU) | (b.v & 0x80000000U); return box32(r); }
    case OP_FSGNJN: { float32_t r = a; r.v = (a.v & 0x7FFFFFFFU) | (~b.v & 0x80000000U); return box32(r); }
    case OP_FSGNJX: { float32_t r = a; r.v = a.v ^ (b.v & 0x80000000U); return box32(r); }
    case OP_FEQ: return f32_eq(a, b);
    case OP_FLT: return f32_lt(a, b);
    case OP_FLE: return f32_le(a, b);
    case OP_FCLASS: return classify(a.v, 8, 23);
    case OP_FCVT_W_F: return sext32((uint32_t)f32_to_i32(a, softfloat_roundingMode, true));
    case OP_FCVT_WU_F: return sext32(f32_to_ui32(a, softfloat_roundingMode, true));
    case OP_FCVT_L_F: return (uint64_t)f32_to_i64(a, softfloat_roundingMode, true);
    case OP_FCVT_LU_F: return f32_to_ui64(a, softfloat_roundingMode, true);
    case OP_FCVT_F_W: return box32(i32_to_f32((int32_t)ra));
    case OP_FCVT_F_WU: return box32(ui32_to_f32((uint32_t)ra));
    case OP_FCVT_F_L: return box32(i64_to_f32((int64_t)ra));
    case OP_FCVT_F_LU: return box32(ui64_to_f32(ra));
    case OP_FCVT_F_F: return box32(f64_to_f32(f64(ra)));
    case OP_FMV_X_F: return sext32((uint32_t)ra);
    case OP_FMV_F_X: return BOX | (uint32_t)ra;
  }
  return 0;
}

static uint64_t exec_d(int op, uint64_t ra, uint64_t rb, uint64_t rc) {
  float64_t a = f64(ra), b = f64(rb), c = f64(rc);
  float64_t na = a, nc = c;
  na.v ^= 0x8000000000000000ULL;
  nc.v ^= 0x8000000000000000ULL;
  const uint64_t S = 0x8000000000000000ULL;
  switch (op) {
    case OP_FADD: return f64_add(a, b).v;
    case OP_FSUB: return f64_sub(a, b).v;
    case OP_FMUL: return f64_mul(a, b).v;
    case OP_FDIV: return f64_div(a, b).v;
    case OP_FSQRT: return f64_sqrt(a).v;
    case OP_FMADD: return f64_mulAdd(a, b, c).v;
    case OP_FMSUB: return f64_mulAdd(a, b, nc).v;
    case OP_FNMSUB: return f64_mulAdd(na, b, c).v;
    case OP_FNMADD: return f64_mulAdd(na, b, nc).v;
    case OP_FMIN:
    case OP_FMAX: {
      int less = f64_lt_quiet(a, b) || (f64_eq(a, b) && (a.v & S));
      float64_t r;
      if (isnan64(a) && isnan64(b)) r.v = QNAN64;
      else if (isnan64(a)) r = b;
      else if (isnan64(b)) r = a;
      else r = ((op == OP_FMIN) == (less != 0)) ? a : b;
      if (f64_isSignalingNaN(a) || f64_isSignalingNaN(b))
        softfloat_exceptionFlags |= softfloat_flag_invalid;
      return r.v;
    }
    case OP_FSGNJ: return (a.v & ~S) | (b.v & S);
    case OP_FSGNJN: return (a.v & ~S) | (~b.v & S);
    case OP_FSGNJX: return a.v ^ (b.v & S);
    case OP_FEQ: return f64_eq(a, b);
    case OP_FLT: return f64_lt(a, b);
    case OP_FLE: return f64_le(a, b);
    case OP_FCLASS: return classify(a.v, 11, 52);
    case OP_FCVT_W_F: return sext32((uint32_t)f64_to_i32(a, softfloat_roundingMode, true));
    case OP_FCVT_WU_F: return sext32(f64_to_ui32(a, softfloat_roundingMode, true));
    case OP_FCVT_L_F: return (uint64_t)f64_to_i64(a, softfloat_roundingMode, true);
    case OP_FCVT_LU_F: return f64_to_ui64(a, softfloat_roundingMode, true);
    case OP_FCVT_F_W: return i32_to_f64((int32_t)ra).v;
    case OP_FCVT_F_WU: return ui32_to_f64((uint32_t)ra).v;
    case OP_FCVT_F_L: return i64_to_f64((int64_t)ra).v;
    case OP_FCVT_F_LU: return ui64_to_f64(ra).v;
    case OP_FCVT_F_F: return f32_to_f64(f32(ra)).v;
    case OP_FMV_X_F: return ra;
    case OP_FMV_F_X: return ra;
  }
  return 0;
}

int main(void) {
  int op, fmt, rm;
  uint64_t a, b, c;
  softfloat_detectTininess = softfloat_tininess_afterRounding;
  while (scanf("%d %d %d %" SCNx64 " %" SCNx64 " %" SCNx64, &op, &fmt, &rm, &a, &b, &c) == 6) {
    softfloat_roundingMode = (uint_fast8_t)rm;
    softfloat_exceptionFlags = 0;
    uint64_t r = fmt ? exec_d(op, a, b, c) : exec_s(op, a, b, c);
    printf("%016" PRIx64 " %02x\n", r, softfloat_exceptionFlags & 0x1F);
  }
  return 0;
}
