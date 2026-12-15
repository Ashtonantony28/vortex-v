/* Minimal <ctype.h> for the riscv-tests env/v kernel (atol in env/v/string.c). */
#ifndef VORTEX_RVTEST_CTYPE_H
#define VORTEX_RVTEST_CTYPE_H
static inline int isspace(int c) { return c == ' ' || (c >= '\t' && c <= '\r'); }
static inline int isdigit(int c) { return c >= '0' && c <= '9'; }
#endif
