/* Minimal <string.h> for the riscv-tests env/v kernel (third_party/riscv-tests/env/v):
   the bare-metal CI toolchain ships no libc headers. The functions themselves are
   defined by env/v/string.c. */
#ifndef VORTEX_RVTEST_STRING_H
#define VORTEX_RVTEST_STRING_H
#include <stddef.h>
void *memcpy(void *dest, const void *src, size_t len);
void *memset(void *dest, int byte, size_t len);
int memcmp(const void *s1, const void *s2, size_t n);
size_t strlen(const char *s);
int strcmp(const char *s1, const char *s2);
char *strcpy(char *dest, const char *src);
#endif
