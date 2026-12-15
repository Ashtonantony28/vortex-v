/* Directed PRIV=1 tests (ADR 0018): code at the reset pc, tohost at 0x8000_1000 like
   riscv-tests; page tables and test pages live above the image (see priv_test.h). */
OUTPUT_ARCH( "riscv" )
ENTRY(_start)
SECTIONS
{
  . = 0x80000000;
  .text.init : { *(.text.init) }
  . = 0x80001000;
  .tohost : { *(.tohost) }
  . = ALIGN(0x1000);
  .text : { *(.text) }
  . = ALIGN(0x1000);
  .data : { *(.data) }
  .bss : { *(.bss) }
  _end = .;
}
