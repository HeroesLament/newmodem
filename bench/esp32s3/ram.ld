/* Everything in internal memory, so that the boot loader can start it without
 * touching flash. The code and data windows show the same memory: 0x40378000
 * is 0x3fc88000. The boot loader keeps its own data from 0x3fcd7e00 up, so
 * nothing to be loaded may go there. Once the program runs it may use that
 * memory too, up to 0x3fce9710, where the data of the ROM's handlers is. */
ENTRY(_start)

/* Copying and filling as the firmware does them, by the routines in ROM. The
 * compiler's own go a byte at a time, which would make everything else look
 * slower than it is where it counts. */
memset = 0x400011e8;
memcpy = 0x400011f4;
memmove = 0x40001200;
memcmp = 0x4000120c;

MEMORY {
  code (rx)  : ORIGIN = 0x40378000, LENGTH = 104K
  data (rwx) : ORIGIN = 0x3fca2000, LENGTH = 284K
}

SECTIONS {
  .text : ALIGN(4) {
    /* Constants have to come before the code that loads them. */
    *(.start.literal .literal .literal.*)
    KEEP(*(.start))
    *(.text .text.* .rwtext .rwtext.*)
    . = ALIGN(4);
  } >code
  .data : ALIGN(16) {
    *(.rodata .rodata.* .data .data.*)
    . = ALIGN(16);
  } >data
  .bss (NOLOAD) : ALIGN(16) {
    _bss_start = .;
    *(.bss .bss.* COMMON)
    . = ALIGN(16);
    _bss_end = .;
  } >data
  .stack (NOLOAD) : ALIGN(16) {
    /* What is left. */
    . = ORIGIN(data) + LENGTH(data) - 16;
    _stack_top = .;
  } >data
  ASSERT(_stack_top - _bss_end >= 64K, "too little room for the stack")
  ASSERT(_bss_start <= 0x3fcd7e00, "loads over the boot loader")
  /DISCARD/ : { *(.eh_frame .eh_frame_hdr .xtensa.info .comment) }
}
