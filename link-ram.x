/* RP2040 Run-From-RAM linker script compatible with embassy-boot-rp.
 *
 * FLASH (0x10008000) holds:
 *   1. `.flash_boot` (256 B): [initial SP, _flash_ram_boot | 1] + copy trampoline
 *   2. LMA payloads for `.vector_table`, `.text`, `.rodata`, `.data`
 *
 * At boot, `_flash_ram_boot` copies the entire RAM image from FLASH to SRAM (0x20000000),
 * points SCB.VTOR at 0x20000000, and jumps to Reset() in SRAM so 100% of vectors, code,
 * constants, and data execute from SRAM with zero XIP accesses.
 */

INCLUDE memory.x
INCLUDE device.x

EXTERN(__RESET_VECTOR);
EXTERN(Reset);
ENTRY(Reset);

EXTERN(_flash_ram_boot);
EXTERN(__EXCEPTIONS);
EXTERN(DefaultHandler);

PROVIDE(NonMaskableInt = DefaultHandler);
EXTERN(HardFaultTrampoline);
PROVIDE(MemoryManagement = DefaultHandler);
PROVIDE(BusFault = DefaultHandler);
PROVIDE(UsageFault = DefaultHandler);
PROVIDE(SecureFault = DefaultHandler);
PROVIDE(SVCall = DefaultHandler);
PROVIDE(DebugMonitor = DefaultHandler);
PROVIDE(PendSV = DefaultHandler);
PROVIDE(SysTick = DefaultHandler);

PROVIDE(DefaultHandler = DefaultHandler_);
PROVIDE(HardFault = HardFault_);

EXTERN(__INTERRUPTS);
PROVIDE(__pre_init = DefaultPreInit);

SECTIONS
{
  PROVIDE(_ram_start = ORIGIN(RAM));
  PROVIDE(_ram_end = ORIGIN(RAM) + LENGTH(RAM));
  PROVIDE(_stack_start = _ram_end);

  /* Boot header + tiny copy trampoline in FLASH at active partition start (0x10008000). */
  .flash_boot ORIGIN(FLASH) : ALIGN(4)
  {
    __sflash_boot = .;
    LONG(_stack_start & 0xFFFFFFF8);
    LONG(_flash_ram_boot | 1);
    KEEP(*(.flash_boot .flash_boot.*));
    . = ALIGN(256);
    __eflash_boot = .;
  } > FLASH

  /* Vector table in SRAM (256-byte aligned for Cortex-M0+ VTOR). */
  .vector_table ORIGIN(RAM) : ALIGN(256)
  {
    __vector_table = .;
    __sram_vma = .;
    LONG(_stack_start & 0xFFFFFFF8);
    KEEP(*(.vector_table.reset_vector));
    __exceptions = .;
    KEEP(*(.vector_table.exceptions));
    __eexceptions = .;
    KEEP(*(.vector_table.interrupts));
    . = ALIGN(4);
  } > RAM AT>FLASH

  __sram_lma = LOADADDR(.vector_table);

  PROVIDE(_stext = ALIGN(ADDR(.vector_table) + SIZEOF(.vector_table), ALIGNOF(.text)));

  .text _stext :
  {
    __stext = .;
    *(.Reset);
    *(.text .text.*);
    *(.HardFaultTrampoline);
    *(.HardFault.*);
    . = ALIGN(4);
    __etext = .;
  } > RAM AT>FLASH

  .rodata : ALIGN(4)
  {
    . = ALIGN(4);
    __srodata = .;
    *(.rodata .rodata.*);
    . = ALIGN(4);
    __erodata = .;
  } > RAM AT>FLASH

  .data : ALIGN(4)
  {
    . = ALIGN(4);
    __sdata = .;
    *(.data .data.*);
    . = ALIGN(4);
  } > RAM AT>FLASH

  . = ALIGN(4);
  __edata = .;
  __eram_vma = .;
  __sidata = LOADADDR(.data);

  .gnu.sgstubs : ALIGN(32)
  {
    . = ALIGN(32);
    __veneer_base = .;
    *(.gnu.sgstubs*);
    . = ALIGN(32);
  } > RAM AT>FLASH
  . = ALIGN(32);
  __veneer_limit = .;

  .bss (NOLOAD) : ALIGN(4)
  {
    . = ALIGN(4);
    __sbss = .;
    *(.bss .bss.*);
    *(COMMON);
    . = ALIGN(4);
  } > RAM
  . = ALIGN(4);
  __ebss = .;

  .uninit (NOLOAD) : ALIGN(4)
  {
    . = ALIGN(4);
    __suninit = .;
    *(.uninit .uninit.*);
    . = ALIGN(4);
    __euninit = .;
  } > RAM

  . = ALIGN(4);
  PROVIDE(__sheap = .);
  PROVIDE(_stack_end = .);

  .got (NOLOAD) :
  {
    KEEP(*(.got .got.*));
  }

  /DISCARD/ :
  {
    *(.ARM.exidx);
    *(.ARM.exidx.*);
    *(.ARM.extab.*);
  }
}

ASSERT(ORIGIN(FLASH) % 4 == 0, "FLASH origin must be 4-byte aligned");
ASSERT(ORIGIN(RAM) % 256 == 0, "RAM origin must be 256-byte aligned");
ASSERT(__sram_lma % 256 == 0, "RAM image LMA must be 256-byte aligned");
ASSERT((LOADADDR(.text) - __sram_lma) == (ADDR(.text) - __sram_vma), "VMA/LMA offset mismatch in .text");
ASSERT((LOADADDR(.rodata) - __sram_lma) == (ADDR(.rodata) - __sram_vma), "VMA/LMA offset mismatch in .rodata");
ASSERT((LOADADDR(.data) - __sram_lma) == (ADDR(.data) - __sram_vma), "VMA/LMA offset mismatch in .data");
ASSERT(_stack_start % 8 == 0, "stack start must be 8-byte aligned");
ASSERT(_stack_end % 4 == 0, "stack end must be 4-byte aligned");
ASSERT(_stack_start - _stack_end >= 16384, "insufficient stack space left in RAM");
ASSERT(__exceptions == ADDR(.vector_table) + 0x8, "reset vector missing");
ASSERT(__eexceptions == ADDR(.vector_table) + 0x40, "exception vectors missing");
ASSERT(SIZEOF(.vector_table) > 0x40, "interrupt vectors missing");
ASSERT(SIZEOF(.got) == 0, ".got section not supported");
