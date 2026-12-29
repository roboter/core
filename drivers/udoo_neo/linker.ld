ENTRY(Reset_Handler)

MEMORY
{
  DDR_M4 (rx)  : ORIGIN = 0x84000000, LENGTH = 7M
  TCML   (rwx) : ORIGIN = 0x1FFF8000, LENGTH = 32K
  TCMU   (rwx) : ORIGIN = 0x20000000, LENGTH = 32K
}

_estack = ORIGIN(TCMU) + LENGTH(TCMU);

SECTIONS
{
  .vectors :
  {
    . = ALIGN(4);
    KEEP(*(.vectors))
    *startup.o(.text* .rodata*)
    . = ALIGN(4);
  } > DDR_M4

  .text :
  {
    . = ALIGN(4);
    *(.text*)
    *(.rodata*)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
    _etext = .;
  } > DDR_M4

  .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > DDR_M4
  .ARM.exidx : {
    __exidx_start = .;
    *(.ARM.exidx* .gnu.linkonce.armexidx.*)
    __exidx_end = .;
  } > DDR_M4

  _sitcm = LOADADDR(.tcm_code);
  .tcm_code :
  {
    . = ALIGN(4);
    _stcm = .;
    *(.tcm_code*)
    . = ALIGN(4);
    _etcm = .;
  } > TCML AT > DDR_M4

  _sidata = LOADADDR(.data);
  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } > TCMU AT > DDR_M4

  .bss (NOLOAD) :
  {
    . = ALIGN(4);
    _sbss = .;
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    end = .;
    _end = .;
  } > TCMU
}
