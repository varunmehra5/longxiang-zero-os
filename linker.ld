/*
 * Clean-room linker script for MindMotion MM32SPIN05PF (ARM Cortex-M0)
 * Memory map derived from silicon hardware proof:
 *   FLASH : 32 KB @ 0x08000000
 *   SRAM  :  4 KB @ 0x20000000
 *   Stack :  1 KB guaranteed reserve at top of SRAM (0x20000C00..0x20001000)
 */

ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 32K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 4K
}

_estack            = ORIGIN(RAM) + LENGTH(RAM); /* 0x20001000 */
_min_stack_size    = 1024;                      /* 1 KB hard stack guard */
_stack_guard_start = _estack - _min_stack_size; /* 0x20000C00 */

SECTIONS
{
    /* Vector table at 0x08000000 */
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } > FLASH

    /* Executable code and read-only constants */
    .text :
    {
        . = ALIGN(4);
        *(.text)
        *(.text*)
        *(.rodata)
        *(.rodata*)
        . = ALIGN(4);
        _etext = .;
    } > FLASH

    /* Load address in Flash for initialized static data */
    _sidata = LOADADDR(.data);

    /* Initialized static data copied to SRAM by Reset_Handler */
    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data)
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT> FLASH

    /* Zero-initialized static data cleared by Reset_Handler */
    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        *(.bss)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM

    /* Enforce 1 KB stack guard at link time without inflating .bss metrics */
    ASSERT(_ebss <= _stack_guard_start,
           "LINK ERROR: SRAM static usage exceeds 3 KB (1 KB stack guard violated)")

    /* Enforce Flash limit including .data initializers */
    ASSERT((LOADADDR(.data) + SIZEOF(.data)) <= (ORIGIN(FLASH) + LENGTH(FLASH)),
           "LINK ERROR: Flash image exceeds 32 KB")

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment)
        *(.note.*)
    }
}
