ENTRY(ResetISR)
MEMORY {
    FLASH (rx) : ORIGIN = 0x00000000, LENGTH = 256K
    SRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 32K
}
_stack_top = ORIGIN(SRAM) + LENGTH(SRAM);
_stack_limit = _stack_top - 8K;
SECTIONS {
    .text : {
        KEEP(*(.isr_vector))
        *(.text*) *(.rodata*)
        . = ALIGN(4);
    } > FLASH
    .ARM.extab : { *(.ARM.extab*) } > FLASH
    .ARM.exidx : {
        __exidx_start = .;
        *(.ARM.exidx*)
        __exidx_end = .;
    } > FLASH
    .data : {
        . = ALIGN(4); _data = .;
        *(.data*)
        . = ALIGN(4); _edata = .;
    } > SRAM AT > FLASH
    _data_load = LOADADDR(.data);
    .bss (NOLOAD) : {
        . = ALIGN(4); _bss = .;
        *(.bss*) *(COMMON)
        . = ALIGN(8); _ebss = .;
    } > SRAM
    end = _ebss; _end = _ebss;
    ASSERT(_ebss <= _stack_limit, "SRAM exceeds reserved stack")
}
