/* STM32H723VGTx GCC Linker Script
 * Matches MDK-ARM/H723_LMPC.sct memory placement:
 *   - Code & const tables in internal Flash (0x08000000, 1024 KB)
 *   - Fast RW data, BSS, hot ADMM matrices & stack in zero-wait DTCM (0x20000000, 128 KB)
 *   - DMA1 buffers (.led_dma, .sbus_dma) and startup trace (.bss.lmpc_startup_trace) in AXI SRAM (0x24000000, 320 KB)
 */

ENTRY(Reset_Handler)

_estack = ORIGIN(DTCMRAM) + LENGTH(DTCMRAM);

_Min_Heap_Size  = 0x0400;
_Min_Stack_Size = 0x1000;

MEMORY
{
    FLASH   (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
    DTCMRAM (xrw) : ORIGIN = 0x20000000, LENGTH = 128K
    AXISRAM (xrw) : ORIGIN = 0x24000000, LENGTH = 320K
}

SECTIONS
{
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } >FLASH

    .text :
    {
        . = ALIGN(4);
        *(.text)
        *(.text*)
        *(.glue_7)
        *(.glue_7t)
        *(.eh_frame)
        KEEP(*(.init))
        KEEP(*(.fini))
        . = ALIGN(4);
        _etext = .;
    } >FLASH

    .rodata :
    {
        . = ALIGN(4);
        *(.rodata)
        *(.rodata*)
        . = ALIGN(4);
    } >FLASH

    .ARM.extab :
    {
        . = ALIGN(4);
        *(.ARM.extab* .gnu.linkonce.armextab.*)
        . = ALIGN(4);
    } >FLASH

    .ARM :
    {
        . = ALIGN(4);
        __exidx_start = .;
        *(.ARM.exidx*)
        __exidx_end = .;
        . = ALIGN(4);
    } >FLASH

    .preinit_array :
    {
        . = ALIGN(4);
        PROVIDE_HIDDEN(__preinit_array_start = .);
        KEEP(*(.preinit_array*))
        PROVIDE_HIDDEN(__preinit_array_end = .);
        . = ALIGN(4);
    } >FLASH

    .init_array :
    {
        . = ALIGN(4);
        PROVIDE_HIDDEN(__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array*))
        PROVIDE_HIDDEN(__init_array_end = .);
        . = ALIGN(4);
    } >FLASH

    .fini_array :
    {
        . = ALIGN(4);
        PROVIDE_HIDDEN(__fini_array_start = .);
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array*))
        PROVIDE_HIDDEN(__fini_array_end = .);
        . = ALIGN(4);
    } >FLASH

    _sidata = LOADADDR(.data);

    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data)
        *(.data*)
        *(.RamFunc)
        *(.RamFunc*)
        . = ALIGN(4);
        _edata = .;
    } >DTCMRAM AT> FLASH

    /* Dedicated DMA1-accessible buffers and 32 KB startup trace in AXI SRAM */
    .led_dma 0x24000000 (NOLOAD) :
    {
        . = ALIGN(32);
        _saxi_bss = .;
        *(.led_dma)
        *(.led_dma*)
        . = ALIGN(32);
    } >AXISRAM

    .sbus_dma 0x24000400 (NOLOAD) :
    {
        . = ALIGN(32);
        *(.sbus_dma)
        *(.sbus_dma*)
        . = ALIGN(32);
    } >AXISRAM

    .lmpc_startup_trace 0x24000800 (NOLOAD) :
    {
        . = ALIGN(32);
        *(.bss.lmpc_startup_trace)
        *(.bss.lmpc_startup_trace*)
        . = ALIGN(32);
        _eaxi_bss = .;
    } >AXISRAM

    .bss :
    {
        . = ALIGN(4);
        _sbss = .;
        __bss_start__ = _sbss;
        *(.bss)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
        __bss_end__ = _ebss;
    } >DTCMRAM

    ._user_heap_stack :
    {
        . = ALIGN(8);
        PROVIDE(end = .);
        PROVIDE(_end = .);
        . = . + _Min_Heap_Size;
        . = . + _Min_Stack_Size;
        . = ALIGN(8);
    } >DTCMRAM

    .ARM.attributes 0 : { *(.ARM.attributes) }
}
