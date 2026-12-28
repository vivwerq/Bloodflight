/*
 * EXPERIMENTAL MEMORY MAP — NOT BOOTABLE / PENDING NUTTX & BLOOD CORTEX-M7 TARGET
 *
 * Target: STM32H743ZIT6 (Nucleo-H743ZI2 reference board)
 *   - FLASH:    2048 KB @ 0x08000000
 *   - ITCM RAM:   64 KB @ 0x00000000  (hot 1 kHz control loop instructions, zero wait state)
 *   - DTCM RAM:  128 KB @ 0x20000000  (deterministic state, ring buffers, stack; no DMA coherency issues)
 *   - AXI SRAM:  512 KB @ 0x24000000  (DMA buffers, telemetry, NuttX heap outside control loop)
 *
 * Under Apache NuttX, NuttX owns the primary linker script and vector table.
 * This file documents the intended BLOODFLIGHT section placement rules once
 * `thumbv7em-none-eabihf` code generation exists in `anomalyco/blood`.
 */

MEMORY
{
    ITCM   (rx)  : ORIGIN = 0x00000000, LENGTH =   64K
    FLASH  (rx)  : ORIGIN = 0x08000000, LENGTH = 2048K
    DTCM   (rwx) : ORIGIN = 0x20000000, LENGTH =  128K
    AXISRAM(rwx) : ORIGIN = 0x24000000, LENGTH =  512K
}

/* Zero dynamic heap reserved for the flight-control core domain. */
_bf_core_heap_size = 0;
_bf_core_stack_size = 16K;

SECTIONS
{
    .bf_text_fast : ALIGN(8)
    {
        *(.bf_fast_loop .bf_fast_loop.*)
    } > ITCM AT > FLASH

    .bf_state_dtcm (NOLOAD) : ALIGN(8)
    {
        *(.bf_core_state .bf_core_state.*)
    } > DTCM

    .bf_dma_axisram (NOLOAD) : ALIGN(32)
    {
        *(.bf_dma_buf .bf_dma_buf.*)
    } > AXISRAM
}
