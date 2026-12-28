# Embedded Support — Track B (`BF-001` Feasibility, `BF-007` Port)

Target reference: **STM32H743 (ARM Cortex-M7, e.g., Nucleo-H743ZI2)** with **Apache NuttX RTOS** architecture.

Any temporary C or assembly boundary under `hal/`, `startup/`, `linker/`, `runtime/`, or `targets/stm32h7/` must remain isolated, explicitly documented, and progressively eliminated where feasible.

See `docs/CORTEX_M_FEASIBILITY.md` (BF-001 deliverable) for the current compiler/runtime analysis.
