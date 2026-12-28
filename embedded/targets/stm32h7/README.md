# STM32H743 / Nucleo-H743ZI2 Track B Integration Plan

> **Status: Experimental / Non-Bootable.** No Blood firmware currently builds or boots on STM32H743. See [docs/CORTEX_M_FEASIBILITY.md](../../../docs/CORTEX_M_FEASIBILITY.md) for verified compiler findings.

## Boundary Architecture (Apache NuttX + Blood Core)

```text
NuttX STM32H7 BSP / Drivers (C, temporary isolated boundary)
  ├── clocks, MPU, I/D-cache, DMA, SPI/I2C/UART/TIM
  ├── implements bf_hal_ops_t (embedded/hal/bf_hal_abi.h)
  └── fault / hardfault hook -> bf_hal_force_inhibit()

Blood Flight Core (staticlib / obj linked via thumbv7em-none-eabihf)
  └── pure Track A logic: validation -> calibration -> EKF/CF -> control -> safety gate
```

## Exact Compiler Patch Checklist (`anomalyco/blood`, inspected at `a32e09a`)

1. **`compiler/codegen/target_profile.blood`:** Add `TargetArch.ThumbV7em`, `LlvmTarget.Thumbv7emNoneEabihf`, and `TargetSpec` row; parse `thumbv7em-none-eabihf` in `parse_triple_checked`.
2. **`compiler/codegen/abi.blood`:** Add `CAbi.Aapcs32` (hard-float VFPv5-D16, `PtrWidth.B32`, 8-byte `i64`/`f64` stack alignment, HFA rules).
3. **`compiler/llvm/ir.blood`:** Add `shard_layout` entry `"e-m:e-p:32:32-Fi8-i64:64-v128:64:128-a:0:32-n32-S64"` and `-mcpu=cortex-m7` feature string; allow 4/8-byte function alignment instead of `align 64` to avoid Flash/I-cache waste.
4. **`compiler/llvm/runtime/freestanding.blood`:** Replace Wasm-only `@__blood_wasm_grow_to` / `llvm.wasm.memory.size` with a selectable **static-arena / no-heap** runtime profile (fail-closed trap on any allocation attempt when heap size is `0`).
5. **`compiler/llvm/runtime/sigs.blood`:** Support explicit **no-TLS** (single-context bare-metal) and NuttX-compatible TLS models.
6. **`compiler/llvm/runtime/libc.blood`:** Replace unused host libc declarations (`dprintf`, `dup2`, `printf`, `strtod`, `strtoll`, `_exit`) and route traps directly to a deterministic fail-closed fault callback (`bf_hal_force_inhibit`).
7. **Atomics & stack audit:** Verify ARMv7E-M `LDREX`/`STREX` lowering (no unsupported 64-bit hardware exclusives) and measure per-function stack usage on `dtcm`.

## Progressive Elimination Plan

| Phase | C / Asm Boundary | Blood Replacement |
| --- | --- | --- |
| Phase 1 (current) | `bf_hal_abi.h` + `bf_hal_stub.c` (host layout check only) | Track A complete on host |
| Phase 2 (BF-007a) | NuttX BSP + `bf_hal_ops_t` adapter calling Blood `staticlib` | Blood owns estimation, control, and safety |
| Phase 3 (BF-007b) | NuttX low-level register/DMA init only | Sensor parsing, scheduling glue, and fault reporting in Blood |
| Phase 4 (long-term) | Minimal startup/vector table as needed | Maximum Blood-first embedded ownership |
