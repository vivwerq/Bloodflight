# ARM Cortex-M7 Compilation & Runtime Feasibility Report (BF-001)

> **Executive Verdict: NOT YET POSSIBLE out of the box — but architecturally tractable.**
>
> Blood (`anomalyco/blood`, inspected at commit `a32e09a` / release line `v0.0.25`) **cannot** natively compile and link STM32H743 (`thumbv7em-none-eabihf`) firmware today. However, because Blood emits LLVM IR, already supports 32-bit pointers (`PtrWidth.B32`), includes a zero-libc freestanding 32-bit runtime emitter, and implements `std.math` in pure Blood with zero `libm` dependency, adding a bare-metal / NuttX Cortex-M7 target is a bounded compiler + runtime engineering task rather than a language rewrite.

---

## 1. Confirmed Track B Reference Target

- **MCU:** STM32H743 (ARM Cortex-M7, Thumb-2 `armv7e-m`, FPv5-D16 double-precision hardware FPU, up to 480 MHz, TCM RAM)
- **Reference board:** STM32 Nucleo-H743ZI2 (development reference only, not a flight controller)
- **RTOS architecture:** Apache NuttX RTOS (PX4-style separation between drivers, middleware, estimation, control, and actuators)
- **Target LLVM triple:** `thumbv7em-none-eabihf` (hard-float EABI, 32-bit pointers, little-endian, ELF)

---

## 2. Ground-Truth Findings in `anomalyco/blood` (`a32e09a`)

### 2.1 Closed Target Table (Blocker #1)

In `compiler/codegen/target_profile.blood` (mirrored in `docs/targets.md`):

- `TargetArch` is a closed enum containing only:
  - `Aarch64`
  - `X86_64`
  - `Wasm32`
- `LlvmTarget` lists 18 machine profiles (`TARGET_PROFILES`) and `TargetSpec` covers 20 concrete targets (macOS, Apple app slices, Linux glibc/musl, Windows x64/arm64, Android arm64, `wasm32-unknown-unknown`, `wasm32-wasip1`).
- `triple_arch_named` only accepts `aarch64`/`arm64`, `x86_64`/`amd64`, and `wasm32`. Any `thumbv7em-none-eabihf` or `arm-none-eabi` triple is rejected by `parse_triple_checked`.

### 2.2 Calling Convention / ABI Layer (Blocker #2)

In `compiler/codegen/abi.blood`:

- `CAbi` is a closed enum with only four variants: `Aapcs64`, `SysV64`, `Win64`, `Wasm32`.
- `c_abi_ptr` maps `Wasm32` to `PtrWidth.B32` and all other variants to `PtrWidth.B64`.
- Missing: **32-bit ARM AAPCS / AAPCS-VFP (`eabihf`)**, covering:
  - 4-byte pointers (`PtrWidth.B32`)
  - 8-byte alignment of `i64`/`f64` stack arguments and struct layout rules
  - VFPv5-D16 floating-point register passing (`s0`–`s15` / `d0`–`d7`) and homogeneous floating-point aggregates (HFAs)
  - Narrow-integer sign/zero extension rules for C interop with NuttX / HAL headers

### 2.3 LLVM `target datalayout` & Attributes (Blocker #3)

In `compiler/llvm/ir.blood` (`shard_layout`):

- `shard_layout(target: LlvmTarget)` exhaustively matches the 18 existing targets.
- Missing: the ARM Cortex-M7 ELF `target datalayout` (and `-mcpu=cortex-m7` / FPv5-D16 target feature attributes, e.g., `+fp-armv8d16sp` or LLVM's canonical `cortex-m7` feature set).
- Good news: **host LLVM already supports Cortex-M7.** On this Linux development host, `/usr/lib/llvm-21/bin/llc --version` (Debian LLVM 21.1.8) registers both `arm` and `thumb` targets.

### 2.4 Freestanding Runtime & Memory Model (Partially Ready — Key Gaps Remain)

Positive finding in `compiler/llvm/runtime/freestanding.blood`:

- Blood already ships `freestanding_rt_ir(rt, target, pages)`, a **zero-import, zero-libc 32-bit LLVM IR runtime emitter** parameterized by a `FreestandingPageSource`.
- It already provides boundary-tag allocation (`blood_alloc`/`blood_free`), structured `@__blood_last_trap` reporting ending in `@llvm.trap()`, `RtSys` stubs, and 32-bit-safe `RT_SIGS` definitions.
- Blood's `std.math` (`std/math.blood`) implements `sin`, `cos`, `tan`, `asin`, `acos`, `atan`, `atan2`, `hypot`, `exp`, `ln`, `pow`, etc. **in pure Blood with zero `needs` and zero `libm` dependency** (only IEEE-754 `floor`/`ceil`/`trunc` lower to rounding intrinsics).
- `compiler/llvm/runtime/wasm_math.blood` already emits freestanding `fma`, `fmaf`, `fmod`, `fmodf`, and 128-bit integer shift/div/rem libcalls (`__ashlti3`, `__udivti3`, etc.).

Remaining runtime gaps for Cortex-M7 / NuttX:

1. **Allocator & Heap Backing:** `freestanding_rt_ir` assumes a Wasm-style growable linear memory page source (`grow_to_blocks`, rejecting `%end64 > 4294967280`). On STM32H743/NuttX, a no-heap flight loop should avoid allocations altogether, and any runtime initialization must plug in either a static fixed-size arena (`DTCM`/`AXI SRAM`) or an explicit NuttX/no-op page source that fails closed on OOM.
2. **Thread-Local Storage (`TLS`):** `compiler/llvm/runtime/sigs.blood` (`rt_tls_model`) emits `thread_local(initialexec)` for ELF `Program`/`HostExport` modes and `thread_local` for `Library`/`Shared`/`Resident` and Wasm. On Cortex-M7 bare-metal there is no OS TLS segment (single-context globals or interrupt-safe per-core slots are required), and on NuttX TLS behavior depends on `CONFIG_TLS_*` and task/pthread configuration.
3. **Unwind / `setjmp` / `longjmp`:** `compiler/llvm/runtime/libc.blood` models `setjmp`/`longjmp` for unwinding/traps on native hosts. On flight-critical Cortex-M7 firmware, panics/traps must lower to a deterministic fault handler (entering fail-closed safe output inhibit, recording a crash dump / fault code, and halting or watchdog-resetting—never silent recovery).
4. **Atomics & 64-bit Exclusives:** Cortex-M7 (`armv7e-m`) has 32-bit `LDREX`/`STREX` (no 64-bit `LDREXD`/`STREXD` hardware atomic instructions and no LSE atomics). Any `Atomic<u64>` or atomic RC (`Shared<T>`, `Channel<T>`) emitted by Blood must be audited for `__atomic_*` / critical-section lowering on ARMv7E-M.
5. **Alignment & Flash/TCM Placement:** `freestanding.blood` currently emits `@__blood_buf_empty` with `align 64` (wasting SRAM/flash padding if multiplied across symbols) and omits bare-metal vector-table/linker-section placement hooks (`.isr_vector`, `.itcm`, `.dtcm`, `.rodata` flash placement).
6. **Pre-alpha Ownership Checker Caveat:** Upstream `.github/SECURITY.md` explicitly warns that the ownership checker still accepts some unsafe programs and that `requires`/`ensures` are runtime checks, not static proofs.

### 2.5 C/Assembly Boundary Requirements (NuttX + STM32H743)

When Track B advances to BF-007 on STM32H743 + Apache NuttX, Blood's own linker/driver also lacks a `thumbv7em-none-eabihf` driver (`arm-none-eabi-gcc` / `clang --target=thumbv7em-none-eabihf` + `ld.lld` / NuttX build system integration).

The initial **temporary, isolated** boundary under `embedded/` will cover only:

| Component | Temporary Boundary | Elimination Path |
| --- | --- | --- |
| Startup & vector table | NuttX STM32H7 BSP startup / linker script | Managed by NuttX platform layer |
| Clock tree, MPU, caches, DMA, SPI/I2C/UART/TIM | NuttX drivers (`drivers/sensors/`, PWM/DShot) | Expose narrow capability structs to Blood core |
| Trap / fault handler | Thin C/asm hook forwarding to `output_inhibit` + crash record | Progressive Blood handler once target exists |
| Core runtime (`rt.ll` shim / TLS / 64-bit atomics) | Minimal Cortex-M7 runtime shim | Upstream into `compiler/llvm/runtime/` |

---

## 3. Concrete Compiler & Runtime Work Required for Track B

To compile Track A (`bloodflight.core.*`) natively for `thumbv7em-none-eabihf` as an object / static archive linked into NuttX:

1. **Add `TargetArch.ThumbV7em` (or `Arm32`), `LlvmTarget.Thumbv7emNoneEabihf`, and `TargetSpec` entry** in `compiler/codegen/target_profile.blood`, plus triple parsing for `thumbv7em-none-eabihf` (and optionally `thumbv7em-none-eabi`).
2. **Add `CAbi.Aapcs32` (hard-float VFPv5-D16)** in `compiler/codegen/abi.blood` with `PtrWidth.B32`, proper 8-byte `i64`/`f64` stack alignment, and HFA classification.
3. **Add `shard_layout` & CPU feature strings** in `compiler/llvm/ir.blood` for `thumbv7em-none-eabihf` (`-mcpu=cortex-m7`, hardware double-precision FPU `fpv5-d16`).
4. **Generalize `freestanding_rt_ir`** beyond Wasm-only page growth to support a **fixed-arena / no-heap profile** (ideal for deterministic flight loops) and configurable **TLS lowering** (no-TLS bare-metal single-thread vs NuttX TLS).
5. **Audit `compiler/llvm/` for 64-bit atomics, `i128` libcalls, and stack usage**, ensuring flight-critical code emits zero unexpected `libcall` traps or large stack frames.
6. **Add a `staticlib` / `obj` cross-link path** targeting `arm-none-eabi` / `ld.lld` compatible with Apache NuttX's Kconfig/CMake/Make app build.
7. **Run hardware-in-the-loop (HIL) validation** on STM32 Nucleo-H743ZI2 before enabling any real actuator output.

---

## 4. Empirical LLVM 21.1.8 Lowering Spike (Executed in BF-001)

Using the verified `blood 0.0.25` toolchain and host Debian LLVM `21.1.8` (`llc`), we emitted a host-free 32-bit IR snapshot (`blood build --emit ir --target wasm32-unknown`, producing 27 shards) for a minimal pure-Blood quaternion-norm function (`quat_w_norm(w, x, y, z) -> f64`), rewrote the header `target datalayout`, `target triple`, and `target-cpu` on scratch copies only, and invoked:

```sh
llc -mtriple=thumbv7em-none-eabihf -mcpu=cortex-m7 -O2 ...
```

### Results

1. **User math shard (`0022-shard_0.ll`) lowered cleanly to Cortex-M7 Thumb-2 + FPv5-D16:**
   - Generated hardware double-precision instructions: `vmul.f64`, `vmla.f64`, `vsqrt.f64`, `vcmp.f64`, `vdiv.f64`, `vseleq.f64`, returning cleanly via `bx lr`.
   - **Code-size/header observations:** emitted functions carry `align 64` (excessive flash/I-cache padding for Cortex-M7 compared to 4- or 8-byte alignment), and the shard header still emits unused libc declarations (`malloc`, `free`, `posix_memalign`, `printf`, `dprintf`, `dup2`, `fflush`, `strtod`, `strtoll`, `strtoull`, `_exit`).
   - Also note this diagnostic spike only tested rewriting the IR header on `fastcc` pure math — it does **not** prove C-ABI interoperability, `std` linking, TLS, atomics, or bootability.
2. **Runtime shard (`0021-rt.ll`) failed immediately as expected:**
   ```text
   LLVM ERROR: Cannot select: intrinsic %llvm.wasm.memory.size
   in function '@__blood_wasm_grow_to'
   ```
   This empirically confirms Blocker #4: the current freestanding 32-bit runtime emitter still binds directly to Wasm linear-memory growth intrinsics (`FreestandingPageSource`) and must be decoupled into a static-arena / no-heap Cortex-M7 runtime profile.

---

## 5. What Is Validated Today (BF-001)

- All Track A modules and tests pass on Linux with `blood 0.0.25` (`blood check`, `blood test`, `blood test --engine native` on non-tape tests, 64-seed `std.Tape` property test, and `blood lint` with zero errors/warnings).
- `package.blood` sets `caps: []` so Track A cannot touch OS clocks, filesystem, network, stdio, or FFI.
- Core data structures use fixed-size inline arrays (`ImuRingBuffer`: 32 `ImuSample` slots, non-`Copy` 2,592 bytes) and hot-path verification enforces `@budget(max_heap_allocs: 0)`.
- `blood lint` noted two `advice` items (`large_copy_struct` on `Matrix3` at 72 B and `ImuSample` at 80 B), tracked for future Cortex-M7 stack-budget tightening.
