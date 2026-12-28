# Security & Flight Safety Policy

> **Status: Experimental.** BLOODFLIGHT is research and development software. It is **not** approved, certified, or validated for real-world flight.

## Reporting a Vulnerability or Safety Defect

If you discover a security vulnerability, memory-safety defect, undefined behavior, compiler miscompilation affecting flight logic, or a safety-supervisor bypass:

1. **Do not** disclose exploit details or unsafe flight-output triggers in a public issue before maintainers can assess the risk.
2. Open a **private security advisory** via the repository's GitHub Security tab once published (or contact the maintainers privately through the project's documented security contact).
3. Include:
   - Affected commit hash, Blood toolchain version, and target (`host`, `wasm`, or embedded target).
   - Minimal reproduction steps or failing verification test.
   - Expected invariant vs. observed behavior.
   - Whether the issue can enable unintended actuator output, bypass arming/failsafe checks, or cause silent numerical corruption.

## Scope & Known Limitations

- The upstream **Blood** compiler is pre-alpha and documents known gaps in its ownership checker. Compiler defects affecting BLOODFLIGHT invariants should be reproduced minimally and reported both here and upstream to `anomalyco/blood` as appropriate.
- **No hardware output** is enabled in BF-001. Any future PR enabling real actuator output requires independent review, explicit safety-supervisor gating, hardware-in-the-loop (HIL) evidence, and documented physical bench-test precautions (propellers removed).
- Never bench-test experimental firmware with propellers attached.

## Supported Versions

Only the latest commit on the default branch is actively tracked during the experimental pre-release phase (`0.x` / BF-001..BF-008).
