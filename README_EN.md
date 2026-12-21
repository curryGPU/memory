# curryGPU/memory: Multi-Fidelity Event-Driven GPU & AI Accelerator Memory and Interconnect Timing Model

A zero-dependency, pure-Rust, multi-fidelity DRAM/HBM memory controller, superpage-aware physical address decoder, and host/coherent-interconnect (PCIe / CXL / C2C) deterministic event-driven timing simulation library and CLI explorer.

[中文](README.md) | **English**

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Version: v0.2.0](https://img.shields.io/badge/Version-v0.2.0-008080.svg)](VERSION)
[![Language: Pure Rust](https://img.shields.io/badge/Language-Pure%20Rust%20(Zero%20Deps)-DEA584.svg)](Cargo.toml)
[![JEDEC Standards: 10](https://img.shields.io/badge/JEDEC-HBM2--4%20%7C%20GDDR6--7%20%7C%20DDR5%20%7C%20LPDDR5%2FX-orange.svg)](crates/mem-model/)
[![Host Links: 5 Presets](https://img.shields.io/badge/Interconnect-PCIe%204--6%20%7C%20CXL%203.0%20%7C%20C2C-6f42c1.svg)](crates/mem-pcie/)

---

## Overview

As Tensor Core and SIMD throughput continues to outpace off-chip bandwidth scaling in modern GPUs and AI accelerators, end-to-end performance is increasingly governed by **memory channel utilization, L2 slice load balance, bank and row-buffer conflicts, read/write bus turnaround penalties, refresh hiding, and multi-GPU / host-interconnect latency**. Meanwhile, conventional cycle-by-cycle memory simulators—or hybrid models that repeatedly clone controller state to speculatively predict cache-fill timestamps—suffer severe performance degradation under high concurrency as subsequent arrivals invalidate earlier speculative schedules.

`curryGPU/memory` (`v0.2.0`) provides a **zero-dependency, pure-Rust (`std`-only), fixed-point deterministic** memory subsystem and host-link reference timing model designed to serve simultaneously as a fast direct-linked engine for architectural simulators and a golden timing reference for RTL SoC verification testbenches:

- **Causal Event-Driven Execution with Zero Speculative State Cloning**: Requests enter through `submit()` / `submit_remote()` and advance **strictly once** along causal picosecond command timestamps (`next_command_ps()` $\to$ `step_to()` $\to$ `drain_completions()`), eliminating speculative state-copying replay while supporting $O(1)$ fast-forwarding across idle refresh intervals (`settle_refresh_idle()`).
- **Four Simulation Fidelities Behind One Unified Completion Heap**: Switch seamlessly among `Ideal`, `Bandwidth`, `BankLevel`, and `CommandLevel` without changing caller integration code—spanning theoretical compute roofline analysis, large-scale design-space exploration (DSE), bank/interleave microarchitectural tuning, and cycle/picosecond-accurate JEDEC command-bus verification.
- **Superpage-Aware Address Decoding & GF(2) L2 Slice Hashing**: `mem-addr` folds 2 MB superpage address bits into a GF(2) parity hash supporting both **power-of-two (`2/4/8/16/64`) and non-power-of-two (`48/96`)** GPU L2 slice topologies, coupled with slice-local pseudo-channel bit permutation and multi-SID / bank-group / row XOR swizzling to prevent power-of-two tensor stride hot-spotting.
- **10 Public JEDEC DRAM Standards & Multi-GPU Remote Fabric Ingress**: Ships out-of-the-box presets for `HBM2`, `HBM2E`, `HBM3`, `HBM3E`, `HBM4`, `GDDR6`, `GDDR7`, `DDR5`, `LPDDR5`, and `LPDDR5X`, plus `submit_remote()` to model multi-GPU NVLink/C2C remote fabric traffic competing with local SMs at HBM ingress queues.
- **Full-Duplex Fixed-Point Host & Memory-Expansion Links**: `mem-pcie` models `PCIe 4.0`, `PCIe 5.0`, `PCIe 6.0 Flit`, `CXL 3.0 .mem`, and `Coherent C2C` protocol framing overhead, full-duplex pipeline serialization, and strict posted-write vs. `MEMBAR.SYS`-style `Flush` barrier ordering.

---

## Architecture & Causal Event-Driven Pipeline

```text
   Local SM / L2 Cache Misses        Remote Multi-GPU Fabric           Host / Expansion Memory
          submit(req)                  submit_remote(req)               PcieLink (mem-pcie)
               │                                │                    PCIe 4–6 / CXL 3.0 / C2C
               ▼                                ▼                    Posted Write + Flush Order
 ┌──────────────────────────────────────────────────────────────┐
 │  mem-addr: AddressMapConfig                                  │
 │  • 2 MB Superpage Folding + GF(2) Parity Hash → L2 Slice     │
 │  • Slice-Local Pseudo-Channel Permutation + SID/BG/Row XOR   │
 │  • Emits structured physical coordinates: DramAddress        │
 └──────────────────────────────┬───────────────────────────────┘
                                ▼
 ┌──────────────────────────────────────────────────────────────┐
 │  mem-model: MemorySystem (Unified Causal Completion Heap)    │
 │  ┌──────────┬─────────────┬─────────────┬──────────────────┐ │
 │  │  Ideal   │  Bandwidth  │  BankLevel  │   CommandLevel   │ │
 │  └──────────┴─────────────┴─────────────┴──────────────────┘ │
 │  • CommandLevel: FR-FCFS + starvation_cap_ck aging cap       │
 │  • Separate HBM Row/Col CA buses vs. Shared CA bus           │
 │  • tRRD_S/L · tCCD_S/L · DQ burst non-overlap · R/W Watermark│
 │  • Auto read-empty write drain · REFpb / REFsb / REFab       │
 └──────────────────────────────┬───────────────────────────────┘
                                │  next_command_ps() → step_to(t_ps)
                                ▼  (O(1) settle_refresh_idle() when idle)
                      drain_completions()
            Deterministic Completions (Wake MSHR / Warp / RTL TB)
```

---

## Four Simulation Fidelities (`MemoryFidelity`)

All four modes share the exact same `MemorySystem` submission and completion-draining API, enabling apples-to-apples fidelity trade-offs under identical workloads:

| Fidelity Tier | Modeled Physical Effects & Constraints | Complexity | Primary Use Case |
| :--- | :--- | :--- | :--- |
| **`Ideal`** | Fixed base round-trip latency, infinite channel bandwidth, zero queueing or bank contention | $O(1)$ heap insert | Isolating theoretical compute, issue, and on-chip cache upper bounds |
| **`Bandwidth`** | Per-channel/pseudo-channel peak rate limiting, serialization queueing, and base transport latency | $O(1)$ per request | Large-scale cluster DSE, L1/L2 sizing sweeps, and coarse communication overlap |
| **`BankLevel`** | Per-channel arbitration, bank state tracking, row-buffer hit vs. conflict penalties, and amortized refresh | $O(1)$ state update | Routine microarchitectural exploration, megakernel locality, and swizzle tuning |
| **`CommandLevel`** | Full JEDEC command FSM: FR-FCFS scheduling + `starvation_cap_ck` aging, separate HBM Row/Col CA vs. shared CA buses, distinct `tRRD_S`/`tRRD_L` & `tCCD_S`/`tCCD_L`, DQ burst non-overlap, high/low-watermark R/W turnaround (with automatic read-empty write drain), and `REFpb` / `REFsb` / `REFab` refresh | Advances strictly at causal DRAM command events (skips idle cycles) | RTL controller correlation, tail-latency & write-starvation pathology analysis, and `BankLevel` calibration ground truth |

> ★ **Write-Drain Liveness Guarantee**: In `CommandLevel`, write requests are batched using high/low watermarks to amortize `tRTW`/`tWTR` bus turnarounds. Whenever the read queue drains to empty, the scheduler **automatically transitions into write-drain mode** even if queued writes sit below the high watermark—preventing tail write starvation at kernel boundaries.

---

## 10 Supported JEDEC Memory Standards (`DramStandard`)

`crates/mem-model` and `crates/mem-addr` include 10 built-in presets spanning datacenter HBM stacks, discrete graphics memory, server DIMMs, and low-power AI SoCs (all derived from public JEDEC specification envelopes, with parameterized clock support such as `DramTimingConfig::hbm3e(tck_ps)`):

| `DramStandard` | Default Speed Grade | Public JEDEC Spec | Channel / PC Topology | Bank Organization per Ch/PC | Row Size | CA Bus Architecture | Refresh Mode (`RefreshMode`) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **`HBM2`** | `HBM2-2000` | JESD235B | 16 Pseudo-Channels | 16 Banks / PC (4 BG) | 1 KB | Separate Row / Col CA | `PerBank` (`REFpb`) |
| **`HBM2E`** | `HBM2E-3600` | JESD235D | 16 Pseudo-Channels | 32 Banks / PC (2-SID) | 1 KB | Separate Row / Col CA | `PerBank` (`REFpb`) |
| **`HBM3`** | `HBM3-6400` | JESD238 | 16 Pseudo-Channels | 32 Banks / PC (2-SID) | 1 KB | Separate Row / Col CA | Opportunistic `PerBank` (`REFpb`) |
| **`HBM3E`** | `HBM3E-9600` | JESD238A | 16 Pseudo-Channels | 48 Banks / PC (3-SID, 12H) | 1 KB | Separate Row / Col CA | Opportunistic `PerBank` (`REFpb`) |
| **`HBM4`** | `HBM4-12800` | JESD270 | 32 Pseudo-Channels | 64 Banks / PC (4-SID, 16H) | 1 KB | Separate Row / Col CA | Opportunistic `PerBank` (`REFpb`) |
| **`GDDR6`** | `GDDR6-20000` | JESD250C | 24 Channels | 16 Banks / Ch (4 BG) | 2 KB | Shared CA Bus | `PerBank` (`REFpb`) |
| **`GDDR7`** | `GDDR7-32000` | JESD253 (PAM3) | 64 Sub-Channels | 16 Banks / Sub-Ch (4 BG) | 2 KB | Shared CA Bus | `PerBank` (`REFpb`) |
| **`DDR5`** | `DDR5-6400` | JESD79-5B | 16 Sub-Channels | 32 Banks / Sub-Ch (8 BG) | 8 KB (64 B Burst) | Shared CA Bus | `SameBank` (`REFsb`) |
| **`LPDDR5`** | `LPDDR5-6400` | JESD209-5B | 16 Channels | 16 Banks / Ch (4 BG) | 2 KB | Shared CA Bus | `PerBank` (`REFpb`) |
| **`LPDDR5X`** | `LPDDR5X-8533` | JESD209-5C | 16 Channels | 16 Banks / Ch (4 BG) | 2 KB | Shared CA Bus | `PerBank` (`REFpb`) |

<details>
<summary><strong>Expand Microarchitectural Details (Separate Row/Col CA, Opportunistic REFpb, DDR5 REFsb & Remote Ingress)</strong></summary>

- **Separate HBM Row/Col CA Buses vs. Shared CA Bus**: Each HBM pseudo-channel provides independent Row (`ACT` / `PRE` / `REF`) and Column (`RD` / `WR`) command buses, enabling a row activation on one bank to issue concurrently with a column read/write on another bank in the same clock cycle. Conversely, GDDR6/7, DDR5, and LPDDR5/5X arbitrate row and column commands over a unified shared CA bus.
- **Opportunistic Per-Bank Refresh (`REFpb`) on HBM3 / HBM3E / HBM4**: Rather than stalling an active hot bank in strict round-robin order, the controller opportunistically selects eligible due banks that are currently idle or without pending row-hit requests within the refresh window—hiding refresh latency behind active streams. Full-chip `AllBank` (`REFab`) is also supported.
- **DDR5 Same-Bank Refresh (`REFsb`)**: Accurately models JESD79-5 `REFsb` semantics where a single refresh command refreshes one bank index simultaneously across all 8 Bank Groups (8 banks refreshed in parallel) while the remaining 24 banks in the sub-channel stay available for normal `ACT`/`RD`/`WR` traffic.
- **Multi-GPU Remote Fabric HBM Ingress (`RemoteIngressConfig` / `submit_remote()`)**: Models remote NVLink or Chip-to-Chip memory traffic arriving through rate-limited fabric ingress queues and competing directly with local SM cache misses at HBM pseudo-channels during collective operations or disaggregated KV-cache accesses.

</details>

---

## Physical Address Decoding & L2 Slice Hashing (`mem-addr`)

In modern GPUs, the number of L2 cache slices is dictated by compute-cluster floorplanning—frequently resulting in **non-power-of-two topologies such as 48 or 96 slices** decoupled from physical DRAM channel counts. Naive bit-slicing or modulo arithmetic suffers severe slice imbalance under 2 MB hugepages and power-of-two matrix leading dimensions.

`crates/mem-addr` translates 64-bit physical addresses into `DramAddress` coordinates via `AddressMapConfig` (`AddressMapConfig::for_standard(...)`, `hbm3e_default()`, `hbm4_default()`, `gddr7_default()`, `ddr5_default()`, `lpddr5x_default()`, etc.):

1. **2 MB Superpage Folding + GF(2) Parity L2 Slice Hashing**: Folds upper superpage and intra-page line bits through GF(2) parity matrices to achieve uniform traffic distribution across both power-of-two (`2/4/8/16/64`) and non-power-of-two (`48/96`) L2 slice topologies.
2. **Slice-Local Pseudo-Channel Bit Permutation**: Explicitly decouples L2 slice indices from global DRAM channels and permutes local pseudo-channel selection bits so adjacent cache lines disperse evenly across pseudo-channels.
3. **Multi-SID / Bank-Group / Row XOR Swizzling**: Applies upper row bits via XOR swizzling onto 3D-stack die IDs (`2-SID` / `3-SID` / `4-SID`), bank groups, and bank indices so strided column walks spread across distinct bank groups and sustain short `tRRD_S` / `tCCD_S` command spacing.

---

## Host & Memory-Expansion Interconnects (`mem-pcie`)

`crates/mem-pcie` (`PcieLink`, `PcieLinkConfig`, `HostLinkProtocol`) models full-duplex fixed-point host and coherent memory-expansion links with exact framing overhead and memory-barrier ordering:

| `HostLinkProtocol` | Preset Constructor (`PcieLinkConfig`) | Effective Bandwidth / Dir | Framing & Encoding | Architectural Profile |
| :--- | :--- | :--- | :--- | :--- |
| **`Pcie4`** | `pcie4_x16()` | ~31.5 GB/s / dir | 16 GT/s · 128b/130b · TLP framing | Standard host DMA and PCIe peer-to-peer BAR transfers |
| **`Pcie5`** | `pcie5_x16()` | ~63.0 GB/s / dir | 32 GT/s · 128b/130b · TLP framing | Mainstream AI training server host uplink |
| **`Pcie6Flit`** | `pcie6_x16()` | ~117.3 GB/s / dir | 64 GT/s PAM4 · 256 B Flit mode | High-throughput PAM4 fixed-size Flit transport & FEC latency |
| **`Cxl3Mem`** | `cxl3_mem_x16()` | ~121.0 GB/s / dir | CXL 3.0 `.mem` 256 B Flit HDM | Low-latency Host-Managed Device Memory (HDM) & memory pooling |
| **`CoherentC2c`** | `coherent_c2c()` | 450.0 GB/s / dir | High-bandwidth die/chip-to-chip | Tightly coupled CPU+GPU coherent unified-memory superchip link |

- **Posted-Write Serialization vs. `Flush` Barrier Ordering**: Posted writes stream non-blockingly through the outbound link pipeline, whereas a system-scope `Flush` barrier (`MEMBAR.SYS` semantics) strictly waits until **all preceding posted writes have traversed the link and drained** before signalling completion.

---

## CLI Explorer & Companion Trace Labs (`mem-cli` & `examples/`)

[`crates/mem-cli`](crates/mem-cli/) provides a standalone, zero-dependency CLI for inspecting JEDEC/interconnect presets, decoding physical addresses, comparing fidelity tiers, and simulating CSV memory traces from [`examples/traces/`](examples/traces/).

### Quickstart CLI Commands

```bash
# 1. Inspect all 10 JEDEC DRAM presets and 5 host-interconnect link presets
cargo run --release -p mem-cli -- protocols

# 2. Compare Ideal / Bandwidth / BankLevel / CommandLevel latencies and throughput across access patterns
cargo run --release -p mem-cli -- compare

# 3. Decode a physical address on an HBM3E topology with 48 non-power-of-two L2 slices
cargo run --release -p mem-cli -- decode 0x10004080 --standard hbm3e --slices 48

# 4. Simulate a CSV trace under cycle/picosecond-accurate CommandLevel HBM3E timing
cargo run --release -p mem-cli -- trace examples/traces/hbm_streaming.csv --standard hbm3e --fidelity command
```

### Companion Memory Traces (`examples/traces/`)

| Trace File | Traffic Pattern | Key Controller Mechanisms Exercised |
| :--- | :--- | :--- |
| [`examples/traces/hbm_streaming.csv`](examples/traces/hbm_streaming.csv) | High-locality sequential streaming | Row-buffer hit streaks, `tCCD_S` cross-bank-group burst pipelining, multi-PC bandwidth saturation |
| [`examples/traces/random_gather.csv`](examples/traces/random_gather.csv) | Fine-grained random sparse gather | Bank row conflicts (`tRP` + `tRCDRD` + `tRAS`), `tFAW` activation window throttling, L2 hash balance |
| [`examples/traces/mixed_rw_atomic.csv`](examples/traces/mixed_rw_atomic.csv) | Interleaved reads, writes & RMW atomics | High/low-watermark R/W turnaround batching (`tRTW` / `tWTR`) and automatic read-empty write draining |

---

## Library Integration Contract

Link `mem-addr`, `mem-model`, and `mem-pcie` directly into your Rust architectural simulator or RTL verification harness:

```text
# Add workspace crates via local path or Git tag in your downstream Cargo.toml
mem-addr  = { path = "memory/crates/mem-addr" }
mem-model = { path = "memory/crates/mem-model" }
mem-pcie  = { path = "memory/crates/mem-pcie" }
```

Driving `MemorySystem` follows a clean **causal timestamp-stepping loop** with zero background threads or callbacks:

1. **Decode & Enqueue**: Decode physical addresses with `AddressMapConfig` (e.g., `AddressMapConfig::hbm3e_default()` or `AddressMapConfig::for_standard(...)`). Enqueue local requests via `MemorySystem::submit(...)` and multi-GPU remote fabric requests via `MemorySystem::submit_remote(...)`.
2. **Jump to Next Causal Event**: Query `next_command_ps()` for the exact picosecond timestamp `t_ps` of the next actionable DRAM command or completion, then advance via `step_to(t_ps)` (skipping empty cycles directly; during long idle stretches with no in-flight requests, `step_to` automatically fast-forwards periodic refresh rounds in $O(1)$).
3. **Drain Completions**: Pull completed transactions in deterministic order via `drain_completions()` to wake upstream L2 MSHRs, SM warps, or bus response channels.

---

## Building & End-to-End Verification

### Prerequisites

- **Rust Toolchain**: `cargo` and `rustc` (`Rust 1.95.0` is pinned in [`deps.json`](deps.json) for reproducible provisioning; because the workspace has **zero external dependencies**, it builds completely offline without crates.io access).

### Build & Acceptance Commands

```bash
# 1. Build the entire workspace in release mode (artifacts are isolated under .build/target/)
cargo build --workspace --release --locked

# 2. Run the 5-suite end-to-end verification harness (mem-e2e)
cargo run --release -p mem-e2e

# 3. Run the full staged repository acceptance gate (style + build + e2e + clean-worktree audit)
./ci/accept
```

The 5 end-to-end verification suites in `mem-e2e` validate:
1. **Address Decoding & Hash Uniformity**: Verifies 2 MB superpage folding and GF(2) L2 slice hashing across power-of-two and `48/96` non-power-of-two slice topologies and multi-SID stacks.
2. **Four-Fidelity Physical Monotonicity**: Confirms `Ideal` $\le$ `Bandwidth` $\le$ `BankLevel` $\le$ `CommandLevel` latency ordering across streaming, random gather, and bank-conflict workloads.
3. **Watermark Turnaround & Read-Empty Write Drain**: Verifies that sub-watermark pending writes automatically drain to completion once read queues empty, preventing write starvation.
4. **High-Concurrency Event Stepping & Remote Ingress**: Validates 100% completion, timing-constraint invariants, `REFpb`/`REFsb` scheduling, and multi-GPU `submit_remote()` contention under 10k+ concurrent mixed transactions.
5. **Host-Link Framing & `Flush` Barrier Ordering**: Verifies fixed-point throughput and strict posted-write vs. `Flush` barrier ordering across `PCIe 4.0/5.0/6.0 Flit`, `CXL 3.0 .mem`, and `Coherent C2C`.

---

## Repository Structure

```text
.
├── Cargo.toml            # Rust Workspace root manifest (pure std, zero external crates)
├── Cargo.lock            # Locked workspace manifest (internal workspace crates only)
├── VERSION               # Semantic version (0.2.0)
├── deps.json             # Pinned Rust 1.95.0 toolchain definition for reproducible offline builds
├── crates/
│   ├── mem-addr/         # Physical address decoder (DramAddress), 2 MB GF(2) L2 hash & XOR swizzling
│   ├── mem-model/        # 4-fidelity event-driven MemorySystem, 10 JEDEC presets & remote fabric ingress
│   ├── mem-pcie/         # Full-duplex fixed-point host & CXL/C2C interconnect timing model
│   ├── mem-cli/          # Zero-dependency CLI preset explorer, address decoder & CSV trace simulator
│   └── mem-e2e/          # 5-suite end-to-end determinism and protocol-invariant verification harness
├── examples/
│   └── traces/           # Reproducible companion CSV traces (hbm_streaming / random_gather / mixed_rw_atomic)
├── docs/
│   ├── pages.json        # Documentation page publishing map
│   ├── arch/index.html   # Architecture & protocol design page
│   └── plan/todo.html    # Release milestones & end-to-end verification log
├── ci/
│   └── accept            # Staged acceptance runner (style / build / e2e & .build/ isolation check)
├── tools/                # Toolchain provisioning (provision) & static HTML checker (publish-docs)
├── AGENTS.md             # Repository engineering & acceptance conventions
├── LICENSE               # Open-source license (MIT License)
├── README.md             # Chinese README
└── README_EN.md          # English README
```

---

## Contributing

Issues and Pull Requests are welcome—including additional public JEDEC speed grades, new benchmark CSV traces, event-heap optimizations, and documentation improvements:

1. Run `./ci/accept` from the repository root before opening a PR to verify `style` (static HTML structure, metadata, and link checks), `build` (zero-warning release build), and `e2e` (`mem-e2e` plus `mem-cli` smoke runs).
2. Keep the entire workspace **zero-dependency** (Rust `std` only) and **bit-exact deterministic** across platforms (use integer picosecond/cycle fixed-point arithmetic in all scheduling paths; avoid floating-point non-determinism), and keep all build artifacts strictly inside `.build/`.
3. **Clean-Room & Confidentiality Policy**: Do **not** submit NDA-restricted foundry/PHY timing measurements, proprietary silicon characterization tables, unreleased vendor register maps, or confidential DRAM controller RTL parameters. All presets in this repository are implemented strictly from publicly available industry specifications (JEDEC JESD235 / JESD238 / JESD270 / JESD250 / JESD253 / JESD79-5 / JESD209-5, PCI-SIG Base Specifications, CXL Consortium Specifications) and published academic literature.

---

## License

All source code, companion traces, build scripts, and documentation in this repository are released under the **MIT License**:

| Scope | License | Copyright | File |
| :--- | :--- | :--- | :--- |
| All Rust workspace crates, CLI explorer, end-to-end verification suite, companion CSV traces, scripts, and documentation (`crates/`, `examples/`, `docs/`, `ci/`, `tools/`, `README*.md`) | **MIT License** | Copyright (c) 2026 curryGPU | [`LICENSE`](LICENSE) |

> **Standards & Trademarks Notice**: JEDEC, HBM, GDDR, DDR5, LPDDR5, PCIe, PCI-SIG, CXL, and NVLink are trademarks or specification designations of their respective standards bodies and owners. All presets in this repository represent clean-room architectural reference models based on public specification envelopes.
