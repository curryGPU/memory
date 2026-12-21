# curryGPU/memory：多精度事件驱动 GPU 与 AI 加速器内存子系统及主机互连时序模型

零第三方依赖、纯 Rust 实现的多级精度（Multi-Fidelity）显存/内存控制器、物理地址哈希解码与主机/一致性互连（PCIe / CXL / C2C）确定性事件驱动时序仿真库与命令行工具。

**中文** | [English](README_EN.md)

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Version: v0.2.0](https://img.shields.io/badge/Version-v0.2.0-008080.svg)](VERSION)
[![Language: Pure Rust](https://img.shields.io/badge/Language-Pure%20Rust%20(Zero%20Deps)-DEA584.svg)](Cargo.toml)
[![JEDEC Standards: 10](https://img.shields.io/badge/JEDEC-HBM2--4%20%7C%20GDDR6--7%20%7C%20DDR5%20%7C%20LPDDR5%2FX-orange.svg)](crates/mem-model/)
[![Host Links: 5 Presets](https://img.shields.io/badge/Interconnect-PCIe%204--6%20%7C%20CXL%203.0%20%7C%20C2C-6f42c1.svg)](crates/mem-pcie/)

---

## 项目简介

在现代 GPU 与 AI 加速器架构中，当算力单元（Tensor Core / SIMD）吞吐持续倍增后，**显存带宽利用率、L2 分片负载均衡、Bank/Row Buffer 冲突、读写总线翻转（Turnaround）、刷新隐藏（Refresh Hiding）以及跨节点/主机互连延迟**往往决定端到端性能上限。同时，传统周期驱动或基于“克隆控制器状态预测回填时间（Speculative State-Cloning Replay）”的性能模型在面对高并发访存时，会因后续请求打乱排程而陷入大量无效的状态拷贝与重复命令试跑。

`curryGPU/memory`（`v0.2.0`）提供一套**纯 Rust 标准库实现（零外部依赖）、皮秒/周期定点确定性推进**的内存子系统与主机互连参考模型，既可作为高性能架构仿真器的直连核心库，也可作为 RTL SoC 验证环境的黄金时序参考（Single Source of Truth）：

- **因果完成事件驱动、零状态拷贝**：所有请求通过 `submit()` / `submit_remote()` 进入统一因果调度器，按 `next_command_ps()` $\to$ `step_to()` $\to$ `drain_completions()` 严格向前推进一次，彻底消除预测式状态克隆回放；空闲区间支持通过 `settle_refresh_idle()` 以 $O(1)$ 复杂度快进刷新轮次。
- **单一因果堆下的四档仿真精度**：统一异步请求/完成接口无缝切换 `Ideal`、`Bandwidth`、`BankLevel` 与 `CommandLevel` 四档模型，覆盖从算力屋脊线（Roofline）定位、大规模设计空间探索（DSE）到精确 JEDEC 命令总线标定的完整需求谱系。
- **超页感知的物理地址解码与 GF(2) L2 哈希**：`mem-addr` 将 2 MB 超页高位折叠进 GF(2) 奇偶校验矩阵，同时支持 **2 幂（`2/4/8/16/64`）与非 2 幂（`48/96`）** GPU L2 Slice 拓扑、Slice 内伪通道位置换及多 SID / Bank Group / Row XOR 交织，消除大步长张量访存的通道热点。
- **10 种公开 JEDEC 显存/内存标准开箱即用**：内置 `HBM2`、`HBM2E`、`HBM3`、`HBM3E`、`HBM4`、`GDDR6`、`GDDR7`、`DDR5`、`LPDDR5`、`LPDDR5X` 时序与拓扑预设，并原生支持多卡 NVLink/C2C 远端 Fabric 流量（`submit_remote()`）与本地 SM 竞争 HBM 通道入口。
- **全双工定点主机与一致性内存扩展链路**：`mem-pcie` 精确建模 `PCIe 4.0`、`PCIe 5.0`、`PCIe 6.0 Flit`、`CXL 3.0 .mem` 与 `Coherent C2C` 五类协议帧开销、全双工流水线串行化，以及 Posted Write 与 `MEMBAR.SYS` 风格 `Flush` 屏障之间的严格保序语义。

---

## 架构全景与事件驱动流水线

```text
  本地 SM / L2 Cache Miss             远端多卡 Fabric 访存              主机 / 扩展内存事务
       submit(req)                    submit_remote(req)             PcieLink (mem-pcie)
            │                                 │                    PCIe 4–6 / CXL 3.0 / C2C
            ▼                                 ▼                    Posted Write + Flush 保序
 ┌──────────────────────────────────────────────────────────┐
 │  mem-addr: AddressMapConfig                              │
 │  • 2 MB 超页高位折叠 + GF(2) 奇偶哈希 → L2 Slice (2..96) │
 │  • Slice 内伪通道位置换 + SID / BG / Bank / Row XOR 交织 │
 │  • 输出结构化物理坐标: DramAddress                       │
 └────────────────────────────┬─────────────────────────────┘
                              ▼
 ┌──────────────────────────────────────────────────────────┐
 │  mem-model: MemorySystem (统一因果完成事件堆)            │
 │  ┌──────────┬─────────────┬─────────────┬──────────────┐ │
 │  │  Ideal   │  Bandwidth  │  BankLevel  │ CommandLevel │ │
 │  └──────────┴─────────────┴─────────────┴──────────────┘ │
 │  • CommandLevel: FR-FCFS + starvation_cap_ck 老化防饿死  │
 │  • 独立 HBM Row/Col CA 总线 vs 共享 CA 总线              │
 │  • tRRD_S/L · tCCD_S/L · DQ 突发防重叠 · 高低水位 R/W    │
 │  • 读空自动写排空 · REFpb (含机会主义空闲 Bank) / REFsb  │
 └────────────────────────────┬─────────────────────────────┘
                              │  next_command_ps() → step_to(t_ps)
                              ▼  (空闲期支持 O(1) settle_refresh_idle())
                    drain_completions()
              确定性完成事件流 (唤醒 MSHR / Warp / Testbench)
```

---

## 四档仿真精度（`MemoryFidelity`）

所有档位共享同一套 `MemorySystem` 提交与完成排空接口，允许在不改动上层缓存或核心模型的前提下按研究问题切换精度：

| 精度档位 | 建模粒度与关键物理约束 | 计算复杂度 | 典型应用场景 |
| :--- | :--- | :--- | :--- |
| **`Ideal`** | 固定往返基础延迟、无限通道带宽、无队列拥塞与 Bank 冲突 | $O(1)$ 入堆 | 定位指令发射、寄存器文件与算力单元的理论吞吐上限 |
| **`Bandwidth`** | 每通道/伪通道峰值带宽速率限制、传输串行化排队与基础传播延迟 | 每笔请求 $O(1)$ | 大规模集群配置初筛、L1/L2 容量比例扫描与粗粒度通信重叠评估 |
| **`BankLevel`** | 通道/伪通道仲裁、Bank 状态跟踪、Row Buffer 命中与行冲突代价、刷新带宽折算 | 每笔请求 $O(1)$ 状态更新 | 常规微架构探索、Megakernel 访存局部性优化与地址交织策略对比 |
| **`CommandLevel`** | 完整 JEDEC 命令状态机：FR-FCFS 调度 + `starvation_cap_ck` 老化防饿死、HBM 独立 Row/Col CA 总线与传统共享 CA 总线区分、`tRRD_S`/`tRRD_L` 与 `tCCD_S`/`tCCD_L` 同异 Bank Group 约束、DQ 数据突发无重叠、高低水位读写翻转（含读空自动写排空），以及 `REFpb` / `REFsb` / `REFab` 刷新调度 | 按真实 DRAM 命令事件推进（跳空周期） | RTL 控制器对拍验证、尾延迟与写饥饿病理诊断、以及 `BankLevel` 快模型的精度标定真值 |

> ★ **关键工程保证**：在 `CommandLevel` 下，写请求采用高/低水位线批处理降低 `tRTW`/`tWTR` 总线翻转损耗；一旦读队列排空，即使挂起写请求数低于高水位阈值，控制器也会**自动切入写排空模式**，从根源上消除低负载收尾阶段的写请求停滞缺陷。

---

## 支持的 10 种 JEDEC 显存与内存标准（`DramStandard`）

`crates/mem-model` 与 `crates/mem-addr` 内置 10 种主流 GPU、AI 加速器、服务器与边缘 SoC 显存/内存标准预设（所有参数均基于公开 JEDEC 规范包络构建，并支持按时钟周期如 `DramTimingConfig::hbm3e(tck_ps)` 参数化定制）：

| 标准枚举 | 默认速率预设 | 参考公开规范 | 通道 / 伪通道拓扑 | 每通道 Bank 组织 | 行大小 (Row) | CA 总线架构 | 刷新机制 (`RefreshMode`) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **`HBM2`** | `HBM2-2000` | JESD235B | 16 Pseudo-Channels | 16 Banks / PC (4 BG) | 1 KB | 独立 Row / Col CA | `PerBank` (`REFpb`) |
| **`HBM2E`** | `HBM2E-3600` | JESD235D | 16 Pseudo-Channels | 32 Banks / PC (2-SID) | 1 KB | 独立 Row / Col CA | `PerBank` (`REFpb`) |
| **`HBM3`** | `HBM3-6400` | JESD238 | 16 Pseudo-Channels | 32 Banks / PC (2-SID) | 1 KB | 独立 Row / Col CA | 机会主义 `PerBank` (`REFpb`) |
| **`HBM3E`** | `HBM3E-9600` | JESD238A | 16 Pseudo-Channels | 48 Banks / PC (3-SID, 12H) | 1 KB | 独立 Row / Col CA | 机会主义 `PerBank` (`REFpb`) |
| **`HBM4`** | `HBM4-12800` | JESD270 | 32 Pseudo-Channels | 64 Banks / PC (4-SID, 16H) | 1 KB | 独立 Row / Col CA | 机会主义 `PerBank` (`REFpb`) |
| **`GDDR6`** | `GDDR6-20000` | JESD250C | 24 Channels | 16 Banks / Ch (4 BG) | 2 KB | 共享 CA 总线 | `PerBank` (`REFpb`) |
| **`GDDR7`** | `GDDR7-32000` | JESD253 (PAM3) | 64 Sub-Channels | 16 Banks / Sub-Ch (4 BG) | 2 KB | 共享 CA 总线 | `PerBank` (`REFpb`) |
| **`DDR5`** | `DDR5-6400` | JESD79-5B | 16 Sub-Channels | 32 Banks / Sub-Ch (8 BG) | 8 KB (64 B Burst) | 共享 CA 总线 | `SameBank` (`REFsb`) |
| **`LPDDR5`** | `LPDDR5-6400` | JESD209-5B | 16 Channels | 16 Banks / Ch (4 BG) | 2 KB | 共享 CA 总线 | `PerBank` (`REFpb`) |
| **`LPDDR5X`** | `LPDDR5X-8533` | JESD209-5C | 16 Channels | 16 Banks / Ch (4 BG) | 2 KB | 共享 CA 总线 | `PerBank` (`REFpb`) |

<details>
<summary><strong>展开查看关键微架构细节（独立 Row/Col CA、机会主义 REFpb、DDR5 REFsb 与多卡远端入口）</strong></summary>

- **HBM 独立 Row / Column 命令总线 vs 传统共享 CA 总线**：HBM 家族每个伪通道拥有分离的行命令总线（发送 `ACT` / `PRE` / `REF`）与列命令总线（发送 `RD` / `WR`），同一拍可在不同 Bank 上并发发射行激活与列读写；而 GDDR6/7、DDR5、LPDDR5/5X 共享同一命令/地址（CA）总线，调度器自动在周期级串行仲裁行命令与列命令。
- **HBM3 / HBM3E / HBM4 机会主义单 Bank 刷新（Opportunistic `REFpb`）**：不同于严格的固定顺序轮询刷新，控制器在待刷新窗口内优先挑选当前无挂起请求或已处于预充电空闲态的到期 Bank 发射 `REFpb`，最大限度避免打断活跃 Row Buffer 的连续命中流；此外亦完整支持全 Bank 刷新 `AllBank`（`REFab`）。
- **DDR5 同序 Bank 刷新（Same-Bank Refresh, `REFsb`）**：严格按照 JESD79-5 语义，单条 `REFsb` 命令同时刷新全部 8 个 Bank Group 中相同组内编号的 8 个 Bank，其余 24 个 Bank 仍可正常响应激活与读写命令。
- **多卡远端 Fabric HBM 入口竞争（`RemoteIngressConfig` / `submit_remote()`）**：在多 GPU 通过高带宽互连（NVLink / Chip-to-Chip Fabric）执行 AllReduce、AllToAll 或远端 KV-Cache 直读时，远端入站请求经独立限速与缓冲队列注入目标 HBM 控制器，真实还原远端流量与本地 SM 访存的通道与 Bank 级竞争。

</details>

---

## 物理地址解码与无偏 L2 Slice 哈希（`mem-addr`）

GPU 末级缓存（L2 Slice）分片数往往由片上计算集群（GPC / TPC）拓扑决定，常出现 **48 或 96 个非 2 幂分片**，且与物理显存伪通道数解耦。朴素取模或低位截取在遇到 2 MB 大页对齐或 2 幂步长矩阵分块（Tiling）时极易退化为严重的分片偏斜。

`crates/mem-addr` 通过 `AddressMapConfig`（提供 `AddressMapConfig::for_standard(...)` 以及 `hbm3e_default()`、`hbm4_default()`、`gddr7_default()`、`ddr5_default()`、`lpddr5x_default()` 等构造器）将任意 64 位物理地址确定性地解码为 `DramAddress`：

1. **2 MB 超页折叠 + GF(2) 奇偶校验 L2 Slice 哈希**：提取缓存行与 2 MB 超页内的地址位执行 GF(2) 线性奇偶折叠，在 `2/4/8/16/64` 等 2 幂拓扑及 `48/96` 等非 2 幂 L2 Slice 拓扑下均实现均匀散列。
2. **L2 Slice 与物理伪通道显式解耦及位置换**：每个 L2 Slice 映射到对应的全局物理通道与局部伪通道（Local Pseudo-Channel），并通过 Slice 内伪通道位置换打散相邻缓存行落入同一伪通道的突发排队。
3. **多级堆叠 SID / Bank Group / Row XOR 交织（Swizzling）**：利用行地址高位对堆叠裸片编号（Stack ID, 2-SID / 3-SID / 4-SID）、Bank Group 与 Bank 号做异或扰动，确保跨行同列步长（如大型矩阵列遍历）均匀铺满所有 Bank Group，充分吃满 `tRRD_S` 与 `tCCD_S` 短间隔流水吞吐。

---

## 主机与内存扩展互连模型（`mem-pcie`）

`crates/mem-pcie`（核心类型：`PcieLink`、`PcieLinkConfig`、`HostLinkProtocol`）采用全双工定点流水线建模主机 CPU 内存、CXL 扩展内存池与超级芯片（Superchip）一致性互连链路：

| 协议枚举 (`HostLinkProtocol`) | 构造函数 (`PcieLinkConfig`) | 单向有效带宽 | 物理层/链路层帧编码 | 典型架构定位与时序特征 |
| :--- | :--- | :--- | :--- | :--- |
| **`Pcie4`** | `pcie4_x16()` | ~31.5 GB/s / dir | 16 GT/s · 128b/130b · TLP 帧开销 | 主流通用服务器主机 DMA 与 P2P Bar 传输 |
| **`Pcie5`** | `pcie5_x16()` | ~63.0 GB/s / dir | 32 GT/s · 128b/130b · TLP 帧开销 | 当代旗舰 AI 训练节点标准主机上行链路 |
| **`Pcie6Flit`** | `pcie6_x16()` | ~117.3 GB/s / dir | 64 GT/s PAM4 · 256 B Flit 模式 | 下一代高吞吐固定大小 Flit 传输与 FEC 延迟建模 |
| **`Cxl3Mem`** | `cxl3_mem_x16()` | ~121.0 GB/s / dir | CXL 3.0 `.mem` 256 B Flit HDM | 低往返延迟主机托管设备内存（HDM）与内存池扩展 |
| **`CoherentC2c`** | `coherent_c2c()` | 450.0 GB/s / dir | 芯片间高带宽一致性链路 | CPU+GPU 紧耦合超级芯片（Coherent Chip-to-Chip）统一内存直访 |

- **Posted Write 串行化与 `Flush` 屏障保序**：Posted Write 请求进入上行写流水线后即可非阻塞推进，但在遇到系统级内存屏障（如 `MEMBAR.SYS` 语义的 `Flush` 事务）时，链路模型严格保证**此前所有在途 Posted Write 全部到达对端并排空后**才返回 `Flush` 完成事件，与硬件 PCIe/CXL 强保序规则严格一致。

---

## 命令行工具与配套轨迹实验（`mem-cli` & `examples/`）

[`crates/mem-cli`](crates/mem-cli/) 提供零外部依赖的命令行标准浏览器、物理地址解码器、四档精度横向对比器与 CSV 轨迹仿真器，配合 [`examples/traces/`](examples/traces/) 下的基准轨迹可一键复现微架构实验。

### 常用命令速览

```bash
# 1. 列出全部 10 种 JEDEC 显存/内存标准与 5 种主机互连预设的关键拓扑和时序参数
cargo run --release -p mem-cli -- protocols

# 2. 横向对比 Ideal / Bandwidth / BankLevel / CommandLevel 四档精度在典型访存模式下的延迟与带宽表现
cargo run --release -p mem-cli -- compare

# 3. 在 48 个非 2 幂 L2 Slice 的 HBM3E 拓扑下解码物理地址（输出 L2 Slice / Channel / PC / BG / Bank / Row / Col）
cargo run --release -p mem-cli -- decode 0x10004080 --standard hbm3e --slices 48

# 4. 在 CommandLevel 精确命令级时序下回放 CSV 访存轨迹（可切换 --standard 与 --fidelity）
cargo run --release -p mem-cli -- trace examples/traces/hbm_streaming.csv --standard hbm3e --fidelity command
```

### 配套访存轨迹（`examples/traces/`）

| 轨迹文件 | 访存特征 | 重点观测的控制器机制与时序约束 |
| :--- | :--- | :--- |
| [`examples/traces/hbm_streaming.csv`](examples/traces/hbm_streaming.csv) | 高空间局部性连续流式访存 | Row Buffer 连续命中、`tCCD_S` 跨 Bank Group 突发流水、多伪通道峰值带宽饱和度 |
| [`examples/traces/random_gather.csv`](examples/traces/random_gather.csv) | 细粒度随机稀疏 Gather 访存 | Bank 行冲突代价（`tRP` + `tRCDRD` + `tRAS`）、`tFAW` 四激活窗口限制、非 2 幂 Slice 哈希均衡度 |
| [`examples/traces/mixed_rw_atomic.csv`](examples/traces/mixed_rw_atomic.csv) | 读写交错与 RMW 原子操作混合流 | 高低水位读写转向批处理、总线翻转惩罚（`tRTW` / `tWTR`）与读空自动写排空行为 |

---

## 作为 Rust 库集成

在您的架构仿真器或 RTL Rust Testbench 中直接引入 `mem-addr`、`mem-model` 与 `mem-pcie`：

```text
# 在下游 Workspace 的 Cargo.toml 中按路径或 Git 标签引入
mem-addr  = { path = "memory/crates/mem-addr" }
mem-model = { path = "memory/crates/mem-model" }
mem-pcie  = { path = "memory/crates/mem-pcie" }
```

控制器推进遵循纯粹的**因果时间戳步进契约**，无需后台线程或回调函数：

1. **解码与入队**：使用 `AddressMapConfig`（如 `AddressMapConfig::hbm3e_default()` 或 `AddressMapConfig::for_standard(...)`）解码物理地址；调用 `MemorySystem::submit(...)` 提交本地缓存缺失请求，或调用 `MemorySystem::submit_remote(...)` 注入跨卡远端 Fabric 流量。
2. **跳空推进至下一有效命令时刻**：查询 `next_command_ps()` 获取系统中下一个需要发射 DRAM 命令或产出完成事件的精确皮秒时间戳 `t_ps`，调用 `step_to(t_ps)` 推进状态机（跳过中间无事件的空闲周期；若通道仅剩周期性刷新且无在途业务请求，`step_to` 内部自动以 $O(1)$ 整轮快进空闲刷新状态）。
3. **排空确定性完成事件**：调用 `drain_completions()` 取出所有已完成请求并唤醒上游 L2 MSHR、SM Warp 或总线响应通道。

---

## 构建与端到端验证

### 环境要求

- **Rust 工具链**：需要 `cargo` 与 `rustc`（本仓库通过 [`deps.json`](deps.json) 固定 `Rust 1.95.0`；因全仓**零第三方依赖**，无需访问 crates.io，可在完全离线隔离环境中编译）。

### 编译与验收命令

```bash
# 1. 编译全工作区 Release 二进制与库（构建产物统一输出至 .build/target/）
cargo build --workspace --release --locked

# 2. 运行 5 套件端到端确定性与协议不变量验证（mem-e2e）
cargo run --release -p mem-e2e

# 3. 运行仓库级完整分阶段验收（style 文档静态检查 + build 编译 + e2e 全套验证 + 工作区洁净度审计）
./ci/accept
```

`mem-e2e` 覆盖的 5 组核心端到端验证套件包括：
1. **地址映射与哈希均衡性**：校验 2 MB 超页折叠与 GF(2) L2 Slice 哈希在 2 幂与 `48/96` 非 2 幂分片及多 SID 通道下的精确负载均衡与无冲突解码。
2. **四档精度物理单调性**：校验 `Ideal` $\le$ `Bandwidth` $\le$ `BankLevel` $\le$ `CommandLevel` 在顺序流、随机流与同 Bank 行冲突流下的延迟关系与架构排序一致性。
3. **读写水位转向与读空写排空**：校验低于高水位线的残余写请求在读队列排空后能够 100% 自动排空落盘，无挂起饥饿。
4. **高并发因果事件驱动与远端入口**：在万级并发混合读写、周期性 `REFpb`/`REFsb` 刷新及远端 Fabric 流量竞争下校验零丢包、零时序违例与确定性完成顺序。
5. **主机互连带宽与 `Flush` 屏障保序**：校验 `PCIe 4.0/5.0/6.0 Flit`、`CXL 3.0 .mem` 与 `Coherent C2C` 五档链路的定点带宽精度及 Posted Write / `Flush` 严格序关系。

---

## 目录结构

```text
.
├── Cargo.toml            # Rust Workspace 根配置（纯标准库实现、零第三方依赖）
├── Cargo.lock            # 锁定的工作区清单（仅包含仓库内 5 个成员 Crate）
├── VERSION               # 语义化版本号（0.2.0）
├── deps.json             # 离线可复现构建固定的 Rust 1.95.0 工具链声明
├── crates/
│   ├── mem-addr/         # 物理地址解码（DramAddress）、2 MB 超页折叠 GF(2) L2 哈希与 Bank/Row 交织
│   ├── mem-model/        # 四档精度事件驱动控制器（MemorySystem）、10 种 JEDEC 标准与远端 Fabric 入口
│   ├── mem-pcie/         # 全双工定点主机与扩展互连时序模型（PCIe 4–6 / CXL 3.0 .mem / Coherent C2C）
│   ├── mem-cli/          # 零依赖命令行标准查询、地址解码、精度对比与 CSV 轨迹仿真器
│   └── mem-e2e/          # 5 套件端到端确定性与协议不变量验证程序
├── examples/
│   └── traces/           # 可一键复现的配套 CSV 访存轨迹（hbm_streaming / random_gather / mixed_rw_atomic）
├── docs/
│   ├── pages.json        # 架构与演进文档页面映射
│   ├── arch/index.html   # 架构设计方案页
│   └── plan/todo.html    # 版本里程碑与端到端验收记录页
├── ci/
│   └── accept            # 分阶段自动化验收脚本（style / build / e2e 及 .build/ 边界检查）
├── tools/                # 工具链拉取（provision）与文档静态校验脚本（publish-docs）
├── AGENTS.md             # 仓库自动化开发与验收规范
├── LICENSE               # 开源许可协议（MIT License）
├── README.md             # 中文说明文档
└── README_EN.md          # 英文说明文档
```

---

## 参与贡献

欢迎通过 Issue 或 Pull Request 参与改进（包括补充公开 JEDEC 标准参数、新增基准访存轨迹、优化事件堆吞吐或完善文档说明）：

1. 提交代码或文档改动前，请在仓库根目录运行 `./ci/accept`，确保 `style`（HTML 页面标签、元数据与链接校验）、`build`（Release 零告警构建）与 `e2e`（端到端套件与 CLI 回放）全部通过。
2. 请保持全仓库**零第三方依赖**（仅使用 Rust `std`）与**跨平台位级确定性**（时序推进统一采用整数皮秒/周期定点运算，避免在调度路径引入浮点数非确定性），并确保所有编译与测试派生文件仅输出在 `.build/` 目录下。
3. **洁净室与保密合规声明（Clean-Room Policy）**：请勿在 Issue、PR、时序预设或注释中提交任何受 NDA 保护的晶圆厂/PHY 实测参数、未公开芯片寄存器映射、商业 IP 专有时序表或机密硅后标定数据。本仓库所有协议与时序预设均严格依据公开发布的行业标准（JEDEC JESD235 / JESD238 / JESD270 / JESD250 / JESD253 / JESD79-5 / JESD209-5、PCI-SIG Base Specification、CXL Consortium Specification）及公开学术文献独立实现。

---

## 开源协议

本项目全部源代码、配套实验轨迹与文档统一采用 **MIT License** 开源发布：

| 内容范围 | 适用协议 | 版权声明 | 协议全文 |
| :--- | :--- | :--- | :--- |
| 全部 Rust Crates 源码、CLI 工具、端到端验证套件、配套 CSV 轨迹、构建脚本与文档（`crates/`、`examples/`、`docs/`、`ci/`、`tools/`、`README*.md`） | **MIT License** | Copyright (c) 2026 curryGPU | [`LICENSE`](LICENSE) |

> **标准与商标声明**：文档与代码中提及的 JEDEC、HBM、GDDR、DDR5、LPDDR5、PCIe、PCI-SIG、CXL、NVLink 等名称与标准编号均归属各自标准组织及权利人所有；本仓库仅依据公开标准规范提供洁净室架构级时序参考模型。
