# memory 的规矩

- 永远不要在编写代码后编写单元测试。
- 强烈优先使用端到端测试（`crates/mem-e2e` 与 `crates/mem-cli` 轨迹回放）作为唯一的测试机制，用它们来验证复杂时序与协议功能是否正常工作。
- 验收只认 `ci/accept`：`ci/accept --stage <名>` 跑一个阶段，每阶段退出码 0 通过、77 跳过，最后一行是结论；阶段、判据和按改动分级看 `ci/accept --list`、`ci/accept --plan <文件>`。共享机上脚本取 CPU 和内存只用槽位环境变量（`$CF_CPUS`、`$CF_THREADS`、`$CF_CORES`、`$CF_MEM_GB`）或进程自身的亲和性（`sched_getaffinity`）与 cgroup `memory.max`，禁止读整机 `/proc/meminfo` 或全局 `cpuset`。
- 派生文件只放 `.build/`；写到别处，验收判失败。
- 保持全工作区纯 Rust 标准库零第三方依赖与跨平台定点确定性（禁止在时序调度路径引入非确定性浮点误差或外部 crates.io 依赖），所有协议与时序预设严格基于公开 JEDEC / PCI-SIG / CXL 规范。
- `docs/` 下的 HTML 就是 curryPlan 上的页面（`docs/pages.json` 列出每份对应哪一页；`docs/arch/index.html` 是设计文档，`docs/plan/todo.html` 是待办），改文档、改待办都改这份 HTML：合进 `main` 后 `tools/publish-docs` 自动发布，`style` 阶段用 `tools/publish-docs --check` 检查。
- 不能改的：`CommandLevel` 时序不变量与 `mem-addr` 地址映射必须严格遵循公开协议约束与 RTL 验证契约，不得用未标定的近似静默替代精确模式；非法配置或协议错误必须显式报出，不静默回退。
- 分支与发布：agent 在 `wip/<id>` 上干活；`main` 只由协调器在验收全绿后推到 GitHub；发布件不跟提交走：版本是仓库根的 `VERSION`（`X.Y.Z`），要发版时在全部验收阶段通过的 `main` 提交上把它升上去，`make release` 传到 GitHub 的 `v<版本>`；各机器上的主目录由机器池的 beat 快进到最新 `main`，不用手工同步。
