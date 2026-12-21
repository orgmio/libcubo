# libcubo 开发约定

本仓库独立维护 Linux TCP 拥塞控制模块。代码、文档、测试、版本和提交记录保持独立。保留用户已有改动。仅在任务要求发布或升级时修改 Makefile 中的 VERSION。

## 动手前必读

涉及算法、状态机、头文件、TCP 适配或模拟器修改前，必须先通读 [HISTORY.md](HISTORY.md) 与 [FLOW.md](FLOW.md)：

1. 明确当前已知坑点与禁区（陈旧 `saved_cwnd`、`CUBO_RESTRICTED` 自限速回波、恢复阈值死区、轮中 `severe` 重置计时器、满载轮误标 `CUBO_LIMITED`、回合模拟器假象盲区），避免通过“叠局部补丁/新增阈值”引入新的死区或退化。
2. 修复新缺陷或调整控制律取舍后，必须将“现象 -> 根因 -> 禁区 -> 守护测试”同步补充到 [HISTORY.md](HISTORY.md)。

## 修改前后都要测

涉及 `src/cubo_core.c`、`src/tcp_cubo.c`、头文件、编译参数或模拟器时，执行以下流程：

1. 在当前工作树保存修改前的测试结果，记录编译器、优化参数、种子、模拟参数与统计区间。不得重置用户的未提交改动。
2. 先用最小场景复现问题，再修改算法。修复缺陷时增加可复现的回归测试，**必须成对覆盖“允许恢复”与“必须退避”双边界**。
3. 修改后使用相同条件复测，逐场景比较：吞吐（含分时段曲线，检查是否存在慢衰减）、达到目标速率所需 RTT 数、峰值排队 / `peak_srtt`、丢包、限速、竞争流吞吐与 `min_rtt` 校准。**必须检查最差种子，不能只看总平均值或末段平均值。**
4. 即使断言通过，也要查明可重复的退化。未经用户明确接受的性能取舍，先修正或撤回自己引入退化的改动。
5. **严禁作弊式过关**：禁止通过放宽测试门槛、改/删种子、延长预热、只测 30s `REF_RTT` 之后、删减场景、放大队列或挤压竞争流来掩盖退化。未经用户明确同意，不得降低任何现有断言阈值。
6. 交付时报告基线、改后结果、测试环境与未验证项。用户态模拟（回合级 + 包级）、Linux 内核编译和真实 TCP 测速必须分别说明。

## 锁死慢衰减与假象盲区的强制门禁

以下测试已纳入 `make -B test`，修改任何代码后都必须全部通过且不得削弱其覆盖：

1. **长时分时段无衰减 + 多种子最差值**：
   - `test_rtt_shift_under_random_loss`：10 个种子（`seed = 0..9`），同时校验中段（`r=60..259`）与后段（`r=260..360`）最差种子吞吐、峰值 RTT 与 `min_rtt` 校准，禁止仅校验后段或豁免部分种子。
   - `test_no_slowdown_under_recovery_and_rtt_shift`：覆盖陈旧 `saved_cwnd`、`CUBO_RESTRICTED` 1-RTT 自限速回波、深度排队/policer/ECN/降容退避边界，以及 400 轮 +12%/+24% 延迟周期回落（`min_rtt` 反复重置）下无衰减闭环。
2. **包级事件驱动仿真（封堵回合模拟器假象盲区）**：
   - `test_packet_level_no_slowdown`：有状态 FIFO 队列、连续在途流量（不每轮归零）、重传消耗 pacing 预算、Linux `tcp_rate.c` 语义 `interval_us = max(snd_us, ack_us)`、60 秒 5 段切片无衰减与 `peak_srtt` 上限。
   - 任何新发现的真机/内核慢衰减现象，优先在该包级仿真中复现并固化为常驻用例。
3. **状态空间网格不变量（封堵阈值死区）**：
   - `test_recovery_policy_grid_invariants`：扫描连续在途恢复态下的 `(rtt_ratio, congestion_mode)` 网格，确保稀疏丢包在 100%~145% RTT 区间零死区，且 >150% 深度排队、≥2% 严重丢包、`CWR`、`LOSS`、`policer`、`shrink_bw` 严格退避。
4. **传统边界回归**：
   - 保留 `test_sparse_loss_refill` 的边界覆盖：最低 RTT 为 60 ms 时，稀疏丢包且 RTT 升至 66 ms 仍可有限恢复，超过排队阈值（69 ms）时停止补偿。
   - 保留 `test_recovery_probe_duration`、`test_ecn_drain_pacing`、`test_bottleneck_shrink_shallow_and_deep`、`test_competes_with_cubic_flow`、`test_bbr_v1_probe_bw_policer`、`test_low_rtt_policer` 等全部边界覆盖。

## 验证命令

在根目录执行，强制重新编译，避免使用旧测试二进制：

```sh
make -B test
git diff --check
```

也可直接编译到临时目录，保持警告即错误：

```sh
bin=$(mktemp) && cc -std=gnu11 -O2 -Wall -Wextra -Werror -Iinclude src/cubo_core.c tests/test_cubo.c -o "$bin" && "$bin"
```

在具备目标内核头文件的 Linux 环境运行 `make module`，可用 `KDIR` 指定构建目录。涉及内核接口时核对支持的内核版本。没有对应环境时明确记录限制。验证编译无需安装、加载模块或修改系统默认拥塞控制。

## 检测基线参考

以下基线来自用户态单测与包级仿真（参考环境：macOS arm64，Apple clang 21.0.0，`-std=gnu11 -O2 -Wall -Wextra -Werror`）。判断退化时以**本次修改前同环境基线**与下表共同对照，发现可重复退化须先查明原因。

### 1. 回合级闭环基线

| 场景                                                             | 基线结果                                            | 红线关注点                 |
| ---------------------------------------------------------------- | --------------------------------------------------- | -------------------------- |
| `WAN seed=0..900` 0% 丢包 (150M/150ms)                           | 149.97 Mbps，恢复 17 轮，峰值排队 19466 us          | 吞吐、恢复轮数、排队       |
| `WAN seed=0..900` 1% 丢包 (150M/150ms)                           | 147.35~148.12 Mbps，恢复 7~10 轮，峰值排队 19466 us | 最差种子吞吐与恢复轮数     |
| `WAN seed=0..900` 3% 丢包 (150M/150ms)                           | 143.41~143.77 Mbps，恢复 11 轮，峰值排队 19466 us   | 最差种子恢复轮数           |
| `WAN seed=0..900` 5% 丢包 (150M/150ms)                           | 139.00~139.77 Mbps，恢复 9~12 轮，峰值排队 19466 us | 最差种子恢复轮数           |
| `test_fast_startup_with_random_loss` (100M/40ms/0.5%)            | 6 RTT 达 90%，`bw=99.89 Mbps`                       | 起速 RTT、退出启动         |
| `test_continuous_probe_saturates_bandwidth_expansion` (100→300M) | 7 RTT 达 90%，后段 299.80 Mbps                      | 扩容发现速度               |
| `test_wan_expansion` (20→200M/120ms)                             | 16 RTT 达 90%，峰值 RTT 144060 us                   | 长 RTT 扩容与排队上限      |
| `test_cloud_policer_zero_queue_saturation` (100M policer)        | 99.67 Mbps                                          | 零缓冲限速贴边             |
| `test_smart_hold_on_deep_buffer` (50M/20ms/2000pkt)              | 49.66 Mbps，峰值 RTT 25.8 ms                        | 禁止打满深缓冲             |
| `test_bottleneck_shrink` (100→20M 浅/深缓冲)                     | 均 1 RTT 收敛，额外丢包 1 / 0 轮，稳态 19.87 Mbps   | 降容收敛速度与丢包         |
| `test_lossy_wan_throughput` (100M/80ms/1% & 300M/50ms/0.3%)      | 98.60 Mbps / 298.88 Mbps                            | 稳态抗丢包                 |
| `test_rto_tail_loss_self_healing` (100M/78ms/12%+RTO)            | 81.05 Mbps                                          | RTO 后窗口与吞吐自愈       |
| `test_competes_with_cubic_flow` (100M/40ms)                      | cubo 96.62 Mbps vs CUBIC 3.33 Mbps                  | 禁止比基线更挤压竞争流     |
| `test_bbr_v1_probe_bw_policer` / 平台期再探测                    | 99.79 Mbps，0 轮 <90%，260 丢包 / 6 RTT 达 90%      | 限速丢包上限与再探测       |
| `test_low_rtt_policer` (1G/0.87ms)                               | 1000.00 Mbps，73 丢包 / 扩容 9 RTT 达 90%           | 短 RTT 限速与再探测        |
| `test_rtt_shift_under_random_loss` (101→121ms/1%, 10 种子)       | 全部 10 种子中段 ≥90%、后段 ≥92%，`min_rtt=121ms`   | 严禁中段塌缩或最差种子失速 |

### 2. 包级事件驱动仿真基线（60s，5×12s 时间片）

| 场景                                  | 基线 5 段吞吐 (Mbps)             | `peak_srtt` | 末态 `min_rtt` | 红线关注点                   |
| ------------------------------------- | -------------------------------- | ----------- | -------------- | ---------------------------- |
| `50ms+12ms_wave/0%` (25s 忙 / 1s 闲)  | 96.0 / 98.5 / 95.0 / 97.7 / 99.1 | 120.5 ms    | 50.2 ms        | 无衰减、排队受控             |
| `50ms+12ms_wave/1%` (25s 忙 / 1s 闲)  | 94.5 / 97.1 / 95.3 / 97.9 / 97.9 | 120.5 ms    | 62.1 ms        | 连续在途下无慢衰减           |
| `50ms+12ms_wave/2%` (25s 忙 / 1s 闲)  | 87.6 / 93.2 / 93.7 / 95.8 / 95.5 | 116.2 ms    | 57.1 ms        | 高丢包+延迟波不滑坡          |
| `100->125ms_shift/1%` (t=5s 永久偏移) | 90.7 / 95.8 / 89.1 / 96.2 / 97.9 | 149.2 ms    | 125.1 ms       | 偏移期不失速、`min_rtt` 校准 |

- 实机对比固定内核、网卡卸载设置、队列规则、RTT、丢包模型、并发数与时长。确认发送端实际启用了目标算法，分别记录起速、分时段稳态吞吐、重传率与 `ss -ti` 的 `cwnd`/`min_rtt` 曲线。

## 内核实现约束

保持 ACK 热路径使用有界整数运算，检查 Q8 增益、带宽缩放、字节与包、微秒与毫秒转换。关注乘法溢出、除零和回绕。保留状态大小检查（`sizeof(struct cubo_state) <= 88`），验证拥塞控制私有区容量。修改 TCP 适配时核对 Linux 的 RTT 缩放、交付采样、恢复状态和 pacing 上限。
