# libcubo 演进与踩坑记录

本文件为所有后续开发者和 AI 代理记录 `libcubo` 的架构现状、关键演进、已定位的典型故障与禁止重蹈的陷阱。修改 `src/cubo_core.c`、`src/tcp_cubo.c`、`include/cubo_core.h` 或测试模拟器前，先通读本文。

## 1. 当前架构概况

- 核心算法位于 `src/cubo_core.c` 与 `include/cubo_core.h`，Linux TCP 适配位于 `src/tcp_cubo.c`，设计规范见 [docs/FLOW.md](docs/FLOW.md)。
- 状态机分四个阶段：`FAST_START`、`DRAIN`、`ACTIVE_PROBE`（含 `CUBO_WAIT` / `PROBING` / `CUBO_DRAINING` / `CUBO_SKIM`）、`REF_RTT`。
- `struct cubo_state` 限制为 **88 字节**。本次从 `phase` 借一位保存 `replacing`，不增加连接私有区大小。
- `max_bw` 采用 10 轮窗口最大值滤波（`CUBO_BW_WIN_ROUNDS = 10`）。**核心物理推论**：一旦发送端被长期锁在 `<= 1.0x * bw`（既不能 `refill` 又不能周期 `PROBING`），在存在任意丢包 `p` 或采样折损时，实际交付 `d <= (1 - p) * bw`，每 10 轮 `max_bw` 过期一次，吞吐就会按 `(1 - p)^(t / 10)` 呈指数级越跑越慢。

## 2. 近期关键演进

- **0.3.0 (`d3fb4f1`)**：按 `FLOW.md` 重构核心状态机与 88 字节紧凑状态布局，引入 `CUBO_RESTRICTED`、两轮降容确认 `shrink_bw`、低负载 `min_rtt` 候选上调和 `SKIM`/`REF_RTT`。
- **0.3.1 ~ 0.3.2 (`29d63e1`, `0d49d7c`)**：修复 ECN/CWR 排空增益复利叠乘与小启动窗口偶发丢包保护（`startup_guard`）。
- **0.3.3 (`2ce0591`)**：引入 `AGENTS.md` 开发约定，细化 `refill_gain` 支持轻微延迟偏移下的稀疏丢包补偿，保留 `test_sparse_loss_refill` 边界覆盖。
- **0.3.4 ~ 0.3.5 (`8b5ce20`, `50c0f91`)**：尝试解决随机丢包下路径 RTT 上移掉速问题，引入 `severe_congestion`、`low_flight_target` 和 `recovery_probe`；但当时单测仅检验末段（30s `REF_RTT` 之后）且放宽了 `seed > 0` 阈值，掩盖了中段塌缩与长时慢衰减。
- **当前修复（越跑越慢根治 + 门禁加固）**：定位并一次性修复 4 个相互放大的衰减缺陷，并补齐包级事件驱动仿真与状态空间网格不变量测试，防止后续改动再次引入慢衰减或模拟器盲区。

## 3. 已踩过的坑与禁区档案（严禁重犯）

### 坑 1：恢复态陈旧 `saved_cwnd` 砸穿窗口
- **根因**：高 BDP 随机丢包链路上，连接从 `FAST_START` 早期（如 `cwnd = 20`）起就持续停留在 `CUBO_CA_RECOVERY`。旧版 `cubo_core_ssthresh()` 即使未触发 0.9× 削减也置位 `CUBO_FLAG_EPISODE_CUT` 并锁死 `saved_cwnd = 20`；后续 `cwnd` 涨到 1282 后，只要 `srtt > min_rtt * 7/6`，就按旧 `saved_cwnd` 返回 `ssthresh = 18`，一轮把窗口砸崩。此外无 BDP 下限保护导致多次恢复反复 0.9× 削减直至跌破实际路径 BDP。
- **禁区**：未实际削减时不得锁死 `CUBO_FLAG_EPISODE_CUT`；非降容恢复中 `cwnd > saved_cwnd` 时不得沿用更小的陈旧 `saved_cwnd`；同时必须保留 `CWR` 与活跃 `shrink_bw` 的无下限 0.9× 削减和同轮不二次削减语义。
- **守护测试**：`test_no_slowdown_under_recovery_and_rtt_shift` 第 1 部分、`test_ecn_undo_and_wrap`。

### 坑 2：`CUBO_RESTRICTED` 自限速回波触发 0 丢包自锁乒乓
- **根因**：高延迟（`high`）下某轮偶发低交付（`< 0.74 * bw`）触发 `CUBO_RESTRICTED` 并将 `target_rate` 压低至 `d`。1 RTT 后，算法自己限速发出的航班回传交付 `<= d`，`finish_round()` 将其误判为新一轮瓶颈降容，再次下压 `target_rate` 并重置 `cruise(4)` 阻止探测，即使 0 丢包也会两轮一拍自锁跌到 0.2 Mbps。另外确认降容重置 `max_bw` 后，同一次 `finish_round()` 不应再把 `target_rate` 压到新 `bw` 以下。
- **禁区**：禁止把 `CUBO_RESTRICTED` / `cwnd < bdp` 造成的 1-RTT 自限速回波当成新的 `shrink_bw`；但**不要**把 `CUBO_DRAINING`（0.75×）或 `CUBO_SKIM`（0.90×）标为 `rate_capped`，否则会拖慢真实带宽骤降的收敛轮数（曾导致深缓冲 `test_bottleneck_shrink` 从 1 RTT 退化到 3 RTT）。
- **守护测试**：`test_no_slowdown_under_recovery_and_rtt_shift` 第 2 部分、`test_bottleneck_shrink_shallow_and_deep`。

### 坑 3：多阈值各自为战造出恢复死区 + 轮中误重置等待计时器
- **根因**：
  1. `refill_gain` 在 `srtt > 1.10 * min_rtt` 返回 0，而旧版 `recovery_probe` 要求 `c->queued != 0`（>15% RTT），在 **+10%~+15% RTT** 间形成无人管死区；
  2. 旧版 `recovery_probe` 要求 `in_flight <= bdp && d < 0.92 * bw`，在真实连续发送（RTT 上移时 `in_flight > bdp`）以及 1%~2% 丢包慢侵蚀（`d ≈ 0.98 * bw`）下永远不触发；
  3. 轮中 `severe_congestion()` 用累计 `round_losses` 对比尚未走完的半轮 `round_delivered`，在丢包集中于轮初时会误触发 `cruise(c, now, 1)` 反复清零 `phase_start_us`，导致整轮丢包 <2% 也永远等不到探测周期。
- **禁区**：任何新增或调整恢复/排队阈值，必须通过 `(rtt_ratio, congestion_mode)` 网格检查——稀疏丢包 100%~145% RTT 内不得出现 `1.0x` 死区；>150% 深度排队、≥2% 严重丢包、`CWR`/`LOSS`、硬限速 `policer`、`shrink_bw` 必须严格停止探测；`recovery_probe` 巡航间隔保持 4 RTT 以控制排队代价（过短如 2 RTT 会抬高稳态排队）。
- **守护测试**：`test_recovery_policy_grid_invariants`、`test_rtt_shift_under_random_loss`、`test_no_slowdown_under_recovery_and_rtt_shift` 第 3/4 部分。

### 坑 4：快速启动尾包误标 `CUBO_LIMITED` 导致长期滞留 `FAST_START`
- **根因**：`measure()` 仅检查 `packets_in_flight + acked_sacked < cwnd / 4` 判断稀疏启动；在满载但 pacing 略低于链路容量（`!is_cwnd_limited`）时，尾包瞬间在途偏低会污染整轮 `CUBO_LIMITED`，跳过 `finish_round()` 导致连接滞留在 `FAST_START` 超过 300 轮（曾导致 `seed=4` 44 秒都无法进入 `REF_RTT`）。
- **禁区**：稀疏启动判定须同时考虑 `rs_delivered`（`max(inflight + acked_sacked, rs_delivered) < cwnd / 4`），避免满载轮被尾包误标受限，同时保留 `test_sparse_startup` 保护。

### 坑 5：回合模拟器的“假象盲区”
- **根因**：`sim_step_round()` 每轮将 `queue_pkts` 归零、每轮末将 `packets_in_flight` 线性降到 0、且不扣除重传占用的 pacing 预算，容易让只适配理想回合模型的补丁过关，上真实 Linux TCP 后依然越跑越慢。
- **应对**：`tests/test_cubo.c` 已常驻包级事件驱动仿真 `test_packet_level_no_slowdown()`（有状态 FIFO 队列 + 连续在途流量 + 重传占 pacing + `interval_us = max(snd_us, ack_us)` + 60 秒 5 段无衰减与峰值 `srtt` 断言）。任何算法修改都必须同时通过回合仿真和包级仿真。

### 坑 6：稀疏判丢反复中断恢复探测，重传开销被重复扣除

- **现象**：固定 RECOVERY，R 从 100 ms 上移到 112 ms，每 100 包损失 1 包。仅反馈节奏时，旧核心在相位 0 的六段交付为 105.06、100.06、99.88、99.67、99.62、98.68 Mbps。加入窗口约束后，旧核心在深度校准后恢复，前 40 秒仍有低谷。这个回放不能确定实网掉速的成因。
- **根因**：此延迟超过一般补偿的平滑 RTT 上限。每次新增丢包都能提前结束恢复探测，交付样本扣掉重传成本后又成为下一周期的发送基准。用完整有损轮估算已消耗的重传预算，至多维护已有峰值。原始轮峰值继续决定降容和探测收益。
- **禁区**：不得用校正值升档或刷新严重拥塞、受限、排队、限速器和降容轮的峰值。深排队时即使 cwnd < BDP 也不能绕过恢复探测上限。平坦路径的既有重传补偿与探测分开，若在每个受限轮都关闭补偿，3% 和 5% 固定丢包下会在校准后继续掉速。
- **守护测试**：[独立恢复回放](tests/replay_recovery.c) 检查允许维护峰值和必须拒绝的双边界、两轮降容、10 种丢包相位及 120 秒全程分段交付。参数与限制见 [规范第 6 节](docs/FLOW.md)。

### 坑 7：浅队列竞争被当成硬限速，补偿长期关闭

- **现象**。100 Mbps、40 ms、40 包队列、1% 随机丢包与简化 ProbeBW 流共享时，原工作树在 32 组中的五段平均交付为 39.68 / 28.46 / 18.76 / 11.95 / 9.23 Mbps。无竞争时接近满速。v0.3.1 的持续补偿不受同一标记阻断。
- **根因**。队列溢出也可产生低延迟突发丢包。过早返回会把限速探测上限变成永久补偿禁令。反向实验在 v0.3.1 加入该禁令也复现了退化。直接对所有平坦有损轮补至 1.25 倍又会增加单流丢包，挤压无损对手。
- **禁区**。把已验证的交付缺口与新增容量分开。限速标记下仅在非受限轮、连续低延迟丢包且带宽比参考值低超过 2% 时进入补偿。恢复到参考值即撤消，降容重设参考，不得把这个缺口阈值当成丢包率。不能从单流限速测试推断共享瓶颈结果。
- **守护测试**。运行 [本地门禁](tests/gate.sh)。[ACK 策略](tests/policy_gate.c) 检查补偿进入、保持、退出、退避及探测确认。[共享队列](tests/shared_queue.cpp) 同时约束交付、对手和合计丢包。32 组五段更新为 41.59 / 36.21 / 29.09 / 23.32 / 18.25 Mbps，末段最差仍为 5.34 Mbps。仍存在持续下降。另 8 组浅队列有损竞争的平均合计丢包由 59160.75 增至 60405.625，用户接受此次约 2.1% 的增幅，门禁上限为 60406。此项不适用于其他场景。

### 坑 8：恢复突发触发限速误判

- **现象**。150→30→150 Mbps、150 ms、3% 丢包、seed 400 时，末 30 轮仅 31.00 Mbps。100 Mbps、12% 丢包叠加周期性 RTO 时，恢复后均速仅 6.42 Mbps。
- **根因**。连续有损时，恢复窗口或补偿本身就可能产生短时突发。仅按单轮损失超过交付的八分之一认定限速，会在低带宽参考值上限制后续探测。
- **禁区**。恢复突发仅暂缓新增限速标记，具体边界见 [FLOW](docs/FLOW.md)。禁止清除已有标记、跳过真实降容或豁免首轮突发与短 RTT 限速。
- **守护测试**。`policer_evidence` 成对检查窗口、RTT、受限损失和恢复状态。`test_wan_recovery` 在上述种子 11 轮恢复，末段 143.42 Mbps。`test_rto_tail_loss_self_healing` 恢复到 81.05 Mbps。对照 40 组恢复回放、96 组队列模拟和原限速用例。

### 坑 9：小 BDP 下限速探测反复中断

- **现象**。浅队列有损交叉组编号 15（种子 2、相位 7）末段仅 5.34 Mbps，60 秒内发起 255 次探测。峰值平滑 RTT 为 44.093 ms，未达到 40 ms 基线的 7/6 削窗条件。
- **根因**。BDP 不足 32 包时，一轮交付可能达不到严重丢包判定的样本量。已标限速的普通探测被恢复打断后只等一个 R，反复重试又以当前 B 重取参考，交付下降时补偿缺口可能随之消失。浅排队下对这种中断沿用失败探测的四个 R，编号 15 探测降至 150 次，末段升至 6.86 Mbps。
- **禁区**。不能把小样本当成无拥塞证据，不能放宽限速探测增益、修改交付样本或用持续恢复反复重置计时器。两轮等待的试验使交叉组平均合计丢包升到 59789.688，超过 59739。
- **守护测试**。`interrupted_small_probe` 检查 31/32 包、限速标记、排队、外部受限、CWR、计时与新水位。`shared_queue` 保留原门槛并锁定交叉组最差末段 ≥ 6.8 Mbps。本次五段均值 41.59 / 36.21 / 29.04 / 23.31 / 18.36 Mbps，最差末段 6.82（编号 12），仍有慢衰减。用户接受本次交叉组局部取舍，包括编号 12 第三、四段从 8.18 / 6.86 降至 6.23 / 5.52，编号 30 均速下降 0.003 Mbps，个别组丢包增加。对手均速从 68.748 降至 68.740 Mbps，平均合计丢包从 59738.906 降至 59720.312。

### 坑 10：恢复回放在 GCC 下触发符号比较告警

- **现象**。Apple Clang 本地门禁通过，GCC 在编译 `replay_recovery.c` 时因 `-Werror=sign-compare` 中止。
- **根因**。`cubo_min` 用 `typeof` 保留两个操作数的类型。枚举常量 `RATE` 为 `int`，节奏为 `cubo_u64`，比较前需要将上限扩展为同一无符号类型。
- **禁区**。不要截断节奏、改动通用宏或关闭告警。
- **守护测试**。CI 的 GCC 构建通过 `make -B test` 编译恢复回放，保留全部 40 组分段交付检查。

### 坑 11：实测脚本的接口名被当作队列参数

- **现象**。Linux CI 启用发送端接口时报告 `Invalid "txqueuelen" value`，在启动 iperf3 前退出。
- **根因**。`ip link set tx up` 中的 `tx` 匹配了 `txqueuelen` 的缩写，随后 `up` 被当作队列长度。
- **禁区**。用 `ip link set dev "$ifname" up` 明确指定设备，无需更改队列参数。
- **守护测试**。Linux CI 的 `tests/live_tcp.sh` 保留接口名 `tx`，接口启用失败时立即退出。用户态门禁不执行网络命名空间操作。

## 4. 维护约定

- 每次修复算法缺陷、调整核心阈值或发现新的模拟器/实网偏差时，按“现象 -> 根因 -> 禁区 -> 守护测试”补充到本文第 3 节，不要只写版本号或流水账。
