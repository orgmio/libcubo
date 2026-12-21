# libcubo 演进与踩坑记录

本文件为所有后续开发者和 AI 代理记录 `libcubo` 的架构现状、关键演进、已定位的典型故障与禁止重蹈的陷阱。修改 `src/cubo_core.c`、`src/tcp_cubo.c`、`include/cubo_core.h` 或测试模拟器前，先通读本文。

## 1. 当前架构概况

- 核心算法位于 `src/cubo_core.c` 与 `include/cubo_core.h`，Linux TCP 适配位于 `src/tcp_cubo.c`，设计规范见 `FLOW.md`。
- 状态机分四个阶段：`FAST_START`、`DRAIN`、`ACTIVE_PROBE`（含 `CUBO_WAIT` / `PROBING` / `CUBO_DRAINING` / `CUBO_SKIM`）、`REF_RTT`。
- `struct cubo_state` 严格受限于 **88 字节**（Linux `icsk_ca_priv` 容量），当前已满 88 字节；新增状态位须复用现有空余位段（如 `phase : 5` 仍有冗余位），严禁超出 88 字节。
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

## 4. 维护约定

- 每次修复算法缺陷、调整核心阈值或发现新的模拟器/实网偏差时，按“现象 -> 根因 -> 禁区 -> 守护测试”补充到本文第 3 节，不要只写版本号或流水账。
