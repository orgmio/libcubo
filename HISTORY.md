## 2026-12-30 22:23:31 UTC+0800

> 作者确认 Cubo 的微调优先级，避免后续 AI 为追求跨算法公平性而削弱带宽竞争能力。

遵循 `docs/FLOW.md` 的设计目标，在现代网络环境下持续压榨最大带宽，以接收端实际有效吞吐衡量收益。后续微调按以下顺序取舍。

1. **起速快**，尽快填满链路。
2. **持续高吞吐**，避免随机丢包和 RTT 抖动造成误判。
3. **主动争取带宽**，及时发现扩容和竞争流释放的容量。
4. **控制无效重传**，避免过度发送反过来损害有效吞吐。

跨算法公平性作为观察指标，保留现有测试和门禁，如实报告各流吞吐。不要仅为了给 CUBIC 等竞争流让出带宽而降低 Cubo 的有效吞吐。

## 2026-12-26 18:04:00 UTC+0800

> 复查 Linux 7.1+ `tcp_congestion_ops` 的空闲重启回调 ABI

Linux 7.1+ 将 `CA_EVENT_TX_START` 从通用 `.cwnd_event(sk, ev)` 拆分为独立回调 `void (*cwnd_event_tx_start)(struct sock *sk)`，且 `tcp_ca_event()` 在 `event == CA_EVENT_TX_START` 时会直接调用 `cwnd_event_tx_start` 并 `return`，不再落回 `.cwnd_event`。适配层必须按 `Kbuild` 探测出的 `CUBO_HAVE_CWND_EVENT_TX_START` 分别挂载 `.cwnd_event_tx_start`（7.1+）与 `.cwnd_event`（≤ 7.0），否则在 7.1+ 上 `idle_restart` 不会触发。

## 2026-12-23 13:34:07 UTC+0800

> 排查 96→260 Mbps 固定 RTT 下的 37.21% 重传

CUBO_TRACE=1 make test 可看逐轮发送。扩容第 3 轮把 2600 交付和 877 溢出合并成 347.7 Mbps，后 445 轮持续丢包。整轮溢出保护后全程重传 42451/1349842（3.14%），启动/扩容 5/4 RTT，后 445 轮 260 Mbps。前 5 轮重传为零，但第 5 轮丢 2199 包，第 6 轮才重发。模拟器无乱序或超时，峰值发送按 100 ms 统计，队列 400 包在 260 Mbps 下折合 15.38 ms，未加入反馈 RTT。24 MiB 模拟接收窗口结果相同。MIO QUIC 与 BBR 实网未验证。

## 2026-12-23 13:29:26 UTC+0800

> libcubo 2.0.6 同步 MIO 的启动与探测制动

shared_queue 每 RTT 只给一次聚合 ACK，超过半个 RTT 的短窗会重置，不能验证 ¼ RTT 制动。密集 ACK 覆盖见 tests/test_cubo.c。96→260 Mbps 场景固定 RTT，启动/扩容为 5/2 RTT，但重传为 779620/2095135（37.21%）。该项只按起速和扩容时间判定通过，需另查重传。MIO 的 310 Mbps 是 QUIC 实测，不能用作 Linux TCP 的验证结果。

## 2026-12-23 10:59:35 UTC+0800

> 同 VPS 实测 mio（219下/4上）大幅落后 Hysteria2+BBR（380下/31上），排查 Cubo 越改越慢的根因并加固电子围栏。
> 多层防御补丁叠加导致公网吞吐塌陷：1) `ACTIVE_PROBE` 窗口写成 `BDP+32ms` 在 150~200ms 高 RTT 下缩至 ~1.16 BDP；2) `low_loss()` 要求 100% 包有 RTT 且零包超 `1.10 R`，公网无 RTT SACK 和单包抖动会废掉补偿；3) 无排队 `CUBO_RECOVERY` 被锁死在 `1.00x/1.25x` 且禁止升档，无排队 8% 丢包冻结探测；4) Linux `sample_lost==0` 仅在轮末补偿导致探测在 `1.25 R` 误判失败。已统一改为按真实排队拥塞（`HIGH`/`SEVERE`/`shallow` 或 `srtt > 1.25 R`）判退让，并在 `AGENTS.md` 新增电子围栏与弱网多 ACK 回放门禁。

## 2026-12-22 13:43:35 UTC+0800

> 排查持续丢包时 Cubo 启动和扩容探测停滞。
> shared_queue.c 的丢包场景保持 CUBO_OPEN，不能代替恢复期测试。replay_recovery.c 另测持续 CUBO_RECOVERY 时的受控探测。C 核心与 MIO 的 Go 实现独立，测试结果不能直接互用。

## 2026-12-22 13:06:03 UTC+0800

> 7.0.0-1024-azure 编译失败及首次 Linux TCP 验证
> Kbuild 需要 src/tcp_cubo.c，CI 还调用 tests/live_tcp.sh。两个文件均已补齐。Azure 7.0 的 rate_sample.losses 仅统计本次 ACK 新判丢包，不能直接当作整个采样区间的丢包数。已验证同版本 x86_64 头文件构建，模块加载及 TCP 冒烟测试在 Linux 7.3.10 ARM64 完成。

## 2026-12-22 12:50:34 UTC+0800

> 低延迟物理交付率补偿与仅高延迟确认降容
> 100 ms、100 包 FIFO、260→100 Mbps 的浅队列仿真在溢出时 RTT 仅为 110 ms，正好落入低延迟补偿区。低 RTT 不能证明丢包来自随机链路损耗。保留原降容门禁。

## 2026-12-22 12:37:22 UTC+0800

> 用户确认放宽 Cubo 私有状态上限
> AGENTS.md 与 docs/FLOW.md 已同步到 104 字节，取代此前的 88 字节限制。

## 2026-12-22 12:36:11 UTC+0800

> 仅支持 Linux 7 时，Cubo 每连接私有状态能否超过 88 字节？
> 上游 Linux v6.12、v7.0、v7.1、v7.2 的 include/net/inet_connection_sock.h 中 icsk_ca_priv 均为 104 字节。Cubo 当前规范仍限制为 88 字节。若放宽，适配层应对照目标内核的 ICSK_CA_PRIV_SIZE 校验完整私有结构。
