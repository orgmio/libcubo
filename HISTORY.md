## 2026-12-22 13:43:35 UTC+0800
> 排查持续丢包时 Cubo 启动和扩容探测停滞。
shared_queue.c 的丢包场景保持 CUBO_OPEN，不能代替恢复期测试。replay_recovery.c 另测持续 CUBO_RECOVERY 时的受控探测。C 核心与 MIO 的 Go 实现独立，测试结果不能直接互用。
## 2026-12-22 13:06:03 UTC+0800
> 7.0.0-1024-azure 编译失败及首次 Linux TCP 验证
Kbuild 需要 src/tcp_cubo.c，CI 还调用 tests/live_tcp.sh。两个文件均已补齐。Azure 7.0 的 rate_sample.losses 仅统计本次 ACK 新判丢包，不能直接当作整个采样区间的丢包数。已验证同版本 x86_64 头文件构建，模块加载及 TCP 冒烟测试在 Linux 7.3.10 ARM64 完成。
## 2026-12-22 12:50:34 UTC+0800
> 低延迟物理交付率补偿与仅高延迟确认降容
100 ms、100 包 FIFO、260→100 Mbps 的浅队列仿真在溢出时 RTT 仅为 110 ms，正好落入低延迟补偿区。低 RTT 不能证明丢包来自随机链路损耗。保留原降容门禁。
## 2026-12-22 12:37:22 UTC+0800
> 用户确认放宽 Cubo 私有状态上限
AGENTS.md 与 docs/FLOW.md 已同步到 104 字节，取代此前的 88 字节限制。
## 2026-12-22 12:36:11 UTC+0800
> 仅支持 Linux 7 时，Cubo 每连接私有状态能否超过 88 字节？
上游 Linux v6.12、v7.0、v7.1、v7.2 的 include/net/inet_connection_sock.h 中 icsk_ca_priv 均为 104 字节。Cubo 当前规范仍限制为 88 字节。若放宽，适配层应对照目标内核的 ICSK_CA_PRIV_SIZE 校验完整私有结构。
