# 公网随机丢包回归测试

运行 `make test-wan`。该矩阵同时包含在 `make test` 和 `make test-sanitize` 中。
若存在失败项，使用 `make -k check` 可以让两套构建都执行。六组场景全部跑完后统一返回状态。

每组从初始窗口 10 包开始，MSS 1250 字节，基础 RTT 100 ms，FIFO 深度 1 BDP，
持续 60 秒。伪随机种子固定为 7。每个通过瓶颈的包（含重传）独立抽样丢弃，
随机丢包率 measured 与队列溢出 fifo_drops 分开记录。重传优先消耗发送额度。
每个基础 RTT 聚合一次反馈，保留不足一包的发送额度。此模型不模拟 Linux 的
逐包 ACK、RTO 或 SACK 恢复，不能代替实网测试。

依据 BENCHMARK.md 的长测稳定性要求，将 60 秒分成五个 12 秒段。
本测试将任一段零交付，或吞吐降至此前最佳段的一半及以下，判为 FAIL。
同时检查发送、排队、丢弃、重传和交付计数守恒。PASS 只表示这些检查通过。
没有为六组新增场景设绝对吞吐门槛。start90_rtt 记录连续五轮达到链路容量
90% 的第一轮，高丢包场景可能无法达到，仅供观察。

## 首次回归原始输出

```text
PASS WAN stability cap=50 loss=10% measured=9.96% Mbps=38.035 util=76.071% retrans=25975/254224 10.22% fifo_drops=760 peak=500 srtt_us=100042/103147/112971 inflation=1.00/1.03/1.13 start90_rtt=unreached segments= 37.526 38.818 37.709 37.624 38.501
FAIL WAN stability cap=100 loss=15% measured=14.91% Mbps=14.729 util=14.729% retrans=15480/103859 14.90% fifo_drops=0 peak=0 srtt_us=100000/100000/100000 inflation=1.00/1.00/1.00 start90_rtt=unreached segments= 34.252 18.943 9.452 5.715 5.282
PASS WAN stability cap=200 loss=1% measured=0.98% Mbps=194.399 util=97.200% retrans=15410/1181821 1.30% fifo_drops=3824 peak=2000 srtt_us=115484/118728/125045 inflation=1.15/1.19/1.25 start90_rtt=6 segments= 189.002 195.670 195.859 195.806 195.660
FAIL WAN stability cap=300 loss=20% measured=20.10% Mbps=1.776 util=0.592% retrans=2677/13335 20.07% fifo_drops=0 peak=0 srtt_us=100000/100000/100000 inflation=1.00/1.00/1.00 start90_rtt=unreached segments= 3.926 2.229 1.358 0.682 0.683
FAIL WAN stability cap=500 loss=30% measured=29.61% Mbps=0.320 util=0.064% retrans=807/2729 29.57% fifo_drops=0 peak=0 srtt_us=100000/100000/100000 inflation=1.00/1.00/1.00 start90_rtt=unreached segments= 1.030 0.198 0.175 0.108 0.090
FAIL WAN stability cap=1000 loss=50% measured=48.58% Mbps=0.073 util=0.007% retrans=411/848 48.47% fifo_drops=0 peak=0 srtt_us=100000/100000/100000 inflation=1.00/1.00/1.00 start90_rtt=unreached segments= 0.118 0.060 0.061 0.074 0.050
```
