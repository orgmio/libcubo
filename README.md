# Libcubo

`libcubo` 是 `cubo` 拥塞控制协议的 C 语言 Linux 内核态模块实现。

**cubo** 是一套原生设计的现代 TCP 流量控制协议，旨在几乎任何现代网络环境（从跨国高丢包 WAN、无线聚合网络、云厂商令牌桶限速器，到 10Gbps+ 数据中心网络）上提供极致的速度与吞吐表现，同时拒绝传统算法的两难妥协：

- 拒绝 **CUBIC** 缓慢胆小的连接开启速度，以及遇到单次随机丢包就一刀砍掉 30% 窗口的脆弱表现；
- 拒绝 **BBR** 在长周期躺平、ACK 聚合、令牌桶限速或与激进流竞争时跑不满物理极限带宽的保守短板。

## 构建与测试

### 1. 运行用户态单元测试与链路仿真（无需内核头文件）

```bash
make test
```

### 2. 编译 Linux 内核模块（`tcp_cubo.ko`）

需要安装与当前运行内核版本匹配的内核开发头文件（例如 Arch Linux 为 `linux-headers`，Debian/Ubuntu 为 `linux-headers-$(uname -r)`）：

```bash
make module
```

如需指定特定内核源码/头文件目录：

```bash
make KDIR=/lib/modules/$(uname -r)/build module
```

如需按需生成 `dkms.conf` 或通过 DKMS 安装（版本号统一由 [Makefile](Makefile) 中的 `VERSION` 控制）：

```bash
make dkms.conf
# 或直接一键生成配置并注册安装 DKMS：
# sudo make dkms-install
```

### 3. 加载并启用 `cubo`

`cubo` 使用 Pacing 整形发送速率，建议配合 `fq`（Fair Queue）队列调度器使用：

```bash
sudo insmod tcp_cubo.ko
# 或安装后加载：
# sudo make install && sudo modprobe tcp_cubo

sudo sysctl -w net.core.default_qdisc=fq
sudo sysctl -w net.ipv4.tcp_congestion_control=cubo
```

验证当前可用的拥塞控制算法及实时连接遥测（模块通过 `INET_DIAG_BBRINFO` 向 `ss` 暴露估算带宽、`min_rtt` 与实时增益）：

```bash
sysctl net.ipv4.tcp_available_congestion_control
ss -tin
```

## 模块可调参数

模块加载后可通过 `/sys/module/tcp_cubo/parameters/` 实时调整以下参数：

| 参数                    | 默认值  | 说明                                                                   |
| :---------------------- | :------ | :--------------------------------------------------------------------- |
| `startup_gain`          | `704`   | `FAST_START` 快启动增益（1/256 定点数，`704 = 2.75x`）                 |
| `probe_gain`            | `276`   | `ACTIVE_PROBE` 持续主动探测增益（1/256 定点数，`276 ≈ 1.078x`）        |
| `flat_loss_pct`         | `5`     | 延迟平稳时突发丢包的微降比例（默认下降 `5%`，后续平稳立即回升）        |
| `cong_loss_pct`         | `14`    | 延迟明显升高伴随丢包（真实拥塞）时的温和退让比例（默认下降 `14%`）     |
| `hold_delay_pct`        | `175`   | 智能稳压延迟阈值（占 `min_rtt` 百分比；延迟超阈值且吞吐不涨时暂停加力）|
| `probe_rtt_interval_ms` | `10000` | `min_rtt` 基线过期周期（毫秒）                                         |
| `probe_rtt_duration_ms` | `160`   | `REF_RTT` 基线刷新持续时长（毫秒）                                     |

## 核心机制：快启动 + 持续主动探测 + 因果化丢包响应

`cubo` 完全抛弃了 CUBIC 三次方曲线和 BBR 固定 8 轮周期，采用纯定点数实现（无浮点依赖，per-socket 状态严格控制在 84 字节内以适配各版本内核 `icsk_ca_priv`）：

1. **快启动（`FAST_START`）**
   - 连接建立后直接以 `2.75x` 指数增益快速撑开管道；对不伴随排队升高的无线/线路随机丢包保持免疫，直到连续轮次实测交付带宽停止增长或出现真实队列拥塞后无缝转入持续探测。
2. **持续主动探测 + 智能稳压（`ACTIVE_PROBE`）**
   - **只要有数据在发送就持续探测**：每当链路处于活跃发送状态且排队延迟健康时，`target_rate` 随 ACK 持续平滑上探（当探测速率直接转化为更高实测带宽且延迟不涨时自动倍增探测斜率，极速吃满突发扩容带宽）。
   - **智能稳压防膨胀**：当 RTT 明显升高（默认 `> 1.75x min_rtt`）且自身交付吞吐不再增长时，自动稳住当前满载速率暂停加力，避免把深缓冲区塞出数百毫秒延迟。
3. **区分因果的丢包响应**
   - **无延迟变化的突发丢包（随机丢包 / 云端 Policer 硬限速）**：仅轻微下调 `5%` 速率；若后续轮次丢包消退或延迟依然平稳，迅速将速率加回并继续贴顶巡航。
   - **伴随延迟升高的突发丢包（真实队列溢出）**：温和退让 `14%` 以排空积压队列，绝不一刀砍掉 30% 导致带宽空窗。
4. **按需基线刷新（`REF_RTT`）**
   - 仅当 `min_rtt` 满 `10 s` 过期且持续存在排队时才短暂收敛在途包数刷新传播延迟基线；平时无排队时原地静默刷新，零吞吐损耗。

## ⚖️ 授权和许可

该项目使用 `GPL-v2-only` 许可证授权，详见 [LICENSE](LICENSE)。
