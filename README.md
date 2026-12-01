# Libcubo

`libcubo` 是 `cubo` 拥塞控制协议的 C 语言 Linux 内核态模块实现。

**cubo** 是一个综合了 **CUBIC 最大带宽更大** 与 **BBR 打开连接速度更快** 的现代 TCP 流量控制协议，旨在让您在现代网络环境下获得兼顾启动速度与极限吞吐的传输体验，而不必再在两者之间二选一：

- 不必为了跑满大带宽而忍受 CUBIC 面对随机丢包或 HyStart 误判时的缓慢开窗；
- 也不必为了快速建连拉起速率而忍受 BBR 在 ACK 聚合、可变无线链路或与 CUBIC 流竞争时跑不满的问题。

---

## 核心设计：阶段协同 + Pacing 整形

`cubo` 采用定点数实现（无浮点依赖，per-socket 状态严格控制在 88 字节内以适配各版本内核的 `icsk_ca_priv`），核心状态机由 4 个协同阶段组成：

| 阶段            | 灵感来源          | 核心策略                                                                                                                                                                                | 退出条件                                                                 |
| :-------------- | :---------------- | :-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | :----------------------------------------------------------------------- |
| **`STARTUP`**   | BBR Startup       | 以 `2.885x`（`739/256`）指数级 Pacing 与窗口增益快速打开管道；容忍轻量级随机丢包不误退出                                                                                                | 连续 3 轮带宽增长 `< 25%`，或出现伴随高队列延迟的持续重度丢包（`>= 5%`） |
| **`DRAIN`**     | BBR Drain         | 以 `0.50x` Pacing 排空启动阶段残留的瓶颈队列，将 `cwnd` 锚定在实测 `BDP`                                                                                                                | `inflight <= BDP` 或达到最大排空轮次上限                                 |
| **`CRUISE`**    | Paced CUBIC       | 按 RFC 9438 CUBIC 曲线持续探测瓶颈极限带宽，配合 `+6.25%` 平滑 Pacing 余量、非拥塞丢包 `0.85 * BDP` 保护下限、新带宽 BDP 追赶与可配置延迟软刹车（默认 `2.5x min_rtt` 且排队 `> 40 ms`） | `min_rtt` 过期（默认 `10 s`）且存在明显排队时进入 `PROBE_RTT`            |
| **`PROBE_RTT`** | BBRv2/v3 ProbeRTT | 仅在确实检测到队列抬升时触发；温和收敛至 `max(4, BDP/2)` 持续 `200 ms`，结束后恢复原 `cwnd`                                                                                             | 完成 RTT 探测后返回 `CRUISE`                                             |

---

## 目录结构

- [include/cubo_compat.h](include/cubo_compat.h)：内核态（`__KERNEL__`）与用户态可移植类型及 64 位除法兼容层
- [include/cubo_core.h](include/cubo_core.h)：核心数据结构、状态机接口与遥测函数声明
- [src/cubo_core.c](src/cubo_core.c)：纯定点 `cubo` 拥塞控制核心实现（内核模块与用户态测试共用）
- [src/tcp_cubo.c](src/tcp_cubo.c)：Linux 内核 TCP 拥塞控制模块封装（兼容 Linux 5.x / 6.x / 7.x `tcp_congestion_ops` 接口）
- [tests/test_cubo.c](tests/test_cubo.c)：核心算法单元测试与多场景离散轮次链路仿真测试
- [Kbuild](Kbuild) / [Makefile](Makefile)：内核模块编译、统一版本号（`VERSION`）、用户态测试与按需生成 `dkms.conf` 配置

---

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

验证当前可用的拥塞控制算法及实时连接遥测（模块通过 `INET_DIAG_BBRINFO` 向 `ss` 暴露估算带宽、`min_rtt` 与增益）：

```bash
sysctl net.ipv4.tcp_available_congestion_control
ss -tin
```

---

## 模块可调参数

模块加载后可通过 `/sys/module/tcp_cubo/parameters/` 实时调整以下参数：

| 参数                    | 默认值  | 说明                                                       |
| :---------------------- | :------ | :--------------------------------------------------------- |
| `startup_gain`          | `739`   | `STARTUP` 阶段增益（1/256 定点数，`739 ≈ 2.885x`）         |
| `probe_gain`            | `272`   | `CRUISE` 阶段低排队时的 Pacing 探测余量（`272 = 1.0625x`） |
| `delay_brake_pct`       | `250`   | 延迟软刹车阈值（占 `min_rtt` 的百分比；`0` 表示关闭）      |
| `probe_rtt_interval_ms` | `10000` | `min_rtt` 过期周期（毫秒）                                 |
| `probe_rtt_duration_ms` | `200`   | `PROBE_RTT` 持续时长（毫秒）                               |
| `tcp_friendliness`      | `1`     | 是否启用 RFC 9438 Reno 友好下限                            |
| `fast_convergence`      | `1`     | 是否启用 RFC 9438 丢包快速收敛                             |

---

## ⚖️ 授权和许可

该项目使用 `GPL-v2-only` 许可证授权，详见 [LICENSE](LICENSE)。
