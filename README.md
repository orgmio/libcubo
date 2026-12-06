# Lib cubo

`libcubo` 是 `cubo` 拥塞控制协议的 C 语言 Linux 内核态模块实现。

**cubo** 是一套原生设计的现代 TCP 流量控制协议，旨在几乎任何现代网络环境（从跨国高丢包 WAN、无线聚合网络、云厂商令牌桶限速器，到数据中心网络）上提供极致的速度与吞吐表现，同时拒绝传统算法的两难妥协：

- **CUBIC** 缓慢胆小的连接开启速度，以及遇到单次随机丢包就一刀砍掉很大窗口的脆弱表现。
- **BBR** 在长周期躺平、ACK 聚合、令牌桶限速或与激进流竞争时跑不满物理极限带宽的短板。

而**cubo**拥塞控制算法：

## 工作原理

`cubo` 完全抛弃了 CUBIC 三次方曲线和 BBR 固定 8 轮周期，采用纯定点数实现（无浮点依赖，per-socket 状态严格控制在 84 字节内以适配各版本内核 `icsk_ca_priv`）：

1. **快启动（`FAST_START`）**
   - 连接建立后直接以 `2.89x` 指数增益快速撑开管道；对不伴随排队升高的无线/线路随机丢包保持免疫，直到连续轮次实测交付带宽停止增长或出现真实队列拥塞后无缝转入持续探测。
2. **持续主动探测 + 智能稳压（`ACTIVE_PROBE`）**
   - **按交付反馈加速**。链路活跃且排队延迟低时，从已验证速率加 2% 探测。若新增交付速率达到本次增量的一半，且探测期间没有观察到丢包或排队，就采用新交付速率，依次尝试加 4% 和 8%。探测失败时回到上一档已验证速率。
   - **固定限速识别**。RTT 平稳且加速伴随丢包时，若连续 3 个探测轮次的交付速率相对首轮波动不超过 1%，且发送速率累计增加至少 3%，就按平台速率的 101% 发送。重探间隔从 1 秒开始，失败后逐次延长至最多 8 秒；巡航时若已观察到交付增长且没有丢包，就提前恢复主动探测。基线 RTT 不超过 2 ms 时，观察到丢包后，会先把发送上限压到近期实测交付带宽的 103%，减少确认平台前的超限流量。
   - **低 RTT 丢包恢复**。RTT 不超过 2 ms 时，遇到丢包先按近期实测交付速率巡航。TCP 退出恢复且连续两轮无丢包后，再从加 2% 开始探测。反复遇到丢包会延长最短等待时间，最高为 16 个基线 RTT（按毫秒计，单轮至少 1 ms）。
   - **智能稳压防膨胀**：当 RTT 明显升高（默认 `> 1.75x min_rtt`）且自身交付吞吐不再增长时，自动稳住当前满载速率暂停加力，避免把深缓冲区塞出数百毫秒延迟。
3. **区分因果的丢包响应**
   - **无延迟变化的突发丢包（随机丢包 / 云端 Policer 硬限速）**：先下调 `1–2%` 速率（默认 `2%`），再观察一个完整 RTT 轮次。若丢包率相对降幅不足 `25%`，恢复试降前的速率，随后 `1 秒` 内继续发送并暂停因平坦 RTT 下的丢包而降速。排队延迟和 ECN 仍会触发拥塞处理。
   - **伴随延迟升高的突发丢包（真实队列溢出）**：温和退让 `14%` 以排空积压队列，绝不一刀砍掉 30% 导致带宽空窗。
4. **按需基线刷新（`REF_RTT`）**
   - 仅当 `min_rtt` 满 `10 s` 过期且持续存在排队时才短暂收敛在途包数刷新传播延迟基线；平时无排队时原地静默刷新，零吞吐损耗。

## 快速开始

**长期使用推荐 DKMS。** 内核升级时，DKMS 可用新内核的头文件自动重建 Cubo 模块。

| 使用场景                       | 安装方式                                |
| ------------------------------ | --------------------------------------- |
| 长期使用，内核会升级           | **[DKMS 安装（推荐）](#dkms-安装推荐)** |
| 只为当前内核安装，之后手动维护 | [直接安装](#直接安装)                   |
| 临时试跑或调试                 | [临时加载](#临时加载)                   |

### 安装前准备

准备 C 编译器、`make` 和与当前运行内核匹配的开发头文件。用 `uname -r` 查看内核版本，确认 `/lib/modules/$(uname -r)/build` 指向对应的构建目录。以下命令均在项目源码目录执行。

### DKMS 安装（推荐）

先通过发行版的软件包管理器安装 DKMS，再运行以下命令。

```bash
sudo make dkms-install && sudo modprobe tcp_cubo
```

升级内核时也要安装对应版本的开发头文件。可以用 `dkms status` 查看 `libcubo` 为哪些内核完成了安装。

### 直接安装

将模块安装到当前内核的系统模块目录。切换内核后，需为新内核重新安装。

```bash
sudo make install && sudo modprobe tcp_cubo
```

### 临时加载

从源码目录直接加载编译产物。建议用于临时测试。

```bash
make module && sudo insmod ./tcp_cubo.ko
```

### 启用与验证

模块加载成功后，将 Cubo 设为新建 TCP 连接的默认拥塞控制算法。Cubo 使用 pacing 整形发送速率，建议将默认队列调度器设为 `fq`。

```bash
sudo sysctl -w net.core.default_qdisc=fq
sudo sysctl -w net.ipv4.tcp_congestion_control=cubo
sysctl net.ipv4.tcp_congestion_control
```

最后一条应显示 `cubo`。也可以用 `sysctl net.ipv4.tcp_available_congestion_control` 查看可用算法。建立新连接后，用 `ss -tin` 查看算法及模块通过 `INET_DIAG_BBRINFO` 提供的估算带宽、`min_rtt` 和增益。

#### 重启后自动启用

使用 DKMS 或直接安装的 systemd 系统，可以在 `/etc/modules-load.d/tcp_cubo.conf` 中写入一行 `tcp_cubo`，让系统开机加载模块。再将以下设置写入 `/etc/sysctl.d/90-tcp-cubo.conf`。

```txt
net.core.default_qdisc = fq
net.ipv4.tcp_congestion_control = cubo
```

重启后用 `sysctl net.ipv4.tcp_congestion_control` 确认默认算法。

## 更新

用 Git 克隆的用户可在源码目录执行 `git pull --ff-only`。如果有本地修改，先妥善保存。用源码压缩包安装的用户可解压新版并进入新目录。获取新版源码后，按原安装方式选择下面的小节。

### 更新 DKMS 安装

用 `dkms status` 查看已登记的 `libcubo` 版本，与新版 [Makefile](Makefile) 中的 `VERSION` 比较。若同版本已登记，先运行 `sudo make dkms-uninstall`，再执行下面的步骤。版本号已变化时，直接执行下面的步骤。

```bash
sudo make dkms-install
sudo sysctl -w net.ipv4.tcp_congestion_control=cubic
sudo rmmod tcp_cubo
sudo modprobe tcp_cubo
sudo sysctl -w net.ipv4.tcp_congestion_control=cubo
```

### 更新直接安装的模块

```bash
sudo make install
sudo sysctl -w net.ipv4.tcp_congestion_control=cubic
sudo rmmod tcp_cubo
sudo modprobe tcp_cubo
sudo sysctl -w net.ipv4.tcp_congestion_control=cubo
```

### 更新临时加载的模块

```bash
make module
sudo sysctl -w net.ipv4.tcp_congestion_control=cubic
sudo rmmod tcp_cubo
sudo insmod ./tcp_cubo.ko
sudo sysctl -w net.ipv4.tcp_congestion_control=cubo
```

如果更新前模块就未加载，跳过 `rmmod`，直接执行对应小节的加载命令，再启用 Cubo。若 `rmmod` 提示模块仍在使用，等现有 Cubo 连接结束后，从 `rmmod` 那一步重试。也可以在新版已安装到系统模块目录后安排重启，再按[启用与验证](#启用与验证)检查。

## 进阶构建与测试

- 用 `make KDIR=/path/to/kernel/build module` 指定内核构建目录。
- 用 `make dkms.conf` 单独生成 DKMS 配置。模块版本来自 [Makefile](Makefile)。
- 用 `make test` 或等价的 `make check` 运行用户态单元测试与链路仿真。这些测试无需内核头文件。实际链路表现需在目标环境验证。

## 模块可调参数

模块加载后可通过 `/sys/module/tcp_cubo/parameters/` 实时调整以下参数：

| 参数                    | 默认值  | 说明                                                                    |
| :---------------------- | :------ | :---------------------------------------------------------------------- |
| `startup_gain`          | `709`   | `FAST_START` 快启动增益（1/256 定点数，`709 ≈ 2.77x`）                  |
| `probe_gain`            | `340`   | `ACTIVE_PROBE` 持续主动探测增益（1/256 定点数，`340 ≈ 1.33x`）          |
| `plateau_rounds`        | `2`     | 确认固定限速平台所需的连续探测轮次，取值 `2–31`                         |
| `flat_loss_pct`         | `1`     | 延迟平稳时的试降比例，取值 `1–2`（百分比）                              |
| `cong_loss_pct`         | `10`    | 延迟明显升高伴随丢包（真实拥塞）时的温和退让比例（默认下降 `10%`）      |
| `hold_delay_pct`        | `225`   | 智能稳压延迟阈值（占 `min_rtt` 百分比；`0` 为关闭稳压限制）             |
| `probe_rtt_interval_ms` | `15000` | `min_rtt` 基线过期周期（毫秒）                                          |
| `probe_rtt_duration_ms` | `120`   | `REF_RTT` 基线刷新持续时长（毫秒）                                      |

通常，cubo预设的字段已是我们测试得出的最优结果。如果我们的测试跟您的环境有出入，您可以参照上述表格修改参数以达到最佳效果。

## N 关于名称

cubo来自于cubic，我希望cubo可以提供类似cubic的带宽利用率。

但是cubic偏保守，而更激进的BBR会出现带宽利用率没有cubic那么高的问题。

遂取更圆滑的cubic之意，称为`cubo`；还有一个巧合，他在西班牙语和葡萄牙语中有正方体的意思。

只不过这东西跟OpenAI那个`tibo`没有半点关系，纯属巧合。

## ⚖️ 授权和许可

该项目使用 `GPL-v2-only` 许可证授权，详见[LICENSE](LICENSE)。

这是因为Linux内核只识别GPL-v2许可证，我本来想用AGPL-v3-or-later的。
