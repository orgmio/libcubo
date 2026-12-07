# Lib cubo

`libcubo` 是 `cubo` 拥塞控制算法的 C 语言 Linux 内核态模块实现。

## 🚀 快速开始

需注意，cubo作为内核模块安装时能且只接管本机的TCP发送路径。

推荐搭配`fq`或`fq_codel`调度算法，可以更好的发挥cubo的效果。

以下默认您使用`Debian`系发行版，如果希望安装在其他发行版上，可以直接问AI。

但在此之前，你需要有Root权限并确保当前内核的模块允许更改。

## ⚠ 警告

在安装中任何一步出现错误都不要继续下一步！请停在报错的位置并迅速保存重要数据。

可以询问AI也可以提交issue，出错时强行继续下一步可能会损坏内核。

### 准备依赖并获取源码

```bash
apt-get update
apt-get install -y build-essential git "linux-headers-$(uname -r)"
# 可选包 dkms
# 如果希望临时安装可以不安装dkms，但希望持久使用仍建议dkms。
git clone https://github.com/orgmio/libcubo.git
cd libcubo
```

### 作为dkms安装

一般来讲，作为dkms安装可以在内核更改时自动将模块重编译并安装，非常的省心。

但需注意，新内核也要有对应的头文件。以下命令默认您已进入源码目录，并使用root执行。

```bash
apt-get install -y dkms
make dkms-install
```

检查状态并加载模块。

```bash
uname -r
dkms status
# 应该可以看到libcubo，且对应上方内核版本的状态为installed。
# 只有added或built表示还未安装完成，不要继续下一步。
modprobe tcp_cubo
cat /sys/module/tcp_cubo/version
```

可以看到版本号就表示模块已加载，再按下方“[加载和启用](#加载和启用)”设置流控。

如果希望重启后自动加载，在使用systemd的系统上执行以下命令，并完成下方的永久启用配置。

```bash
mkdir -p /etc/modules-load.d
printf '%s\n' tcp_cubo > /etc/modules-load.d/tcp_cubo.conf
```

#### 更新dkms安装

在原来的源码目录执行。如果自己改过代码，先保存修改再拉取。

```bash
git pull --ff-only
make dkms-install
```

同版本也可以重新安装，不需要先卸载dkms。但安装成功只表示磁盘上的模块已更新，正在运行的仍可能是旧版。

完成开机加载和永久启用配置后，可以在方便的时候重启VPS让新版生效。如果不希望重启，可以先切换默认流控，再卸载旧模块。

```bash
sysctl -w net.ipv4.tcp_congestion_control=cubic
modprobe -r tcp_cubo
```

如提示模块正在使用，说明还有连接没有结束，当前SSH连接也可能在其中。

此时建议直接固化cubo，详见[加载和启用](#加载和启用)，然后重启系统。

确认卸载成功之后再执行：

```bash
modprobe tcp_cubo && sysctl -w net.ipv4.tcp_congestion_control=cubo
cat /sys/module/tcp_cubo/version
```

如版本号没有变化，也需要重载或重启才会使用新代码，不能只看版本号判断更新是否生效。

#### 移除旧版本

更新几次之后，`dkms status`里面可能会留下好几个旧版本。它们不会同时运行，但如果已经不需要回退，可以清理掉。

先确认当前运行的版本，以及当前内核已安装的版本。

```bash
uname -r
cat /sys/module/tcp_cubo/version
dkms status
```

比如当前已经运行`0.2.1`，且对应内核的`0.2.1`显示为`installed`，就可以移除不再需要的`0.2.0`。

```bash
dkms remove -m libcubo -v 0.2.0 --all
dkms status
```

将`0.2.0`换成您实际需要删除的旧版本。`--all`会移除这个版本在所有内核下的DKMS记录和构建、安装产物，如果还要启动其他内核，先确认那个内核也有需要保留的版本。

如果旧版本和下方列表一致，也可以批量清理。先核对列表，只填写不再需要的版本，不要包含当前运行或需要保留的版本。

```bash
for version in 0.1.3 0.1.5 0.1.6 0.1.7 0.1.8 0.1.9 0.1.10 0.2.0; do
    dkms remove -m libcubo -v "$version" --all || break
done
dkms status
```

清理成功后，被移除的版本应该不再出现在输出中。若提示某个版本不存在，停下来核对剩余列表再执行即可。

这里清理的是旧版本，不需要卸载正在运行的`tcp_cubo`。也不要用当前源码目录的`make dkms-uninstall`代替，它移除的是当前Makefile里指定的版本。

### 作为内核模块安装

如遇不希望在下次内核发生变更时自动重编译`libcubo`的特殊情况，建议使用本方法。

```bash
make module
# 使用下方命令加载
insmod ./tcp_cubo.ko
```

或者可以直接安装进系统模块目录。

```bash
make install
# 使用下方命令加载
modprobe tcp_cubo
```

### 加载和启用

需确认您已编译、安装并加载了cubo模块。

```bash
sysctl -w net.ipv4.tcp_congestion_control=cubo
sysctl -w net.core.default_qdisc=fq
```

执行上段命令即临时生效，运行成功之后的连接才会通过cubo流控。

重启即恢复您设置的其他流控或默认流控。

如果希望永久生效，可以执行下列命令。

```bash
mkdir -p /etc/sysctl.d
cat <<'EOF'> /etc/sysctl.d/99-cubo.conf
net.ipv4.tcp_congestion_control=cubo
net.core.default_qdisc=fq
EOF
sysctl -p /etc/sysctl.d/99-cubo.conf
# 应该可以在上方命令的输出中看到cat下方的键值对。
```

## N 关于名称

cubo来自于cubic，我希望cubo可以提供类似cubic的带宽利用率。

但是cubic偏保守，而更激进的BBR会出现带宽利用率没有cubic那么高的问题。

遂取更圆滑的cubic之意，称为`cubo`；还有一个巧合，他在西班牙语和葡萄牙语中有正方体的意思。

只不过这东西跟OpenAI那个`tibo`没有半点关系，纯属巧合。

## ⚖️ 授权和许可

该项目使用 `GPL-v2-only` 许可证授权，详见[LICENSE](LICENSE)。

这是因为Linux内核只识别GPL-v2许可证，我本来想用AGPL-v3-or-later的。

作者不对使用本项目产生的任何后果承担责任，任何形式使用本项目即视为同意本项目的所有许可条款。
