## 🚀 安装教程

需注意，cubo作为内核模块安装时能且只接管本机的TCP发送路径。

推荐搭配`fq`或`fq_codel`调度算法，可以更好的发挥cubo的效果。

以下默认您使用`Debian`系发行版，如果希望安装在其他发行版上，可以直接问AI。

但在此之前，你需要有Root权限并确保当前内核的模块允许更改。

## ⚠ 警告

在安装中任何一步出现错误都不要继续下一步！请停在报错的位置并迅速保存重要数据。

可以询问AI也可以提交issue，出错时强行继续下一步可能会损坏内核。

## 准备依赖并获取源码

```bash
apt-get update
apt-get install -y build-essential git "linux-headers-$(uname -r)"
# 可选包 dkms
# 如果希望临时安装可以不安装dkms，但希望持久使用仍建议dkms。
git clone https://github.com/orgmio/libcubo.git
cd libcubo
```

### 作为dkms安装

一般来讲，作为dkms安装可以在内核更改时自动将模块重编译并安装，非常的省心，所以本项目默认使用dkms。

以下命令默认您已进入源码目录，并使用root执行。

```bash
apt-get install -y dkms
make dkms-install

uname -r
dkms status

modprobe tcp_cubo
cat /sys/module/tcp_cubo/version
# 应该可以看到libcubo，且对应上方内核版本的状态为installed。
# 只有added或built表示还未安装完成，不要继续下一步。
mkdir -p /etc/modules-load.d
printf '%s\n' tcp_cubo > /etc/modules-load.d/tcp_cubo.conf
```

### 更新dkms安装

在原来的源码目录执行。如果自己改过代码，先保存修改再拉取。

```bash
git pull --ff-only
make dkms-install
```

安装新版完毕后直接重启系统就可以应用了。

### 移除旧版本

更新几次之后，`dkms status`里面可能会留下好几个旧版本。

它们不会同时运行，但如果已经不需要回退，可以清理掉。

```bash
cat /sys/module/tcp_cubo/version #当前运行的
dkms status #所有已安装的
```

比如当前已经运行`0.2.1`，且对应内核的`0.2.1`显示为`installed`，就可以移除不再需要的`0.2.0`。

```bash
dkms remove -m libcubo -v 0.2.0 --all
dkms status
```

将`0.2.0`换成您实际需要删除的旧版本。`--all`会移除这个版本在所有内核下的DKMS记录和构建、安装产物。

如果旧版本太多也可以批量清理，下方假设您装有0.1.5～0.1.9的多个版本。

```bash
for version in 0.1.5 0.1.6 0.1.7 0.1.8 0.1.9; do
    dkms remove -m libcubo -v "$version" --all || break
done
dkms status
```

清理成功后，被移除的版本应该不再出现在输出中。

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
```
