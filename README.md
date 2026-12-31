# CUBO FC

`libcubo` 是 `cubo` 拥塞控制算法的 C 语言 Linux 内核态模块实现。

按理来讲支持Linux6及以上，但实际只在Linux7测试过。

## 🚀 快速开始

转到[安装教程](https://github.com/orgmio/libcubo/tree/main/docs/INSTALL&UPDATE.md)以获取详细信息。

## N 关于名称

cubo来自于cubic，我希望cubo可以提供类似cubic的带宽利用率。

但是cubic偏保守，而更激进的BBR会出现带宽利用率没有cubic那么高的问题。

遂取更圆滑的cubic之意，称为`cubo`；还有一个巧合，他在西班牙语和葡萄牙语中有正方体的意思。

只不过这东西跟OpenAI那个`tibo`没有半点关系，纯属巧合。

## ⚖️ 授权和许可

该项目使用 `GPL-v2-only` 许可证授权，这是因为Linux内核只识别GPL-v2许可证，详见[LICENSE](LICENSE)。

如果您希望净室重写，cubo的规范以MIT许可授权，您可以随意享用这份成果。

作者不对使用本项目产生的任何后果承担责任，任何形式使用本项目即视为同意本项目的所有许可条款。
