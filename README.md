# GB4310 电调与台架测试

基于 STM32G431CB 的轮腿机器人电调，以及四项可独立运行的台架实验。[下载完整固件包](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/gb4310-firmware.zip) · [查看全部发布附件](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/tag/hardware)

| 工程与源码 | 用途 | 可烧写固件 |
| --- | --- | --- |
| [电机控制](motor-control/) | FOC、CAN 和 USB。1–4 号关节使用 PI 4.5 / 11500，5、6 号轮毂按已有节点 ID 走轮控分支。 | [电调应用 HEX](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/motor-control.hex) · [空白板组合 HEX](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/motor-control-complete.hex) |
| [FDCAN 回显](projects/fdcan/) | 向标准 ID <code>0x520</code> 发 8 字节，在 <code>0x521</code> 检查首字节加一、其余不变。 | [回显 HEX](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/fdcan.hex) |
| [W25Q64 读写](projects/w25q64/) | 擦除外部 Flash 第一个 4 KiB 扇区，写入并回读 256 字节，检查 <code>g_flash_test_ok</code>。 | [存储测试 HEX](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/w25q64.hex) |
| [USB 升级](projects/usb-ota/) | 首次安装引导和测试应用，随后经 USB CDC 和 W25Q64 更新应用。 | [合并 HEX](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/usb-complete.hex) · [升级包](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/application.pkg) |
| [电机提示音](projects/music/) | 独立专项镜像，USB 命令触发三段短音，播放完自动关闭三相 PWM。 | [音乐应用 HEX](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/music.hex) · [空白板组合 HEX](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/music-complete.hex) |

电调和音乐镜像均是从 `0x08006000` 运行的应用，需要兼容的引导程序。空白板组合 HEX 含本仓库引导和对应应用，已经核对向量、链接地址和标志页边界，尚待首次上板验收。实车最后读回的关节和轮毂镜像不同，选用固件前请核对节点及[电调说明](motor-control/)。用于空白板的 FDCAN、W25Q64、USB 合并 HEX 从 `0x08000000` 写入，会覆盖这个地址原有的引导程序。HEX 自带地址。完整 ZIP 同时提供各项 BIN、引导程序和 USB 应用的独立 HEX、装载地址、校验清单及第三方许可文本。

## 从源码编译

需要 Git、Python 3.9 或更高版本、CMake 3.22 或更高版本、Ninja 和 Arm GNU Toolchain。将工具加入 PATH 后运行以下命令。

```sh
git clone https://github.com/Cloud-Lightning/GB4310_FOC_SW.git
cd GB4310_FOC_SW
python build.py
```

首次配置从公开仓库获取固定提交的 ST、TinyUSB 和 Clight 依赖。六个目标共用 `.deps/` 缓存；Windows 优先使用 `%USERPROFILE%/Desktop/Clight`。各项目的 ELF 位于 `build/` 下，发布附件位于 `build/firmware/`。仅编译可用 `python build.py --build-only`。如自装工具链的许可汇编不在发行版默认路径，可通过 `GB4310_TOOLCHAIN_NOTICE` 指定该文本。[依赖及固定提交](cmake/fetch_dependencies.py)

## 验证范围

Windows、Arm GNU 13.3.1、CMake 3.30 和 Ninja 1.11 已完成六个目标的编译链接及 HEX/BIN 校验。主机测试覆盖了全部 256 种回显首字节、Flash 读写结果判定、USB 升级包的长度与 CRC32，以及音乐的三相 PWM 写入、间歇和停止。USB 应用与电调使用同一版 TinyUSB；针对这组公开镜像的硬件收发、升级重启、运动和实际听音仍待板测。

本仓库公开阅览，原创代码的许可证待定。第三方组件各自适用其上游许可。
