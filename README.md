# GB4310 电调与台架测试

这块 STM32G431CB 板可以驱动 GB4310 电机，也可以单独测试 CAN、外部 Flash、USB 升级和绕组发声。五个工程都在 [projects/](projects/)。[下载完整固件包](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/gb4310-firmware.zip)

## 选择工程和固件

| 用途 | 源码、接线与操作 | 可直接下载的固件 |
| --- | --- | --- |
| 通用电调，FOC、CAN 和 USB | [motor-control](projects/motor-control/) | [已有引导时更新应用](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/motor-control.hex) · [空白板用引导＋应用](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/motor-control-complete.hex) |
| FDCAN 回显 | [fdcan](projects/fdcan/) | [fdcan.hex](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/fdcan.hex) |
| W25Q64 擦写、回读校验 | [w25q64](projects/w25q64/) | [w25q64.hex](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/w25q64.hex) |
| USB CDC 升级 | [usb-ota](projects/usb-ota/) | [首次烧录](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/usb-complete.hex) · [后续升级包](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/application.pkg) |
| 电机播放三音提示 | [music](projects/music/) | [已有引导时更新应用](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/music.hex) · [空白板用引导＋应用](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/music-complete.hex) |

上表的发布附件均可匿名下载。用 STM32CubeProgrammer 打开 HEX 时，文件自带地址。电调与音乐应用从 `0x08006000` 启动。FDCAN、W25Q64 及组合 HEX 从 `0x08000000` 写入，会覆盖该地址已有的引导。使用音乐专项时，打开 USB CDC 串口发送 `MUSIC_PLAY`，播放完毕程序会关断三相 PWM。

## 恢复现有轮腿实车

最后一次整段应用区读回记录对应两份不同的固件。下表是原车恢复入口，访问者需要拥有整车私有仓库的读取权限。按板上已有节点编号选择应用，保留引导、节点编号和参数。

| 实车节点 | 原车应用 | BIN 的 SHA-256 |
| --- | --- | --- |
| 1–4 号关节，D/Q 电流环 Kp 4.5、Ki 11500 | [关节 HEX](https://github.com/Cloud-Lightning/WheelLeg_SW/raw/3683ebcafd5032f7a0c73e1396777540259ea33b/gb4310/firmware/source-matched/G431_FOC.hex) · [关节 BIN](https://github.com/Cloud-Lightning/WheelLeg_SW/raw/3683ebcafd5032f7a0c73e1396777540259ea33b/gb4310/firmware/source-matched/G431_FOC.bin) | `28c1233f957feaf98d4b0061102972a8377029657446ed61a0dd54ee6835c8da` |
| 5、6 号轮毂，按节点 ID 使用轮控分支 | [轮毂 HEX](https://github.com/Cloud-Lightning/WheelLeg_SW/raw/3683ebcafd5032f7a0c73e1396777540259ea33b/gb4310/firmware/G431_FOC.hex) · [轮毂 BIN](https://github.com/Cloud-Lightning/WheelLeg_SW/raw/3683ebcafd5032f7a0c73e1396777540259ea33b/gb4310/firmware/G431_FOC.bin) | `0e5ce7d822afe071de3c2280ab020cf60665d37215ff12bd0a1b38e09145f8c7` |

公开通用电调使用本仓的构建标识和自制三音提示，BIN 的 SHA-256 是 `ad288749f6b0011b1f6c88ba3d883587b7a2d277b9b659fa133ee4111dc4ac42`。原车两个应用使用各自的构建标识。针对原车的整机运动控制位于整车仓库的 [ESP32-S31 主控](https://github.com/Cloud-Lightning/WheelLeg_SW/tree/main/esp32_s31)。[三个应用的校验与来源](projects/motor-control/)

## 源码与依赖

自行建立 STM32G431CB 工程时，使用目标目录的启动汇编、链接脚本和 CubeMX 引脚配置。音乐专项复用电调的板级源码并启用 `GB4310_MUSIC_TEST`。电调和音乐使用 Clight 的 `g431_foc` 板级接口，其余专项使用各自的外设源码。六个目标的编译核验使用以下依赖。

| 依赖 | 核验所用版本 |
| --- | --- |
| Clight 框架 | [Clight 源码](https://github.com/Cloud-Lightning/Clight/tree/f97f1bd5dfed2984cd08ec53cc1d869a9eaa0467) |
| STM32G4 HAL 与设备头 | [STM32G4 HAL](https://github.com/STMicroelectronics/stm32g4xx-hal-driver/tree/d69997c6dcdc2d672afae31fee03713fb033c4a8) · [CMSIS Device G4](https://github.com/STMicroelectronics/cmsis-device-g4/tree/84d8c1d2e301e873bccd9f4b9a544f1930f66d42) |
| CMSIS Core 与 ST USB Device | [STM32CubeG4](https://github.com/STMicroelectronics/STM32CubeG4/tree/1e6984e6cdeb9e5c01f5badbfd18e5cf4345d02f) |
| TinyUSB | [TinyUSB 源码](https://github.com/hathach/tinyusb/tree/41a00f498e525c3b8ec0b5aa2b2744acdad799e8) |

## 验证范围

在 Windows 上使用 Arm GNU 13.3.1、CMake 3.30 和 Ninja 1.11 编译链接六个目标，核对了发布包内的 BIN、HEX 和装载地址。主机测试覆盖 256 种回显首字节、Flash 读写判定、USB 升级包长度与 CRC32，以及音乐的 PWM 波形和停止行为。公开镜像的实板收发、升级重启、运动和实际听音仍待板测。

本仓库公开阅览。原创代码许可证待定，第三方组件各自适用其上游许可。
