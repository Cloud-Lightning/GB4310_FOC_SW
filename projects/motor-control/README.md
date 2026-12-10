# GB4310 电机控制

[app_main.cpp](Source/Src/app_main.cpp) 是应用入口。[FOCController.cpp](Source/Src/FOCController.cpp) 实现电流、位置、速度和扭矩控制。[Communication.cpp](Source/Src/Communication.cpp) 处理 CAN 命令与反馈。

## 烧写哪个应用

公开版按板内已有节点 ID 选择控制配置。1–4 号关节使用 D/Q 电流环 Kp 4.5、Ki 11500，5、6 号轮毂使用轮控分支。已有兼容引导程序时，可烧写[通用应用 HEX](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/motor-control.hex)。空白板使用[引导＋应用 HEX](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/motor-control-complete.hex)。

需要恢复实车时，以下校验值对应最后一次保留的整段应用区读回。每个节点均保留原板参数和节点号，两个 BIN 的应用起始地址都是 `0x08006000`。原车下载入口位于私有整车仓库，需要该仓库读取权限。

| 应用 | BIN 字节数 | BIN SHA-256 | HEX SHA-256 |
| --- | ---: | --- | --- |
| [1–4 号关节 BIN](https://github.com/Cloud-Lightning/WheelLeg_SW/raw/3683ebcafd5032f7a0c73e1396777540259ea33b/gb4310/firmware/source-matched/G431_FOC.bin) · [HEX](https://github.com/Cloud-Lightning/WheelLeg_SW/raw/3683ebcafd5032f7a0c73e1396777540259ea33b/gb4310/firmware/source-matched/G431_FOC.hex) | 69,148 | `28c1233f957feaf98d4b0061102972a8377029657446ed61a0dd54ee6835c8da` | `76ebb4bcd79d0910c01bbc8710f8bf2bee58049a8d45384458cd9abcf5568c71` |
| [5、6 号轮毂 BIN](https://github.com/Cloud-Lightning/WheelLeg_SW/raw/3683ebcafd5032f7a0c73e1396777540259ea33b/gb4310/firmware/G431_FOC.bin) · [HEX](https://github.com/Cloud-Lightning/WheelLeg_SW/raw/3683ebcafd5032f7a0c73e1396777540259ea33b/gb4310/firmware/G431_FOC.hex) | 69,184 | `0e5ce7d822afe071de3c2280ab020cf60665d37215ff12bd0a1b38e09145f8c7` | `ce645a39ed17da52ecee455f66affde4269baf2cd588bf1dd85abcd3e96df818` |
| [公开通用版固件包](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/gb4310-firmware.zip) | 67,284 | `ad288749f6b0011b1f6c88ba3d883587b7a2d277b9b659fa133ee4111dc4ac42` | `e83801e99f839c26f8a5d982702c78eef79cebadee4dd90c0afc2e164190d189` |

公开版使用 `gb4310-foc` 构建标识、自制三音以及本仓的依赖配置。单独专项的 USB、ADC 与 PWM 入口由编译选项启用。公开版与同编译选项、同构建标识的对照源码做过机器码和重定位比较，1,237 个可执行段中有一个音频叠加函数发生变化。该对照实验只覆盖当时比较的两个构建。[原车固件的读回与复现记录](https://github.com/Cloud-Lightning/WheelLeg_SW/tree/3683ebcafd5032f7a0c73e1396777540259ea33b/gb4310/firmware)
