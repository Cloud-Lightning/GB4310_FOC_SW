# STM32G431 电调

[app_main.cpp](Source/Src/app_main.cpp) 是应用入口。[FOCController.cpp](Source/Src/FOCController.cpp) 实现电流环和位置、速度、扭矩控制。[Communication.cpp](Source/Src/Communication.cpp) 处理 CAN 命令和状态反馈。

| 节点 | 当前源码选择的控制配置 | 最近一次保存的整段实车读回 |
| --- | --- | --- |
| 1–4 号关节 | D/Q 电流环均为 Kp = 4.5、Ki = 11500 | 四个节点均对应上述关节配置 |
| 5、6 号轮毂 | 按节点 ID 使用轮控分支，关节 PI 覆盖仅作用于 1–4 号 | 两个节点读回了另一份历史构建 |

[公开电调应用 HEX](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/motor-control.hex) 从当前共享源码构建，通过已有节点 ID 选择配置。其链接起点为 `0x08006000`，应用最多 102 KiB，最后 2 KiB 预留给更新标志。使用兼容引导程序，保留板上已有参数和节点编号。需要逐字节恢复既有六块板时，应使用对应节点自己的已核验备份。本次没有刷写电调。

## 单独构建

在仓库根目录运行。使用自选 Clight 时，在首次配置中加入 `-DCL_ROOT=<绝对路径>`。查找顺序是显式指定、Windows 桌面工作区、公开固定提交。

```sh
cmake -S motor-control -B build/motor-control -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/motor-control
```

## 与参考源码的关系

整车参考提交为 `3683ebcafd5032f7a0c73e1396777540259ea33b`。公开版使用独立依赖配置、`gb4310-foc` 构建标识和自制三音提示音。更正两个文件引用的大小写；音乐专项的 USB、ADC 与 PWM 入口仅在该专项编译时启用。电调正常启动保持原来的禁能状态，普通应用不会主动播放音乐。

在相同 Release 编译选项和构建标识下，以原乐谱作对照，逐段比较目标文件机器码与重定位。1,237 个可执行段中 1,236 个相同，唯一变化为开环音频叠加函数 `FOCControl::OpenLoopSVPWM_WithMusic`。公开电调 BIN 为 67,284 字节，参考 SHA-256 为 `ad288749f6b0011b1f6c88ba3d883587b7a2d277b9b659fa133ee4111dc4ac42`（Arm GNU 13.3.1 与清单中固定的公开依赖）。
