# 电机提示音

[音乐专项 HEX](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/music.hex) 使用同一 GB4310 电调板、TIM1 三相 PWM、ADC 与 USB CDC，链接于 `0x08006000`。它需要板上已有兼容引导程序。该镜像开机保持禁能，只接受短音专项的控制请求。

把单个电机固定在台架，连接 USB 和驱动板电源。用串口终端打开板子的 USB CDC 端口，发送 `MUSIC_PLAY` 并以换行结束。预计依次听到 410、590、760 Hz 三个短音，总长约 0.44 秒。发送 `MUSIC_STOP` 可提前停止，完成后自动关闭三相输出。USB 返回的 `OK:MUSIC_REQUESTED` 表示命令入队。采样、驱动器故障或电流检查拒绝请求时不会发声。

专项以 20 kHz 调用相位累加与 Q15 正弦表，将交流信号加到固定的两个相位上。两个相位的峰值计数差限制在一个 PWM 周期的 0.8% 以内。nFAULT 有效、任何相的滤波电流超过 0.45 A、连续四拍没有新 ADC 样本或匹配的 CAN 禁能命令都会停止播放。声音来自电机绕组，响度随电源、电机和安装方式变化。

## 源码与验证

[music_test.hpp](music_test.hpp) 实现音序和 PWM 输出，[music_command.hpp](music_command.hpp) 解析播放、停止命令。[电调主工程](../motor-control/) 提供 TIM1、ADC、USB CDC 和三相输出。自行编译音乐专项时，使用相同板级配置、加入本目录的头文件，并定义 `GB4310_MUSIC_TEST=1`。

[主机波形检查](host_test.cpp) 捕获三相 PWM 比较值，测得 406.8、587.6、761.9 Hz。间歇输出为零差分，序列末尾成功禁能，重复请求、主动停止、驱动故障、过流和采样超时也通过检查。实板听音仍待验证。
