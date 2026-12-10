# 电机提示音

[音乐专项 HEX](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/music.hex) 使用同一 GB4310 电调板、TIM1 三相 PWM、ADC 与 USB CDC，链接于 `0x08006000`。它需要板上已有兼容引导程序。该镜像开机保持禁能，只接受短音专项的控制请求。

把单个电机固定在台架，连接 USB 和驱动板电源。用串口终端打开板子的 USB CDC 端口，发送 `MUSIC_PLAY` 并以换行结束。预计依次听到 410、590、760 Hz 三个短音，总长约 0.44 秒。发送 `MUSIC_STOP` 可提前停止，完成后自动关闭三相输出。USB 返回的 `OK:MUSIC_REQUESTED` 表示命令入队。采样、驱动器故障或电流检查拒绝请求时不会发声。

专项以 20 kHz 调用相位累加与 Q15 正弦表，将交流信号加到固定的两个相位上。两个相位的峰值计数差限制在一个 PWM 周期的 0.8% 以内。nFAULT 有效、任何相的滤波电流超过 0.45 A、连续四拍没有新 ADC 样本或匹配的 CAN 禁能命令都会停止播放。声音来自电机绕组，响度随电源、电机和安装方式变化。

## 复现

从仓库根目录运行。第一组命令仅构建音乐固件。第二组使用主机 C++ 编译器捕获同一播放逻辑写给 PWM 的三路比较值。

```sh
cmake -S motor-control -B build/music -G Ninja -DCMAKE_BUILD_TYPE=Release -DGB4310_MUSIC_TEST=ON -DDIRECT_MIT_PROFILE_LABEL=gb4310-tone
cmake --build build/music
```

```sh
g++ -std=c++17 -Imotor-control/Source/Inc projects/music/host_test.cpp motor-control/Source/Src/Trig_Q15.cpp -o build/music-host
./build/music-host
```

主机窗口计算得到 406.8、587.6、761.9 Hz。间歇输出为零差分，序列末尾成功禁能，重复请求、主动停止、驱动故障、过流和采样超时也通过检查。硬件实听尚待验证。
