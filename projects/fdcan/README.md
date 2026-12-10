# FDCAN 回显

在单块 GB4310 电调板上下载[回显固件](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/fdcan.hex)。板端使用 FDCAN1，MCU 引脚为 PB8（RX）和 PB9（TX），经收发器连接总线。

向标准 ID `0x520` 发送 8 字节，接收标准 ID `0x521`。返回数据首字节加一并按字节回绕，后七个字节保持原值。[收发实现](User/bsp_fdcan.c) · [帧 ID 和长度](User/bsp_fdcan.h) · [FDCAN 初始化](Core/Src/fdcan.c)
