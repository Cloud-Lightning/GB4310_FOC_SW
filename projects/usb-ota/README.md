# USB 固件升级专项

[引导程序](bootloader/) 位于内部 Flash 起始地址。[USB CDC 测试应用](application/) 接收固件，暂存到 W25Q64，写入更新请求后重启，由引导程序校验并安装。两者从 [flash_layout.hpp](flash_layout.hpp) 取得一致的应用上限、标志页和外部 Flash 区域。

| 内部 Flash | 起始地址 | 结束地址（不含） | 容量 |
| --- | --- | --- | ---: |
| Bootloader | `0x08000000` | `0x08006000` | 24 KiB |
| USB 应用 | `0x08006000` | `0x0801F800` | 102 KiB |
| OTA 标志页 | `0x0801F800` | `0x08020000` | 2 KiB |

外部 W25Q64 的 `0x000000–0x01FFFF` 用于新包，`0x020000–0x03FFFF` 用于备份。空白板首次烧录使用[引导与应用合并 HEX](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/usb-complete.hex)。后续更新可下载[应用升级包](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/application.pkg)。

升级包包含 32 字节小端序头和有效载荷。前四个 32 位字段依次为 `0x46574154`、固件版本、有效载荷长度和 CRC32，随后为 16 个保留字节。应用有效载荷范围是 1 至 104,448 字节。

[设备端 USB 协议](application/Application/app_main.cpp) 接受 `FW_START <数据长度> <版本>`、有效载荷、`FW_VERIFY` 和 `FW_INSTALL`。发送前由上位机核对包头、长度及 CRC32，只发送包头之后的有效载荷。收到 `INSTALLING` 表示设备已接受安装请求，完成情况须在重启后读取。
