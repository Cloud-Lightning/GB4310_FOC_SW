# USB 固件升级专项

[引导程序](bootloader/) 位于内部 Flash 起始地址。[USB CDC 测试应用](application/) 接收固件，暂存到 W25Q64，写入更新请求后重启，由引导程序校验并安装。两者从 [flash_layout.hpp](flash_layout.hpp) 取得一致的应用上限、标志页和外部 Flash 区域。

| 内部 Flash | 起始地址 | 结束地址（不含） | 容量 |
| --- | --- | --- | ---: |
| Bootloader | `0x08000000` | `0x08006000` | 24 KiB |
| USB 应用 | `0x08006000` | `0x0801F800` | 102 KiB |
| OTA 标志页 | `0x0801F800` | `0x08020000` | 2 KiB |

外部 W25Q64 的 `0x000000–0x01FFFF` 用于新包，`0x020000–0x03FFFF` 用于备份。在仓库根目录完成[全部固件的编译](../../README.md)后，可用 Python 离线打包并校验。

```powershell
python projects/usb-ota/tools/firmware_package.py create build/usb-ota/application/usb_ota_app.bin build/usb-ota/application.pkg 1
python projects/usb-ota/tools/firmware_package.py verify build/usb-ota/application.pkg
```

包由 32 字节小端序头和有效载荷组成。前四个 32 位字段依次为 `0x46574154`、固件版本、有效载荷长度和 CRC32，随后为 16 个保留字节。应用有效载荷范围为 1 至 104,448 字节。

[USB 上传工具](tools/update_usb.py) 需要 pyserial，并在打开串口前校验包的长度和 CRC32。设备收到数据后计算暂存镜像的 CRC。设备返回 `INSTALLING` 表示已接受安装请求，完成状态须在重启后读取。离线检查已验证有效包、尺寸边界，以及损坏、截短和多余数据的拒绝。
