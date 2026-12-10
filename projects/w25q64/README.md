# W25Q64 擦写与回读

在可擦除的 GB4310 台架板上下载[存储测试固件](https://github.com/Cloud-Lightning/GB4310_FOC_SW/releases/download/hardware/w25q64.hex)。上电后测试会擦除外部 Flash 地址 `0x000000` 开始的首个 4 KiB 扇区，写入 256 字节，再逐字节比较回读数据。

用调试器读取 `g_flash_id` 和 `g_flash_test_ok`。W25Q64 的 JEDEC ID 预期为 `0xEF4017`，全部字节相等时测试结果为 `true`。[测试入口与校验](Source/Src/System.cpp) · [板级引脚配置](flash_test.ioc)
