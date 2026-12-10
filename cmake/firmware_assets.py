"""Collect the six STM32G431 builds as verified Intel HEX and raw binaries."""

import argparse
import hashlib
import importlib.util
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo


FLASH = 0x08000000
APP = 0x08006000
FLAG = 0x0801F800
END = 0x08020000
# Build directory, ELF stem, release filename stem, load address, exclusive limit.
TARGETS = (
    ("motor-control", "G431_FOC", "motor-control", APP, FLAG),
    ("fdcan", "fdcan_echo", "fdcan", FLASH, END),
    ("w25q64", "flash_test", "w25q64", FLASH, END),
    ("music", "G431_FOC", "music", APP, FLAG),
    ("usb-ota/bootloader", "ota_bootloader", "usb-bootloader", FLASH, APP),
    ("usb-ota/application", "usb_ota_app", "usb-application", APP, FLAG),
)


def ihex_image(text):
    memory = {}
    record_base = 0
    ended = False
    for line in text.splitlines():
        if ended or not line.startswith(":"):
            raise ValueError("Malformed Intel HEX or data after EOF")
        data = bytes.fromhex(line[1:])
        if len(data) < 5 or len(data) != data[0] + 5 or sum(data) & 255:
            raise ValueError("Incorrect record length or checksum")
        offset, kind = int.from_bytes(data[1:3], "big"), data[3]
        payload = data[4:-1]
        if kind == 0:
            for index, value in enumerate(payload, record_base + offset):
                if index in memory:
                    raise ValueError(f"Overlapping HEX address {index:#x}")
                memory[index] = value
        elif kind == 4 and len(payload) == 2 and offset == 0:
            record_base = int.from_bytes(payload, "big") << 16
        elif kind == 2 and len(payload) == 2 and offset == 0:
            record_base = int.from_bytes(payload, "big") << 4
        elif kind == 1 and not payload and not offset:
            ended = True
        elif kind not in (3, 5) or len(payload) != 4 or offset != 0:
            raise ValueError(f"Invalid Intel HEX record {kind}")
    if not ended or not memory:
        raise ValueError("Incomplete Intel HEX")
    return memory


def arm_toolchain(build):
    cache = (build / "motor-control" / "CMakeFiles").glob("*/CMakeCCompiler.cmake")
    compiler = next((m[1] for file in cache if (m := re.search(
        r'set\(CMAKE_C_COMPILER "([^"]+)"\)', file.read_text(encoding="utf8")))), None)
    gcc = Path(shutil.which(compiler or "arm-none-eabi-gcc") or compiler or "")
    objcopy = shutil.which("arm-none-eabi-objcopy", path=str(gcc.parent)) or shutil.which("arm-none-eabi-objcopy")
    if not objcopy:
        raise ValueError("arm-none-eabi-objcopy is needed to export the linked ELF files")
    return Path(objcopy).resolve()


def collect(root, build, toolchain_notice=None):
    root, build = Path(root).resolve(), Path(build).resolve()
    objcopy = arm_toolchain(build)
    config = (build / "motor-control" / "CMakeCache.txt").read_text(encoding="utf8")
    deps = Path(re.search(r"^GB4310_DEPS_DIR:PATH=(.+)$", config, re.M)[1].strip())
    ota_file = root / "projects/usb-ota/tools/firmware_package.py"
    spec = importlib.util.spec_from_file_location("gb4310_ota", ota_file)
    ota = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ota)

    with TemporaryDirectory(dir=build) as tmp:
        staging = Path(tmp) / "contents"
        staging.mkdir()
        decoded = {}
        lines = ["# GB4310 固件下载", "",
                 "每项可独立选择。STM32CubeProgrammer 可以直接打开 HEX；选用 BIN 时手动填写表内地址。",
                 "裸板首次烧录时，电调选择 motor-control/motor-control-complete.hex，音乐选择 music/music-complete.hex。两者均带引导程序。",
                 "已有兼容引导程序时，可单独更新从 0x08006000 运行的电调或音乐应用。",
                 "motor-control 是当前电调源码构建的应用。原车 1–4 号关节与 5–6 号轮毂的已验证电流环配置不同，请按节点核对。",
                 "USB 升级专项首次安装可直接使用 usb-ota/usb-complete.hex。它同时包含专项引导与测试应用，保留标志页。",
                 "后续通过 USB 更新时选择 usb-ota/application.pkg。", "",
                 "| 固件 | 用途 | BIN 起始地址 | HEX |", "|---|---|---|---|"]
        purposes = ["电调 FOC / Direct-MIT", "CAN 回显", "W25Q64 外部 Flash 读写", "电机绕组发声",
                    "USB 升级引导", "USB CDC 升级测试应用"]
        for (target, stem, asset, start, limit), use in zip(TARGETS, purposes):
            elf = build / target / (stem + ".elf")
            folder = staging / target
            folder.mkdir(parents=True)
            hexpath, binpath = folder / (asset + ".hex"), folder / (asset + ".bin")
            for fmt, out in (("ihex", hexpath), ("binary", binpath)):
                subprocess.run([str(objcopy), "-O", fmt, str(elf), str(out)], check=True)
            memory = ihex_image(hexpath.read_text(encoding="ascii"))
            raw = binpath.read_bytes()
            if min(memory) != start or max(memory) >= limit or len(raw) != max(memory) - start + 1:
                raise ValueError(f"{asset} is outside its flash region")
            if any(val != raw[addr-start] for addr, val in memory.items()):
                raise ValueError(f"HEX/BIN mismatch in {asset}")
            msp, reset = struct.unpack_from("<II", raw)
            if not (0x20000000 < msp <= 0x20008000 and reset & 1 and (reset & ~1) in memory):
                raise ValueError(f"{asset} contains an invalid STM32G431 vector table")
            decoded[asset] = memory
            lines.append(f"| {asset} | {use} | 0x{start:08X} | {target}/{asset}.hex |")
        boothex = staging / "usb-ota/bootloader/usb-bootloader.hex"
        # Retain the bootloader's entry point and original sparse addresses,
        # including the unwritten gap below the application and final flag page.
        bootlines = boothex.read_text(encoding="ascii").splitlines()
        combined_paths = []
        for asset, apphex, combined in (
            ("usb-application", staging / "usb-ota/application/usb-application.hex", staging / "usb-ota/usb-complete.hex"),
            ("motor-control", staging / "motor-control/motor-control.hex", staging / "motor-control/motor-control-complete.hex"),
            ("music", staging / "music/music.hex", staging / "music/music-complete.hex"),
        ):
            applines = [line for line in apphex.read_text(encoding="ascii").splitlines() if line[7:9] not in ("03", "05")]
            combined.write_text("\n".join(bootlines[:-1] + applines) + "\n", encoding="ascii")
            if ihex_image(combined.read_text(encoding="ascii")) != (decoded["usb-bootloader"] | decoded[asset]):
                raise ValueError(f"The combined {asset} image differs from its component ELFs")
            combined_paths.append(combined)
        appbin = staging / "usb-ota/application/usb-application.bin"
        pkg = staging / "usb-ota/application.pkg"
        ota.create_package(appbin, pkg, 1)
        if ota.load_package(pkg)[2] != appbin.read_bytes():
            raise ValueError("OTA payload mismatch")

        notices = staging / "notices"
        notices.mkdir()
        files = {"STM32-HAL.md": deps / "hal/LICENSE.md", "CMSIS-Device.md": deps / "device/License.md",
                 "ARM-CMSIS.txt": deps / "cube/Drivers/CMSIS/LICENSE.txt", "STM32Cube.md": deps / "cube/LICENSE.md",
                 "TinyUSB-MIT.txt": deps / "tinyusb/LICENSE", "ST-USB-SLA0044.txt": Path(__file__).with_name("ST-USB-SLA0044.txt")}
        tool_note = toolchain_notice or os.getenv("GB4310_TOOLCHAIN_NOTICE")
        if not tool_note:
            tool_note = objcopy.parent.parent / "share/doc/gcc-arm-none-eabi/license.txt"
        files["Arm-GNU-toolchain.txt"] = Path(tool_note)
        for name, src in files.items():
            if not src.is_file():
                raise FileNotFoundError(f"Missing release notice {src}. For the GNU runtime, set GB4310_TOOLCHAIN_NOTICE to the toolchain license text.")
            shutil.copyfile(src, notices / name)
        lines += ["", "原创固件源码目前公开供阅览。第三方声明见 notices/，包含 ST HAL、STM32 USB Device、"
                  "Arm CMSIS、TinyUSB 及 Arm GNU 工具链运行库的许可和版权说明。",
                  "Clight 框架作者为 Cloud-Lightning。硬件运行记录和专项使用条件见项目主页。", ""]
        (staging / "README.md").write_text("\n".join(lines), encoding="utf8")
        def digest(file):
            return hashlib.sha256(file.read_bytes()).hexdigest()
        members = sorted(p for p in staging.rglob("*") if p.is_file())
        (staging / "SHA256SUMS").write_text("".join(f"{digest(f)}  {f.relative_to(staging).as_posix()}\n" for f in members), encoding="ascii")
        bundle = Path(tmp) / "gb4310-firmware.zip"
        with ZipFile(bundle, "w", ZIP_DEFLATED) as archive:
            for file in sorted(p for p in staging.rglob("*") if p.is_file()):
                entry = ZipInfo(file.relative_to(staging).as_posix())
                entry.compress_type = ZIP_DEFLATED
                archive.writestr(entry, file.read_bytes())
        with ZipFile(bundle) as check:
            if check.testzip() is not None or any(check.read(f.relative_to(staging).as_posix()) != f.read_bytes() for f in members):
                raise ValueError("Archive readback mismatch")
        output = build / "firmware"
        output.mkdir(exist_ok=True)
        for _, _, asset, _, _ in TARGETS:
            source = next(staging.rglob(asset + ".hex"))
            shutil.copyfile(source, output / source.name)
        for combined in combined_paths:
            shutil.copyfile(combined, output / combined.name)
        shutil.copyfile(pkg, output / pkg.name)
        bundle.replace(output / bundle.name)
        return output / bundle.name


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path.cwd())
    parser.add_argument("--build", type=Path)
    parser.add_argument("--toolchain-notice", type=Path)
    args = parser.parse_args()
    print(collect(args.root, args.build or args.root / "build", args.toolchain_notice))
