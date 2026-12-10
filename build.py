"""Build all six targets, then create the downloadable firmware bundle."""
import argparse
import subprocess
import sys
from pathlib import Path

root = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--build-only", action="store_true", help="compile without packaging")
args = parser.parse_args()
targets = ("motor-control", "fdcan", "w25q64", "music", "usb-ota/bootloader", "usb-ota/application")
for target in targets:
    uses_motor_board = target in ("motor-control", "music")
    source = root / "motor-control" if uses_motor_board else root / "projects" / target
    build = root / "build" / target
    config = "Release" if uses_motor_board else "Debug"
    options = ["-DGB4310_MUSIC_TEST=ON", "-DDIRECT_MIT_PROFILE_LABEL=gb4310-tone"] if target == "music" else []
    subprocess.run(["cmake", "-S", str(source), "-B", str(build), "-G", "Ninja",
                    "-DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake",
                    f"-DCMAKE_BUILD_TYPE={config}", *options], check=True)
    subprocess.run(["cmake", "--build", str(build), "--parallel", "3"], check=True)
if not args.build_only:
    subprocess.run([sys.executable, str(root / "cmake/firmware_assets.py"), "--root", str(root)], check=True)
