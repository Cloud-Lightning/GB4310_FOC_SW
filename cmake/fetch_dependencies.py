"""Fetch the immutable Git revisions used by the STM32G431 builds."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import sys

# Sparse checkout also keeps the upstream license next to each dependency.
PACKAGES = {
    "cube": ("STMicroelectronics/STM32CubeG4", "1e6984e6cdeb9e5c01f5badbfd18e5cf4345d02f",
             ("Drivers/CMSIS/Include/", "Drivers/CMSIS/LICENSE.txt",
              "Middlewares/ST/STM32_USB_Device_Library/Core/", "Middlewares/ST/STM32_USB_Device_Library/Class/CDC/",
              "Middlewares/ST/STM32_USB_Device_Library/LICENSE*", "LICENSE*")),
    "hal": ("STMicroelectronics/stm32g4xx-hal-driver", "d69997c6dcdc2d672afae31fee03713fb033c4a8",
            ("Inc/", "Src/", "LICENSE*")),
    "device": ("STMicroelectronics/cmsis-device-g4", "84d8c1d2e301e873bccd9f4b9a544f1930f66d42",
               ("Include/", "License.md")),
    "tinyusb": ("hathach/tinyusb", "41a00f498e525c3b8ec0b5aa2b2744acdad799e8",
                ("src/", "LICENSE*")),
    "clight": ("Cloud-Lightning/Clight", "f97f1bd5dfed2984cd08ec53cc1d869a9eaa0467",
               ("cmake/", "tools/clight_codegen/", "config/clight/", "bsp/", "LICENSE*")),
}


def install(name, cache):
    project, revision, paths = PACKAGES[name]
    target = cache / name
    if target.exists():
        head = subprocess.check_output(["git", "-C", str(target), "rev-parse", "HEAD"], text=True).strip()
        if head != revision:
            raise RuntimeError(f"{target} is at {head}. Use an empty GB4310_DEPS_DIR for {revision}.")
        return

    print(f"Downloading {project} at {revision}", flush=True)
    with TemporaryDirectory(dir=cache) as temp:
        tree = Path(temp) / name
        tree.mkdir()
        def git(*args):
            subprocess.run(["git", "-C", str(tree), *args], check=True)
        git("init", "--quiet")
        git("config", "core.autocrlf", "false")
        git("remote", "add", "origin", f"https://github.com/{project}.git")
        git("config", "remote.origin.promisor", "true")
        git("config", "remote.origin.partialclonefilter", "blob:none")
        git("sparse-checkout", "set", "--no-cone", *("/" + path for path in paths))
        git("fetch", "--quiet", "--filter=blob:none", "--no-tags", "--depth=1", "origin", revision)
        git("checkout", "--quiet", "--detach", revision)
        head = subprocess.check_output(["git", "-C", str(tree), "rev-parse", "HEAD"], text=True).strip()
        if head != revision:
            raise RuntimeError(f"Unexpected Git revision for {name}: {head}")
        tree.rename(target)


if __name__ == "__main__":
    cache = Path(sys.argv[1]).resolve()
    cache.mkdir(parents=True, exist_ok=True)
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(lambda name: install(name, cache), sys.argv[2:]))
