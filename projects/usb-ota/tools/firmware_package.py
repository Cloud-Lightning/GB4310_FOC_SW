"""Create and verify packages for the GB4310 USB OTA application."""

import argparse
from pathlib import Path
from struct import Struct
from zlib import crc32


HEADER = Struct("<IIII16x")
MAGIC = 0x46574154
MAX_APP_BYTES = 102 * 1024


def check_size(size):
    if not 1 <= size <= MAX_APP_BYTES:
        raise ValueError(f"Application must be 1 to {MAX_APP_BYTES} bytes, got {size}")


def create_package(source, destination, version):
    check_size(source.stat().st_size)
    if not 0 <= version <= 0xFFFFFFFF:
        raise ValueError("Version must fit an unsigned 32-bit integer")
    payload = source.read_bytes()
    check_size(len(payload))
    header = HEADER.pack(MAGIC, version, len(payload), crc32(payload))
    destination.write_bytes(header + payload)


def load_package(path):
    with path.open("rb") as stream:
        header = stream.read(HEADER.size)
        if len(header) != HEADER.size:
            raise ValueError("Incomplete firmware header")
        magic, version, size, expected_crc = HEADER.unpack(header)
        if magic != MAGIC:
            raise ValueError("Invalid firmware magic")
        check_size(size)
        payload = stream.read(size + 1)
    if len(payload) != size:
        raise ValueError("Package length differs from its header")
    if crc32(payload) != expected_crc:
        raise ValueError("Firmware CRC32 mismatch")
    return version, expected_crc, payload


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    create = commands.add_parser("create", help="Package an application BIN")
    create.add_argument("source", type=Path)
    create.add_argument("destination", type=Path)
    create.add_argument("version", nargs="?", type=lambda value: int(value, 0), default=1)
    verify = commands.add_parser("verify", help="Check package length and CRC32")
    verify.add_argument("package", type=Path)
    args = parser.parse_args()
    try:
        if args.command == "create":
            create_package(args.source, args.destination, args.version)
            package = args.destination
        else:
            package = args.package
        version, checksum, payload = load_package(package)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")
    print(f"{package}  {len(payload)} bytes  version={version}  CRC32={checksum:08X}")


if __name__ == "__main__":
    main()
