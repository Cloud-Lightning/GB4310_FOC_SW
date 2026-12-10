#!/usr/bin/env python3
"""
STM32G431 Firmware Update Tool
USB CDC based firmware update utility

Usage:
    python update_usb.py <COM_PORT> <firmware_package.bin>

Example:
    python update_usb.py COM3 application.pkg
"""

import serial
import sys
import time
from firmware_package import load_package
from pathlib import Path

def print_banner():
    print("=" * 60)
    print("  STM32G431 USB Firmware Update Tool")
    print("  USB CDC")
    print("=" * 60)
    print()

def update_firmware(port, firmware_path):
    """Update firmware via USB CDC"""

    print(f"[1/6] Loading firmware package: {firmware_path}")

    version, checksum, firmware_data = load_package(Path(firmware_path))
    print(f"  Version: {version}")
    print(f"  Size:    {len(firmware_data)} bytes")
    print(f"  CRC32:   0x{checksum:08X}")

    print(f"[2/6] Opening serial port: {port}")
    try:
        ser = serial.Serial(port, 115200, timeout=2)
        time.sleep(0.5)
    except Exception as e:
        print(f"ERROR: Failed to open {port}: {e}")
        return False

    print("  Port opened successfully")
    print()

    # Clear buffers
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    # Send FW_START command
    print(f"[3/6] Starting firmware download...")
    cmd = f"FW_START {len(firmware_data)} {version}\r\n"
    ser.write(cmd.encode())

    response = ser.readline().decode('utf-8', errors='ignore').strip()
    print(f"  Device response: {response}")

    if response != "OK":
        print("ERROR: Device did not accept firmware download")
        ser.close()
        return False

    print()

    # Send firmware data
    print(f"[4/6] Uploading firmware data...")
    chunk_size = 512
    bytes_sent = 0
    start_time = time.time()
    download_complete = False

    while bytes_sent < len(firmware_data):
        chunk = firmware_data[bytes_sent:bytes_sent + chunk_size]
        ser.write(chunk)
        bytes_sent += len(chunk)

        # Show progress
        progress = (bytes_sent * 100) // len(firmware_data)
        print(f"\r  Progress: {bytes_sent}/{len(firmware_data)} bytes ({progress}%)", end='', flush=True)

        # Read progress messages from device
        while ser.in_waiting > 0:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if line:
                if line.startswith("PROGRESS"):
                    pass  # Ignore progress messages
                elif line == "DOWNLOAD_COMPLETE":
                    download_complete = True
                else:
                    print(f"\n  Device: {line}")

    elapsed = time.time() - start_time
    speed = bytes_sent / elapsed / 1024
    print(f"\n  Upload complete: {speed:.2f} KB/s")

    # Wait for DOWNLOAD_COMPLETE if not already received
    if not download_complete:
        print("  Waiting for device confirmation...")
        wait_start = time.time()

        while time.time() - wait_start < 10:  # 10 second timeout
            if ser.in_waiting > 0:
                line = ser.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    print(f"  Device: {line}")
                    if line == "DOWNLOAD_COMPLETE":
                        download_complete = True
                        break
            time.sleep(0.1)

    if not download_complete:
        print("ERROR: Timeout waiting for DOWNLOAD_COMPLETE")
        print("  Device may be stuck writing to flash")
        ser.close()
        return False
    else:
        print("  Device confirmed download complete")

    print()

    # Verify firmware
    print("[5/6] Verifying firmware...")

    # Clear any remaining data in buffer and wait for device to be ready
    print("  Clearing buffers and waiting for device...")
    time.sleep(2.0)

    # Read and discard any remaining data
    discarded_lines = []
    while ser.in_waiting > 0:
        line = ser.readline().decode('utf-8', errors='ignore').strip()
        if line:
            discarded_lines.append(line)

    if discarded_lines:
        print(f"  Discarded {len(discarded_lines)} buffered messages")

    ser.reset_input_buffer()
    ser.reset_output_buffer()

    print("  Sending FW_VERIFY command...")
    ser.write(b"FW_VERIFY\r\n")
    ser.flush()

    # Wait for device to process verification (CRC calculation takes time)
    print("  Waiting for device to verify firmware (CRC calculation may take several seconds)...")

    # Read response with timeout
    response = ""
    start_time = time.time()
    while time.time() - start_time < 15:  # 15 second timeout
        if ser.in_waiting > 0:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if line:
                print(f"  Device response: {line}")
                # Skip debug messages
                if not line.startswith("DEBUG:"):
                    response = line
                if line == "VERIFY_OK" or line == "VERIFY_FAILED":
                    break
                elif line.startswith("ERROR"):
                    response = line
                    break
        time.sleep(0.1)

    if response != "VERIFY_OK":
        print("ERROR: Firmware verification failed!")
        print(f"  Expected: VERIFY_OK")
        print(f"  Got: {response}")
        ser.close()
        return False

    print()

    # Install firmware
    print("[6/6] Installing firmware and rebooting...")
    ser.write(b"FW_INSTALL\r\n")

    response = ser.readline().decode('utf-8', errors='ignore').strip()
    print(f"  Device response: {response}")

    if response == "INSTALLING":
        print("\n" + "=" * 60)
        print("  Device accepted the installation request.")
        print("  Device will reboot and run Bootloader OTA update...")
        print("=" * 60)
    else:
        print("ERROR: Failed to install firmware")
        ser.close()
        return False

    time.sleep(0.5)
    ser.close()
    return True

def main():
    print_banner()

    if len(sys.argv) < 3:
        print("Usage: python update_usb.py <COM_PORT> <firmware_package.bin>")
        print()
        print("Examples:")
        print("  Windows: python update_usb.py COM3 application.pkg")
        print("  Linux:   python update_usb.py /dev/ttyACM0 application.pkg")
        print("  macOS:   python update_usb.py /dev/cu.usbmodem1234 application.pkg")
        sys.exit(1)

    port = sys.argv[1]
    firmware_path = sys.argv[2]

    if not Path(firmware_path).exists():
        print(f"ERROR: Firmware file not found: {firmware_path}")
        sys.exit(1)

    try:
        if update_firmware(port, firmware_path):
            sys.exit(0)
        else:
            sys.exit(1)
    except KeyboardInterrupt:
        print("\n\nUpdate cancelled by user")
        sys.exit(1)
    except Exception as e:
        print(f"\n\nERROR: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)

if __name__ == '__main__':
    main()
