#!/usr/bin/env python3
"""端到端断点续传验证脚本：先在 9500B 处中断，再重启模拟节点续传完成升级。"""

import os
import struct
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "host_tool"))

from iap_uploader import IAPUploader, SubprocessPipeTransport  # noqa: E402
from make_image import make_image  # noqa: E402


def make_demo_firmware(size: int = 14500) -> bytes:
    hdr = struct.pack("<II", 0x20005000, 0x08004101)
    body = bytes(((i * 37 + 13) & 0xFF) for i in range(size - 8 - 32))
    return make_image(hdr + body, version=0x00020000)


def run_session(bridge_exe: str, flash_file: str, fw: bytes, interrupt_at: int):
    proc = subprocess.Popen(
        [bridge_exe, flash_file],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
    )
    try:
        tp = SubprocessPipeTransport(proc)
        uploader = IAPUploader(tp)
        return uploader.upgrade(fw, version=0x00020000, interrupt_at=interrupt_at)
    finally:
        if proc.stdin:
            proc.stdin.close()
        proc.wait(timeout=3)


def main():
    bridge_exe = os.path.join(ROOT, "build", "sim_device_bridge.exe")
    flash_file = os.path.join(ROOT, "build", "virtual_flash.bin")
    if os.path.exists(flash_file):
        os.remove(flash_file)

    fw = make_demo_firmware()
    print("=== 阶段 1：传输至 9500B 处模拟中断 ===")
    res1 = run_session(bridge_exe, flash_file, fw, interrupt_at=9500)
    assert res1 is False

    print("\n=== 阶段 2：重启模拟设备后再次运行，验证断点续传 ===")
    res2 = run_session(bridge_exe, flash_file, fw, interrupt_at=-1)
    assert res2 is True
    print("\nPASS: Python 上位机与 Bootloader 断点续传联调通过")


if __name__ == "__main__":
    main()
