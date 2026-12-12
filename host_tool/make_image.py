#!/usr/bin/env python3
"""
构建后处理：给 App 的 .bin 追加 32 字节尾部描述块，生成可升级镜像 (.img)。

尾部描述块在“构建时”生成，与固件内容绑定：
    magic | hw_id | version | body_size | body_crc32 | link_addr | reserved | trailer_crc
Bootloader 在 FINISH 时和搬运前都会校验它，拒收截断文件、错板固件和链接地址错误的固件。
格式与 shared/fw_image.h 保持一致。
"""

import argparse
import struct
import sys
import zlib

TRAILER_MAGIC = 0x54474D49  # "IMGT"
TRAILER_SIZE = 32
BOARD_HW_ID = 0xF103C801
APP_FLASH_ADDR = 0x08004000
APP_FLASH_MAX_SIZE = 48 * 1024
SRAM_BASE, SRAM_END = 0x20000000, 0x20000000 + 20 * 1024
FLASH_END = 0x08000000 + 64 * 1024


def build_trailer(body: bytes, version: int, hw_id: int = BOARD_HW_ID, link_addr: int = APP_FLASH_ADDR) -> bytes:
    head = struct.pack(
        "<IIIIIII",
        TRAILER_MAGIC,
        hw_id,
        version,
        len(body),
        zlib.crc32(body) & 0xFFFFFFFF,
        link_addr,
        0xFFFFFFFF,
    )
    return head + struct.pack("<I", zlib.crc32(head) & 0xFFFFFFFF)


def make_image(body: bytes, version: int, hw_id: int = BOARD_HW_ID, link_addr: int = APP_FLASH_ADDR) -> bytes:
    return body + build_trailer(body, version, hw_id, link_addr)


def parse_trailer(image: bytes) -> dict:
    """上位机发送前先在本地做同样的检查，问题在 PC 端就能发现，不必等设备拒收。"""
    if len(image) < TRAILER_SIZE + 8:
        raise ValueError("镜像过小，缺少尾部描述块")
    raw = image[-TRAILER_SIZE:]
    magic, hw_id, version, body_size, body_crc, link_addr, _rsv, t_crc = struct.unpack("<IIIIIIII", raw)
    if magic != TRAILER_MAGIC:
        raise ValueError("缺少尾部描述块：请先用 make_image.py 处理 .bin（或文件已被截断）")
    if zlib.crc32(raw[:28]) & 0xFFFFFFFF != t_crc:
        raise ValueError("尾部描述块 CRC 错误")
    if body_size != len(image) - TRAILER_SIZE:
        raise ValueError(f"长度不符：描述块记录 {body_size}B，实际 {len(image) - TRAILER_SIZE}B")
    if zlib.crc32(image[:body_size]) & 0xFFFFFFFF != body_crc:
        raise ValueError("正文 CRC 与描述块不符")
    return {"hw_id": hw_id, "version": version, "body_size": body_size, "link_addr": link_addr}


def check_body(body: bytes) -> None:
    if len(body) + TRAILER_SIZE > APP_FLASH_MAX_SIZE:
        raise ValueError(f"镜像 {len(body) + TRAILER_SIZE}B 超过 App 区 {APP_FLASH_MAX_SIZE}B")
    msp, reset = struct.unpack("<II", body[:8])
    if not (SRAM_BASE <= msp <= SRAM_END and msp % 4 == 0):
        raise ValueError(f"向量表 MSP=0x{msp:08X} 不在 SRAM 内")
    if not (reset & 1 and APP_FLASH_ADDR <= (reset & ~1) < FLASH_END):
        raise ValueError(f"Reset_Handler=0x{reset:08X} 不在 App 区内，是否按 0x{APP_FLASH_ADDR:08X} 链接？")


def main():
    ap = argparse.ArgumentParser(description="为 App .bin 追加尾部描述块")
    ap.add_argument("bin")
    ap.add_argument("-o", "--out", required=True)
    ap.add_argument("--ver", required=True, help="版本号，如 0x00020000")
    args = ap.parse_args()

    body = open(args.bin, "rb").read()
    try:
        check_body(body)
    except ValueError as e:
        print(f"错误：{e}", file=sys.stderr)
        sys.exit(1)
    img = make_image(body, int(args.ver, 0))
    open(args.out, "wb").write(img)
    print(f"生成 {args.out}: body={len(body)}B + trailer={TRAILER_SIZE}B, ver=0x{int(args.ver, 0):08X}")


if __name__ == "__main__":
    main()
