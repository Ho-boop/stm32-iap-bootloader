#!/usr/bin/env python3
"""
STM32 串口 IAP 固件升级工具。
支持分包 ACK、超时重传、CRC32 校验与断点续传。
"""

import argparse
import os
import struct
import sys
import time
import zlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_image import parse_trailer  # noqa: E402

SOF0 = 0xAA
SOF1 = 0x55

CMD_HELLO  = 0x01
CMD_START  = 0x02
CMD_DATA   = 0x03
CMD_FINISH = 0x04
CMD_ABORT  = 0x05
RSP_ACK    = 0x80
RSP_NACK   = 0x81

ERR_NAMES = {
    0x00: "OK",
    0x01: "BAD_CRC",
    0x02: "BAD_LEN",
    0x03: "BAD_STATE",
    0x04: "SIZE_OVERFLOW",
    0x05: "BAD_OFFSET",
    0x06: "FLASH_FAIL",
    0x07: "IMAGE_CRC_FAIL",
    0x08: "UNSUPPORTED_CMD",
    0x09: "VERIFY_FAIL",
    0x0A: "IMAGE_INVALID",
    0x0B: "LOW_VOLTAGE",
}

IMG_ERR_NAMES = {
    1: "TOO_SMALL", 2: "BAD_MAGIC", 3: "BAD_TRAILER_CRC", 4: "WRONG_HW", 5: "WRONG_LINK_ADDR",
    6: "SIZE_MISMATCH", 7: "VERSION_MISMATCH", 8: "BODY_CRC_MISMATCH", 9: "BAD_VECTOR_TABLE",
}

# ---------------------------------------------------------------------------
# 超时依据：按器件手册的“最坏值”而不是典型值计算，保证设备忙时上位机不会过早重发。
# 这也是设备端接收环形缓冲区 1KB 的前提（最多 1 帧 + 1 次重发，见 uart_ringbuf.c）。
#   W25Q64JV : 扇区擦除 tSE 典型 45 ms / 最大 400 ms；页编程 tPP 最大 3 ms
#   STM32F103: 页擦除 tERASE 最大 40 ms；半字编程 tPROG 最大 70 us
# ---------------------------------------------------------------------------
T_EXT_SECTOR_ERASE = 0.400
T_EXT_PAGE_PROG = 0.003
T_INT_PAGE_ERASE = 0.040
T_INT_HALFWORD = 70e-6
T_MARGIN = 0.5           # 串口往返 + CRC 计算 + 余量
EXT_SECTOR = 4096
EXT_PAGE = 256
INT_PAGE = 1024
COPY_MAX_ATTEMPTS = 2


def _ceil_div(a: int, b: int) -> int:
    return -(-a // b)


def timeout_start(size: int) -> float:
    """擦除暂存区全部扇区 + 保存一次元数据（擦 1 扇区）"""
    return (_ceil_div(size, EXT_SECTOR) + 1) * T_EXT_SECTOR_ERASE + T_MARGIN


def timeout_data() -> float:
    """1 页编程 + 可能的检查点保存（擦 1 扇区）+ 可能的读回失败回退（再擦 1 扇区）"""
    return T_EXT_PAGE_PROG + 2 * T_EXT_SECTOR_ERASE + T_MARGIN


def timeout_finish(size: int) -> float:
    """备份旧固件到外部 + 搬运新固件到内部（含 1 次重试）+ 约 4 次元数据保存"""
    backup = _ceil_div(size, EXT_SECTOR) * T_EXT_SECTOR_ERASE + _ceil_div(size, EXT_PAGE) * T_EXT_PAGE_PROG
    copy = _ceil_div(size, INT_PAGE) * T_INT_PAGE_ERASE + _ceil_div(size, 2) * T_INT_HALFWORD
    return backup + COPY_MAX_ATTEMPTS * copy + 4 * T_EXT_SECTOR_ERASE + T_MARGIN


def encode_frame(cmd: int, seq: int, payload: bytes = b"") -> bytes:
    header = struct.pack("<BHH", cmd, seq & 0xFFFF, len(payload))
    body = header + payload
    crc = zlib.crc32(body) & 0xFFFFFFFF
    return bytes([SOF0, SOF1]) + body + struct.pack("<I", crc)


class FrameStreamParser:
    def __init__(self):
        self.reset()

    def reset(self):
        self.state = "SOF0"
        self.cmd = 0
        self.seq = 0
        self.length = 0
        self.buf = bytearray()

    def feed(self, data: bytes):
        frames = []
        for b in data:
            if self.state == "SOF0":
                if b == SOF0:
                    self.state = "SOF1"
            elif self.state == "SOF1":
                if b == SOF1:
                    self.state = "HDR"
                    self.buf.clear()
                elif b != SOF0:
                    self.state = "SOF0"
            elif self.state == "HDR":
                self.buf.append(b)
                if len(self.buf) == 5:
                    self.cmd, self.seq, self.length = struct.unpack("<BHH", self.buf)
                    if self.length > 260:
                        self.reset()
                    else:
                        self.state = "PAYLOAD" if self.length > 0 else "CRC"
            elif self.state == "PAYLOAD":
                self.buf.append(b)
                if len(self.buf) == 5 + self.length:
                    self.state = "CRC"
            elif self.state == "CRC":
                self.buf.append(b)
                if len(self.buf) == 5 + self.length + 4:
                    body = bytes(self.buf[:-4])
                    expected_crc = zlib.crc32(body) & 0xFFFFFFFF
                    actual_crc = struct.unpack("<I", self.buf[-4:])[0]
                    if expected_crc == actual_crc:
                        frames.append((self.cmd, self.seq, body[5:]))
                    self.reset()
        return frames


class TransportBase:
    def write(self, data: bytes) -> None:
        raise NotImplementedError

    def read(self, timeout_s: float) -> bytes:
        raise NotImplementedError

    def close(self) -> None:
        pass


class SerialTransport(TransportBase):
    def __init__(self, port: str, baud: int):
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError("请先安装 pyserial: pip install pyserial") from exc
        self._ser = serial.Serial(port=port, baudrate=baud, timeout=0.05)

    def write(self, data: bytes) -> None:
        self._ser.write(data)
        self._ser.flush()

    def read(self, timeout_s: float) -> bytes:
        self._ser.timeout = timeout_s
        return self._ser.read(512)

    def close(self) -> None:
        self._ser.close()


class SubprocessPipeTransport(TransportBase):
    """通过 stdin/stdout 管道连接本地模拟节点，供 PC 端自动化联调。"""

    def __init__(self, proc):
        self._proc = proc

    def write(self, data: bytes) -> None:
        assert self._proc.stdin is not None
        self._proc.stdin.write(data)
        self._proc.stdin.flush()

    def read(self, timeout_s: float) -> bytes:
        assert self._proc.stdout is not None
        hdr = self._proc.stdout.read(7)
        if not hdr or len(hdr) < 7:
            return b""
        _, _, _, _, length = struct.unpack("<BBBHH", hdr)
        rest = self._proc.stdout.read(length + 4)
        return hdr + rest


class IAPUploader:
    def __init__(self, transport: TransportBase, timeout_s: float = 0.5, max_retries: int = 5):
        self.tp = transport
        self.timeout_s = timeout_s
        self.max_retries = max_retries
        self.seq = 1
        self.parser = FrameStreamParser()

    def _transact(self, cmd: int, payload: bytes = b"", timeout_s: float = None):
        seq = self.seq
        self.seq = (self.seq + 1) & 0xFFFF
        frame = encode_frame(cmd, seq, payload)
        timeout_s = self.timeout_s if timeout_s is None else timeout_s

        for attempt in range(1, self.max_retries + 1):
            self.tp.write(frame)
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                raw = self.tp.read(min(0.1, max(0.01, deadline - time.monotonic())))
                if not raw:
                    continue
                for r_cmd, r_seq, r_pl in self.parser.feed(raw):
                    if r_seq != seq:
                        continue  # 丢弃序号不匹配的迟到 ACK
                    return r_cmd, r_pl
            print(f"  [WARN] seq={seq} 超时无应答，正在第 {attempt}/{self.max_retries} 次重传...")
        raise TimeoutError(f"命令 0x{cmd:02X} (seq={seq}) 连续 {self.max_retries} 次超时失败")

    def upgrade(self, firmware: bytes, version: int = None, interrupt_at: int = -1):
        """firmware 必须是 make_image.py 生成的带尾部描述块的镜像；版本号取自描述块。"""
        info = parse_trailer(firmware)
        if version is not None and version != info["version"]:
            raise ValueError(f"--ver 0x{version:08X} 与镜像描述块版本 0x{info['version']:08X} 不一致")
        version = info["version"]
        fw_size = len(firmware)
        fw_crc = zlib.crc32(firmware) & 0xFFFFFFFF

        print(f"[1/4] 握手 CMD_HELLO...")
        r_cmd, r_pl = self._transact(CMD_HELLO)
        if r_cmd != RSP_ACK or len(r_pl) < 12:
            raise RuntimeError(f"握手失败: cmd=0x{r_cmd:02X}")
        cur_ver, chunk_size, max_size = struct.unpack("<III", r_pl[:12])
        print(f"      设备当前版本=0x{cur_ver:08X}, 分包大小={chunk_size}B, 最大槽位={max_size}B")
        if fw_size > max_size:
            raise ValueError(f"固件大小 {fw_size}B 超过设备上限 {max_size}B")

        print(f"[2/4] 启动/协商断点 CMD_START (ver=0x{version:08X}, size={fw_size}B, crc=0x{fw_crc:08X})...")
        r_cmd, r_pl = self._transact(CMD_START, struct.pack("<III", version, fw_size, fw_crc),
                                     timeout_s=timeout_start(fw_size))
        if r_cmd != RSP_ACK or len(r_pl) < 4:
            raise RuntimeError(f"CMD_START 被拒绝: cmd=0x{r_cmd:02X}")
        offset = struct.unpack("<I", r_pl[:4])[0]
        if offset > 0:
            print(f"      检测到断点，从 offset={offset}B ({offset * 100 // fw_size}%) 续传")
        else:
            print(f"      全新下载，已擦除外部 STAGING 槽")

        print(f"[3/4] 分包传输 CMD_DATA...")
        t0 = time.monotonic()
        while offset < fw_size:
            if interrupt_at > 0 and offset >= interrupt_at:
                print(f"\n[SIM] 模拟传输中断 @ offset={offset}B，可重新运行以续传")
                return False

            chunk = firmware[offset : offset + chunk_size]
            r_cmd, r_pl = self._transact(CMD_DATA, struct.pack("<I", offset) + chunk, timeout_s=timeout_data())
            if r_cmd == RSP_ACK and len(r_pl) >= 4:
                offset = struct.unpack("<I", r_pl[:4])[0]
            elif r_cmd == RSP_NACK and len(r_pl) >= 5:
                err_code, expected_off = struct.unpack("<BI", r_pl[:5])
                print(f"\n  [NACK] err={ERR_NAMES.get(err_code, hex(err_code))}, 设备期望 offset={expected_off}")
                if err_code not in (0x05, 0x09):  # 只有偏移错 / 读回校验失败可以按期望偏移重传
                    raise RuntimeError(f"设备终止下载: {ERR_NAMES.get(err_code, hex(err_code))}")
                offset = expected_off
            else:
                raise RuntimeError(f"未知应答: cmd=0x{r_cmd:02X}")

            pct = offset * 100 // fw_size
            sys.stdout.write(f"\r      进度: {offset:6d}/{fw_size} B ({pct:3d}%)")
            sys.stdout.flush()

        elapsed = max(0.001, time.monotonic() - t0)
        print(f"\n      传输完成，耗时 {elapsed:.2f}s (均速 {fw_size / elapsed / 1024:.1f} KB/s)")

        print(f"[4/4] 整包 CRC32 校验与搬运 CMD_FINISH...")
        r_cmd, r_pl = self._transact(CMD_FINISH, timeout_s=timeout_finish(fw_size))
        if r_cmd != RSP_ACK:
            err_code = r_pl[0] if r_pl else 0xFF
            detail = ""
            if err_code == 0x0A and len(r_pl) >= 5:
                detail = " / " + IMG_ERR_NAMES.get(struct.unpack("<I", r_pl[1:5])[0], "?")
            raise RuntimeError(f"CMD_FINISH 失败: {ERR_NAMES.get(err_code, hex(err_code))}{detail}")
        new_ver = struct.unpack("<I", r_pl[:4])[0]
        print(f"      搬运完成，已切入新版本 0x{new_ver:08X} 试运行")
        return True


def main():
    ap = argparse.ArgumentParser(description="STM32 串口 IAP 固件升级工具")
    ap.add_argument("--port", help="串口号，如 COM5 或 /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200, help="波特率 (默认 115200)")
    ap.add_argument("--img", required=True, help="make_image.py 生成的带尾部描述块的镜像")
    ap.add_argument("--ver", default=None, help="可选：核对镜像版本号，如 0x00020000")
    ap.add_argument("--interrupt-at", type=int, default=-1, help="在指定偏移模拟中断")
    args = ap.parse_args()

    if not os.path.isfile(args.img):
        print(f"错误：找不到固件文件 {args.img}", file=sys.stderr)
        sys.exit(1)
    if not args.port:
        print("错误：请通过 --port 指定串口号（仿真联调请运行 sim_test\\run_demo.py）", file=sys.stderr)
        sys.exit(1)

    with open(args.img, "rb") as f:
        fw = f.read()

    tp = SerialTransport(args.port, args.baud)
    try:
        uploader = IAPUploader(tp)
        ver = int(args.ver, 0) if args.ver else None
        ok = uploader.upgrade(fw, ver, interrupt_at=args.interrupt_at)
        sys.exit(0 if ok else 2)
    finally:
        tp.close()


if __name__ == "__main__":
    main()
