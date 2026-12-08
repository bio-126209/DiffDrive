# -*- coding: utf-8 -*-
"""
BM V1 协议核心（与固件 app_Link.c 逐字节对齐）

协议正文：D:\\VScode\\STM32F407\\Demo\\联调.md 第 6781-6899 行（BM.1~BM.9）。

帧格式（BM.3）::

    AA 55 | VER:u8 | TYPE:u8 | LEN:u16 | SEQ:u32 | SESSION:u64 | VALUE:LEN | CRC16:u16 | 0D 0A
    0      2        3         4         6          10            18          18+LEN     20+LEN

- 整帧 22 + LEN 字节，LEN 0..64。
- CRC16/CCITT-FALSE：poly=0x1021 init=0xFFFF refin=false refout=false xorout=0，
  覆盖 VER..VALUE 末字节（偏移 2 起，共 16+LEN 字节），线上低字节先发。
  自测："123456789" -> 0x29B1。
- 帧边界只由 LEN 决定，0D 0A 只在 18+LEN 之后的两个偏移校验（硬约束 1）。

本模块不依赖 Qt，可单独跑 selftest.py。
"""

from __future__ import annotations

import struct
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

# --------------------------------------------------------------------------- #
# 常量
# --------------------------------------------------------------------------- #

HEAD = b"\xAA\x55"
TAIL = b"\x0D\x0A"
PROTO_VER = 1
MAX_VALUE_LEN = 64
OVERHEAD = 22                 # 头2 + VER1 + TYPE1 + LEN2 + SEQ4 + SESSION8 + CRC2 + 尾2
FRAME_MAX = OVERHEAD + MAX_VALUE_LEN      # 86
LEN_OFFSET = 4
HEADER_BYTES = 6              # 读 LEN 所需的最小前缀
FRAME_GAP_S = 0.100           # 候选帧头到收齐上限，100 ms（BM.3）

# TYPE（BM.4）
T_ARM = 0x01
T_SET_VEL = 0x02
T_DISARM_STOP = 0x03
T_SOFT_ESTOP = 0x04
T_CLEAR_FAULT = 0x05
T_QUERY = 0x06
T_ACK = 0x81
T_FEEDBACK = 0x82

TYPE_NAMES = {
    T_ARM: "ARM",
    T_SET_VEL: "SET_VEL",
    T_DISARM_STOP: "DISARM_STOP",
    T_SOFT_ESTOP: "SOFT_ESTOP",
    T_CLEAR_FAULT: "CLEAR_FAULT",
    T_QUERY: "QUERY",
    T_ACK: "ACK",
    T_FEEDBACK: "FEEDBACK",
}

# result（BM.4）
RESULT_NAMES = {
    0: "OK",
    1: "BAD_STATE",
    2: "BAD_SESSION",
    3: "STALE_SEQ",
    4: "BAD_VALUE_OR_LENGTH",
    5: "NOT_READY",
    6: "BUSY",
}

# state / owner（BM.5）
STATE_NAMES = {0: "DISABLED", 1: "REMOTE", 2: "LINK_LOST", 3: "FAULT", 4: "LOCAL_TEST"}
OWNER_NAMES = {0: "NONE", 1: "LOCAL", 2: "REMOTE"}

# fault_bits（BM.7）
FAULT_BITS = [
    (0, "命令失联"),
    (1, "左轮反馈无效"),
    (2, "右轮反馈无效"),
    (3, "左轮堵转/断线"),
    (4, "右轮堵转/断线"),
    (5, "控制周期超限"),
    (6, "驱动/STBY 拒绝"),
    (7, "软件急停/本地停止"),
    (8, "配置未就绪"),
    (9, "接收溢出/积压"),
]

# valid_bits（BM.7）
VALID_BITS = [
    (0, "左速"),
    (1, "右速"),
    (2, "左计数"),
    (3, "右计数"),
    (4, "车体速"),
]

# 反馈 VALUE 字段表（BM.7，固定 58 B）
FEEDBACK_FIELDS: List[Tuple[str, int, str, str]] = [
    ("sample_ms",        0, "u32", "采样毫秒"),
    ("last_cmd_seq",     4, "u32", "最近接受 SET_VEL 序号"),
    ("cmd_age_ms",       8, "u16", "命令年龄 (ms)"),
    ("state",           10, "u8",  "状态"),
    ("owner",           11, "u8",  "控制者"),
    ("fault_bits",      12, "u32", "故障位"),
    ("valid_bits",      16, "u8",  "有效位"),
    ("drive_en",        17, "u8",  "驱动许可"),
    ("v_actual_mm_s",   18, "i32", "实际线速度 (mm/s)"),
    ("w_actual_mrad_s", 22, "i32", "实际角速度 (mrad/s)"),
    ("left_actual_mm_s", 26, "i32", "左轮实际 (mm/s)"),
    ("right_actual_mm_s", 30, "i32", "右轮实际 (mm/s)"),
    ("left_count",      34, "i64", "左轮累计计数"),
    ("right_count",     42, "i64", "右轮累计计数"),
    ("left_target_mm_s", 50, "i32", "左轮目标 (mm/s)"),
    ("right_target_mm_s", 54, "i32", "右轮目标 (mm/s)"),
]
FEEDBACK_VALUE_LEN = 58
ACK_VALUE_LEN = 8

_FMT = {"u8": "<B", "u16": "<H", "u32": "<I", "i32": "<i", "i64": "<q"}
_SIZE = {"u8": 1, "u16": 2, "u32": 4, "i32": 4, "i64": 8}


# --------------------------------------------------------------------------- #
# CRC16/CCITT-FALSE
# --------------------------------------------------------------------------- #

def crc16(data: bytes) -> int:
    """poly=0x1021, init=0xFFFF, refin/refout=False, xorout=0。

    自测：crc16(b"123456789") == 0x29B1
    """
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8) & 0xFFFF
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


# --------------------------------------------------------------------------- #
# 组帧 / 拆帧
# --------------------------------------------------------------------------- #

def build_frame(ftype: int, seq: int, session: int, value: bytes = b"") -> bytes:
    """按 BM.3 组一帧。VALUE 长度必须 <= 64。"""
    if len(value) > MAX_VALUE_LEN:
        raise ValueError("VALUE 长度 %d 超过 64" % len(value))
    body = struct.pack("<BBH", PROTO_VER, ftype & 0xFF, len(value))
    body += struct.pack("<I", seq & 0xFFFFFFFF)
    body += struct.pack("<Q", session & 0xFFFFFFFFFFFFFFFF)
    body += value
    crc = crc16(body)
    return HEAD + body + struct.pack("<H", crc) + TAIL


def value_set_vel(v_mm_s: int, w_mrad_s: int) -> bytes:
    """SET_VEL 的 8 B VALUE：v_mm_s:i32, w_mrad_s:i32。"""
    return struct.pack("<ii", int(v_mm_s), int(w_mrad_s))


def check_frame(raw: bytes) -> Tuple[bool, str]:
    """校验一帧（假定长度已由 LEN 算好）。返回 (是否合法, 原因)。"""
    if len(raw) < OVERHEAD:
        return False, "长度不足"
    if raw[0:2] != HEAD:
        return False, "帧头错"
    if raw[2] != PROTO_VER:
        return False, "版本 %d != 1" % raw[2]
    ln = raw[4] | (raw[5] << 8)
    if ln > MAX_VALUE_LEN:
        return False, "LEN %d > 64" % ln
    if len(raw) != OVERHEAD + ln:
        return False, "长度不符：LEN=%d 期望 %d 实际 %d" % (ln, OVERHEAD + ln, len(raw))
    if raw[20 + ln:22 + ln] != TAIL:
        return False, "帧尾错"
    want = crc16(raw[2:18 + ln])
    got = raw[18 + ln] | (raw[19 + ln] << 8)
    if want != got:
        return False, "CRC 期望 %04X 实际 %04X" % (want, got)
    return True, ""


@dataclass
class Frame:
    """一帧已校验通过的完整帧。"""
    raw: bytes
    ver: int
    ftype: int
    seq: int
    session: int
    value: bytes
    ts: float = 0.0

    @property
    def type_name(self) -> str:
        return TYPE_NAMES.get(self.ftype, "0x%02X" % self.ftype)

    @property
    def session_text(self) -> str:
        return "%016X" % self.session

    def hex(self) -> str:
        return " ".join("%02X" % b for b in self.raw)

    @classmethod
    def parse(cls, raw: bytes, ts: float = 0.0) -> "Frame":
        ln = raw[4] | (raw[5] << 8)
        return cls(
            raw=raw,
            ver=raw[2],
            ftype=raw[3],
            seq=struct.unpack_from("<I", raw, 6)[0],
            session=struct.unpack_from("<Q", raw, 10)[0],
            value=bytes(raw[18:18 + ln]),
            ts=ts,
        )


class FrameParser:
    """增量帧解析器。

    硬约束 1：帧边界由 LEN 算；0D 0A 只在按 LEN 算出的偏移校验。
    坏帧一律只丢 1 字节后重找 AA 55，因此 200 B 噪声后面跟一帧也能锁定；
    候选内可能藏着真帧头，不会整段丢弃。
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self._ts: Optional[float] = None
        self.bytes_in = 0
        self.dropped = 0
        self.bad_frames = 0
        self.frames_ok = 0
        self.last_error = ""

    def reset(self) -> None:
        self._buf.clear()
        self._ts = None
        self.last_error = ""

    def _drop(self, n: int, now: float, keep_ts: bool = False) -> None:
        del self._buf[:n]
        self.dropped += n
        if not self._buf:
            self._ts = None
        elif not keep_ts:
            self._ts = now          # 新的候选头，从这批数据的到达时刻重新计时

    def feed(self, data: bytes, now: Optional[float] = None) -> List[Frame]:
        """喂入新收到的字节，返回本次能解析出的所有完整帧。"""
        if not data:
            return []
        now = time.monotonic() if now is None else now
        self._buf += data
        self.bytes_in += len(data)
        if self._ts is None:
            self._ts = now

        out: List[Frame] = []
        guard = 0
        while True:
            guard += 1
            if guard > 100000:              # 防御：绝不死循环
                break
            n = len(self._buf)
            if n < 2:
                if n == 0:
                    self._ts = None
                break
            if self._buf[0] != 0xAA or self._buf[1] != 0x55:
                self._drop(1, now)
                continue
            if n < HEADER_BYTES:
                if now - (self._ts if self._ts is not None else now) > FRAME_GAP_S:
                    self._drop(1, now)
                    continue
                break
            ln = self._buf[LEN_OFFSET] | (self._buf[LEN_OFFSET + 1] << 8)
            if ln > MAX_VALUE_LEN:
                self.last_error = "LEN %d > 64，重新找头" % ln
                self.bad_frames += 1
                self._drop(1, now)
                continue
            total = OVERHEAD + ln
            if n < total:
                # 半帧：超过 100 ms 还没收齐就放弃这个候选头
                if now - (self._ts if self._ts is not None else now) > FRAME_GAP_S:
                    self.last_error = "半帧超时（已收 %d / %d B）" % (n, total)
                    self._drop(1, now)
                    continue
                break
            raw = bytes(self._buf[:total])
            ok, why = check_frame(raw)
            if not ok:
                self.last_error = why
                self.bad_frames += 1
                self._drop(1, now)
                continue
            self._buf = self._buf[total:]
            self._ts = now if self._buf else None
            self.frames_ok += 1
            out.append(Frame.parse(raw, now))
        return out

    def tick(self, now: Optional[float] = None) -> None:
        """没有新数据时也要调用：让 100 ms 半帧超时能生效。"""
        now = time.monotonic() if now is None else now
        while self._buf and (now - (self._ts if self._ts is not None else now)) > FRAME_GAP_S:
            self._drop(1, now, keep_ts=True)

    @property
    def pending(self) -> int:
        return len(self._buf)


# --------------------------------------------------------------------------- #
# 解码
# --------------------------------------------------------------------------- #

def decode_ack(value: bytes) -> Dict[str, Any]:
    """ACK 的 8 B VALUE：req_type, result, state, owner, fault_bits。"""
    d: Dict[str, Any] = {"valid": False}
    if len(value) != ACK_VALUE_LEN:
        d["error"] = "ACK VALUE 长度 %d != 8" % len(value)
        return d
    req, res, st, ow = value[0], value[1], value[2], value[3]
    faults = struct.unpack_from("<I", value, 4)[0]
    d.update(
        valid=True,
        req_type=req,
        req_name=TYPE_NAMES.get(req, "0x%02X" % req),
        result=res,
        result_name=RESULT_NAMES.get(res, "UNKNOWN(%d)" % res),
        state=st,
        state_name=STATE_NAMES.get(st, "UNKNOWN(%d)" % st),
        owner=ow,
        owner_name=OWNER_NAMES.get(ow, "UNKNOWN(%d)" % ow),
        fault_bits=faults,
        fault_text=fault_text(faults),
    )
    return d


def decode_feedback(value: bytes) -> Dict[str, Any]:
    """FEEDBACK 的 58 B VALUE，偏移严格按 BM.7。"""
    d: Dict[str, Any] = {"valid": False}
    if len(value) != FEEDBACK_VALUE_LEN:
        d["error"] = "FEEDBACK VALUE 长度 %d != 58" % len(value)
        return d
    for name, off, kind, _label in FEEDBACK_FIELDS:
        d[name] = struct.unpack_from(_FMT[kind], value, off)[0]
    d["valid"] = True
    d["state_name"] = STATE_NAMES.get(d["state"], "UNKNOWN(%d)" % d["state"])
    d["owner_name"] = OWNER_NAMES.get(d["owner"], "UNKNOWN(%d)" % d["owner"])
    d["fault_text"] = fault_text(d["fault_bits"])
    d["valid_text"] = valid_text(d["valid_bits"])
    return d


def fault_text(bits: int) -> str:
    if bits == 0:
        return "无"
    names = [name for bit, name in FAULT_BITS if bits & (1 << bit)]
    rest = [hex(bits)]
    return "、".join(names) if names else ("未知 " + rest[0])


def valid_text(bits: int) -> str:
    if bits == 0:
        return "0x00 全部无效"
    names = [name for bit, name in VALID_BITS if bits & (1 << bit)]
    return "0x%02X %s" % (bits, "/".join(names)) if names else "0x%02X 未知位" % bits


def describe_frame(f: Frame, hex_limit: int = 32) -> str:
    """一句话描述一帧，用于发送/接收面板。"""
    # 面板里 TYPE 名已经作为标题单独显示，这里不再重复
    head = "seq=%d session=%s len=%d" % (f.seq, f.session_text, len(f.value))
    if f.ftype == T_ACK:
        d = decode_ack(f.value)
        if d["valid"]:
            return "%s | %s -> %s, state=%s, owner=%s, fault=%s" % (
                head, d["req_name"], d["result_name"], d["state_name"],
                d["owner_name"], d["fault_text"])
    elif f.ftype == T_SET_VEL:
        if len(f.value) == 8:
            v, w = struct.unpack("<ii", f.value)
            return "%s | v=%d mm/s, w=%d mrad/s" % (head, v, w)
    elif f.ftype == T_FEEDBACK:
        d = decode_feedback(f.value)
        if d["valid"]:
            return ("%s | %s/%s drive_en=%d v=%d w=%d L=%d R=%d 目标 L=%d R=%d "
                    "age=%dms faults=[%s]") % (
                head, d["state_name"], d["owner_name"], d["drive_en"],
                d["v_actual_mm_s"], d["w_actual_mrad_s"],
                d["left_actual_mm_s"], d["right_actual_mm_s"],
                d["left_target_mm_s"], d["right_target_mm_s"],
                d["cmd_age_ms"], d["fault_text"])
    if f.value:
        shown = f.value[:hex_limit]
        more = "" if len(f.value) <= hex_limit else " ..."
        return "%s | %s%s" % (head, " ".join("%02X" % b for b in shown), more)
    return head


# --------------------------------------------------------------------------- #
# 自测
# --------------------------------------------------------------------------- #

# BM.9 例帧：已 ARM，SESSION=0x0123456789ABCDEF，SEQ=2，v=200 mm/s，w=0
BM9_FRAME = bytes.fromhex(
    "AA 55 01 02 08 00 02 00 00 00 EF CD AB 89 67 45 23 01 "
    "C8 00 00 00 00 00 00 00 E7 A7 0D 0A"
)


def self_test() -> List[str]:
    """跑一遍协议自测，返回通过的条目；失败直接抛 AssertionError。"""
    lines: List[str] = []

    assert crc16(b"123456789") == 0x29B1, "CRC 向量失败"
    lines.append("CRC16/CCITT-FALSE  \"123456789\" -> 0x29B1")
    assert crc16(b"") == 0xFFFF
    lines.append("CRC 空数据 -> 0xFFFF")
    assert crc16(b"\x00") == 0xE1F0
    lines.append("CRC \"\\x00\" -> 0xE1F0")

    f = build_frame(T_SET_VEL, 2, 0x0123456789ABCDEF, value_set_vel(200, 0))
    assert f == BM9_FRAME, "BM.9 例帧不一致:\n%s\n%s" % (
        f.hex(" ").upper(), BM9_FRAME.hex(" ").upper())
    lines.append("BM.9 例帧逐字节一致（30 B，CRC 线上 E7 A7）")

    p = FrameParser()
    fr = p.feed(BM9_FRAME)
    assert len(fr) == 1 and fr[0].ftype == T_SET_VEL
    lines.append("单帧解析 OK")

    p = FrameParser()
    got = []
    for i in range(3):
        got += p.feed(BM9_FRAME[i * 10:(i + 1) * 10])     # 30 B 切 3 段
    assert len(got) == 1
    lines.append("半帧：30 B 切 3 段能拼回")

    p = FrameParser()
    noise = bytes((i * 37 + 11) & 0xFF for i in range(200))
    got = p.feed(noise + BM9_FRAME)
    assert len(got) == 1 and got[0].raw == BM9_FRAME
    lines.append("噪声重同步：前置 200 B 随机数仍锁定首帧")

    p = FrameParser()
    two = BM9_FRAME + build_frame(T_ARM, 1, 0x0123456789ABCDEF)
    got = p.feed(two)
    assert len(got) == 2, len(got)
    lines.append("粘包：两帧一次喂入都能解出")

    bad = bytearray(BM9_FRAME)
    bad[19] ^= 0xFF                                       # 破坏 CRC 高字节
    p = FrameParser()
    got = p.feed(bytes(bad) + BM9_FRAME)
    assert len(got) == 1 and got[0].raw == BM9_FRAME
    lines.append("坏 CRC 后紧跟好帧：好帧仍被接受")

    p = FrameParser()
    p.feed(BM9_FRAME[:10], now=0.0)
    p.tick(now=0.05)
    assert p.pending == 10
    p.tick(now=0.15)
    assert p.pending == 0
    lines.append("半帧 100 ms 超时后清空候选")

    fb = bytearray(58)
    struct.pack_into("<I", fb, 0, 12345)          # sample_ms
    struct.pack_into("<I", fb, 4, 7)              # last_cmd_seq
    struct.pack_into("<H", fb, 8, 13)             # cmd_age_ms
    fb[10] = 1                                    # state REMOTE
    fb[11] = 2                                    # owner REMOTE
    struct.pack_into("<I", fb, 12, 0x0001)        # fault bit0
    fb[16] = 0x1F                                 # valid 全有效
    fb[17] = 1                                    # drive_en
    struct.pack_into("<i", fb, 18, 199)
    struct.pack_into("<i", fb, 22, -12)
    struct.pack_into("<i", fb, 26, 205)
    struct.pack_into("<i", fb, 30, 193)
    struct.pack_into("<q", fb, 34, -1234567890123)
    struct.pack_into("<q", fb, 42, 987654321)
    struct.pack_into("<i", fb, 50, 200)
    struct.pack_into("<i", fb, 54, 200)
    d = decode_feedback(bytes(fb))
    assert d["valid"] and d["sample_ms"] == 12345 and d["left_count"] == -1234567890123
    assert d["state_name"] == "REMOTE" and d["fault_bits"] == 1
    lines.append("反馈 58 B 逐字段解码 OK（含 i64 计数）")

    fr = Frame.parse(build_frame(T_FEEDBACK, 9, 0x0123456789ABCDEF, b""), 0.0)
    lines.append("反馈帧描述：" + describe_frame(fr))
    return lines


if __name__ == "__main__":
    for line in self_test():
        print("[PASS]", line)
