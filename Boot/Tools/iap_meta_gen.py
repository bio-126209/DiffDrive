#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T027/V1 离线 IAP 工具：把 APP.bin 变成「候选镜像 + 元数据记录」，供烧录器预置。

只用 Python 标准库（hashlib / zlib / struct / argparse），不依赖 Keil 与任何 SDK。

它做三件事，任何一件不满足就直接报错退出（不做“尽力而为”的烧写文件）：

1. 校验候选镜像：
   - 长度 1 ~ 384 KiB（运行区 S5~S7 上限，超长拒绝）；
   - 向量表：首字 SP 必须 8 字节对齐且落在主 SRAM 0x20000000~0x20020000，且不落 CCM；
     第二字 Reset_Handler 必须带 Thumb 位，去位后落在 [0x08020000, 0x08020000+len)。
2. 生成与 Boot 完全一致的 128 字节元数据记录（Iap_Meta_Record_t 的字节级复刻）：
   magic "MIAP"、commit "COMT"、CRC32 只覆盖前 64 字节，commit 是最后一个写入的字。
3. 产出可直接烧录的文件：
   - cand_*.bin：候选镜像本体，烧到 0x08080000；
   - meta_*.bin / meta_*.hex：128 字节元数据，烧到 0x08010000；
   - 可选 meta_seq*.bin：模拟“元数据写入中掉电”的残缺记录（只有前 N 字节）。

典型用法：
  # 1) 生成候选 + PENDING 记录（Boot 下次启动会安装）
  python iap_meta_gen.py --app APP.bin --version 0x00010001 --state PENDING

  # 2) 生成“已装好”的记录（不触发安装，直接按已装镜像启动）
  python iap_meta_gen.py --app APP.bin --state INSTALLED

  # 3) 故意做坏，用于拒绝类测试
  python iap_meta_gen.py --app APP.bin --bad len    # 记录里的长度写成 400 KiB
  python iap_meta_gen.py --app APP.bin --bad sha     # SHA-256 写错一个字节
  python iap_meta_gen.py --app APP.bin --bad vec     # 候选镜像首字改成非法栈顶

注意：--bad 只改“记录里的值”或“候选文件里的字节”，不改变真实校验逻辑；
Boot 侧的拒绝行为就是靠这些文件验证的。
"""

import argparse
import hashlib
import os
import struct
import sys
import zlib

# ---------------- 与 iap_layout.h / Iap_Meta.h 保持一致的常量 ----------------
IAP_APP_START = 0x08020000
IAP_APP_SIZE = 0x00060000          # 384 KiB
IAP_IMAGE_MAX_LEN = IAP_APP_SIZE
IAP_CAND_START = 0x08080000
IAP_CAND_SIZE = 0x00080000         # 512 KiB
IAP_RAM_BASE = 0x20000000
IAP_RAM_END = 0x20020000
IAP_CCM_BASE = 0x10000000
IAP_CCM_END = 0x10010000
IAP_STACK_ALIGN_MASK = 0x7

IAP_META_MAGIC = 0x5041494D        # "MIAP"
IAP_META_COMMIT = 0x544D4F43       # "COMT"
IAP_META_RECORD_SIZE = 128
IAP_META_CRC_LEN = 64
IAP_META_COMMIT_OFFSET = 68

FLAG_VERIFY_ON_BOOT = 0x01
FLAG_HEALTHY = 0x02
FLAG_SERIAL_RESCUE = 0x04

STATES = {
    "IDLE": 0,
    "PENDING": 1,
    "INSTALLING": 2,
    "INSTALLED": 3,
    "FAILED": 4,
    "REJECTED": 5,
    "MAINT": 6,
}

RECORD_FMT = "<IHBBIIIIIHH32sII56s"


def log(msg):
    print(msg, flush=True)


def die(msg):
    print("[ERROR] " + msg, file=sys.stderr, flush=True)
    sys.exit(1)


def check_vectors(image, base, length, label):
    """与 Boot_Iap_CheckVectors 同一套判据，返回 (sp, reset)。"""
    if len(image) < 8:
        die("%s 长度不足 8 字节，无法包含向量表" % label)
    sp, reset = struct.unpack_from("<II", image, 0)

    if sp == 0xFFFFFFFF or reset == 0xFFFFFFFF:
        die("%s 向量表为全擦除状态，镜像可能未写入" % label)
    if sp & IAP_STACK_ALIGN_MASK:
        die("%s 栈顶 0x%08X 未 8 字节对齐" % (label, sp))
    if sp <= IAP_RAM_BASE or sp > IAP_RAM_END:
        die("%s 栈顶 0x%08X 不在主 SRAM" % (label, sp))
    if IAP_CCM_BASE <= sp <= IAP_CCM_END:
        die("%s 栈顶 0x%08X 落在 CCM" % (label, sp))
    if not (reset & 1):
        die("%s 入口 0x%08X 缺 Thumb 位" % (label, reset))
    entry = reset & ~1
    if entry < base or entry >= base + IAP_APP_SIZE:
        die("%s 入口 0x%08X 不在 APP 区" % (label, entry))
    if length and entry >= base + length:
        die("%s 入口 0x%08X 超出镜像长度 %d" % (label, entry, length))
    return sp, reset


def build_record(state, flags, image_len, image_addr, version, progress,
                 source_addr, sha256, boot_try=0, healthy_seq=0, seq=0):
    """按 Iap_Meta_Record_t 的字节布局拼一条 128 字节记录。"""
    head = struct.pack(
        "<IHBBIIIIIHH32s",
        IAP_META_MAGIC, seq & 0xFFFF, state & 0xFF, flags & 0xFF,
        image_len, image_addr, version, progress, source_addr,
        boot_try & 0xFFFF, healthy_seq & 0xFFFF, sha256,
    )
    assert len(head) == IAP_META_CRC_LEN, len(head)
    crc32 = zlib.crc32(head) & 0xFFFFFFFF
    tail = struct.pack("<II56s", crc32, IAP_META_COMMIT, b"\x00" * 56)
    rec = head + tail
    assert len(rec) == IAP_META_RECORD_SIZE, len(rec)
    return rec, crc32


def parse_record(rec):
    (magic, seq, state, flags, image_len, image_addr, version, progress,
     source_addr, boot_try, healthy_seq, sha256, crc32, commit, reserved) = struct.unpack(RECORD_FMT, rec)
    return dict(magic=magic, seq=seq, state=state, flags=flags, image_len=image_len,
                image_addr=image_addr, version=version, progress=progress,
                source_addr=source_addr, boot_try=boot_try, healthy_seq=healthy_seq,
                sha256=sha256, crc32=crc32, commit=commit)


def to_ihex(data, base_addr):
    """生成 Intel HEX（16 字节一行，带扩展线性地址记录）。"""
    lines = []
    upper = None
    for offset in range(0, len(data), 16):
        chunk = data[offset:offset + 16]
        addr = base_addr + offset
        hi = (addr >> 16) & 0xFFFF
        if hi != upper:
            upper = hi
            payload = struct.pack(">H", hi) + b"\x00\x00"
            lines.append(_ihex_line(0x0000, 0x04, payload))
        low = addr & 0xFFFF
        lines.append(_ihex_line(low, 0x00, chunk))
    lines.append(":00000001FF")
    return "\n".join(lines) + "\n"


def _ihex_line(addr, rectype, payload):
    body = struct.pack(">BHB", len(payload), addr, rectype) + payload
    checksum = (-sum(body)) & 0xFF
    return ":" + (body + bytes([checksum])).hex().upper()


def parse_version(text):
    """版本号解析：支持 "1.0.1" 这种三段式，也支持 0x00010001 这种整数写法。

    三段式按 major.minor.patch 依次塞进高 8 位、中 8 位、低 8 位，
    即 "1.0.1" == 0x00010001，与 Boot/APP 打印用的 0x%08X 对得上。
    """
    s = str(text).strip()
    if "." in s:
        parts = s.split(".")
        if len(parts) > 3:
            raise ValueError("版本号最多三段：major.minor.patch")
        value = 0
        for index, part in enumerate(parts):
            number = int(part, 10)
            if not 0 <= number <= 0xFF:
                raise ValueError("版本号每段必须在 0..255 之间：%s" % part)
            value |= number << (16 - 8 * index)
        return value
    return int(s, 0)


def main():
    ap = argparse.ArgumentParser(description="T027 离线 IAP：候选镜像 + 元数据生成工具")
    ap.add_argument("--app", required=True, help="按 0x08020000 链接编译出的 APP.bin")
    ap.add_argument("--state", default="PENDING", choices=sorted(STATES.keys()),
                    help="元数据状态：PENDING=下次启动安装，INSTALLED=直接启动（默认 PENDING）")
    ap.add_argument("--version", default="0x00000000",
                    help="写进记录的版本号，可写 1.0.1 或 0x00010001")
    ap.add_argument("--flags", default=None, help="flags 原始值（默认按 state 自动：INSTALLED→VERIFY_ON_BOOT）")
    ap.add_argument("--out-dir", default=".", help="输出目录")
    ap.add_argument("--cand-name", default="iap_candidate.bin", help="候选镜像输出文件名")
    ap.add_argument("--meta-name", default="iap_meta.bin", help="元数据输出文件名（128 字节）")
    ap.add_argument("--torn", type=int, default=0,
                    help="只写出记录的前 N 字节，模拟元数据写入中掉电（N=0 表示完整记录）")
    ap.add_argument("--bad", default=None, choices=["len", "sha", "vec"],
                    help="故意做坏：len=长度超限，sha=哈希写错，vec=候选首字非法")
    ap.add_argument("--progress", default=None,
                    help="记录里的 progress 原始值；模拟“APP 区写到一半掉电”时配合 --state INSTALLING 使用，"
                         "例如 --progress 131072 表示 S5 已写完")
    ap.add_argument("--no-hex", action="store_true", help="不生成 .hex（默认生成）")
    args = ap.parse_args()

    if not os.path.isfile(args.app):
        die("找不到 APP.bin：%s" % args.app)

    with open(args.app, "rb") as fp:
        image = fp.read()

    # Flash 按字编程：尾部补 0xFF 到 4 字节，image_len 用补齐后的长度（Boot 按这个长度搬运）
    if len(image) % 4:
        image += b"\xFF" * (4 - len(image) % 4)

    log("APP.bin        : %s" % os.path.abspath(args.app))
    log("链接地址       : 0x%08X（候选须按此地址链接）" % IAP_APP_START)

    if len(image) > IAP_IMAGE_MAX_LEN:
        die("镜像 %d 字节超过运行区上限 %d 字节（384 KiB），拒绝生成" % (len(image), IAP_IMAGE_MAX_LEN))
    if len(image) == 0:
        die("镜像为空")

    sp, reset = check_vectors(image, IAP_APP_START, len(image), "候选镜像")

    if args.bad == "vec":
        # 把首字改成非法栈顶（0x30000000），Boot 的向量校验必须拒绝
        image = struct.pack("<I", 0x30000000) + image[4:]
        log("[bad] 已把候选镜像首字改成 0x30000000（非法栈顶）")

    sha256 = hashlib.sha256(image).digest()

    state = STATES[args.state]
    flags = FLAG_VERIFY_ON_BOOT if state == 3 else 0
    if args.flags is not None:
        flags = int(args.flags, 0)
    progress = len(image) if state in (3,) else 0
    if args.progress is not None:
        progress = int(args.progress, 0)
    image_len = len(image)

    if args.bad == "len":
        image_len = IAP_IMAGE_MAX_LEN + 0x4000
        log("[bad] 记录里的 image_len 写成 %d（> 384 KiB）" % image_len)

    sha_for_record = sha256
    if args.bad == "sha":
        sha_for_record = bytes([sha256[0] ^ 0xFF]) + sha256[1:]
        log("[bad] 记录里的 SHA-256 首字节取反")

    rec, crc32 = build_record(
        state=state, flags=flags, image_len=image_len, image_addr=IAP_APP_START,
        version=parse_version(args.version), progress=progress, source_addr=IAP_CAND_START,
        sha256=sha_for_record, seq=0,
    )

    os.makedirs(args.out_dir, exist_ok=True)
    cand_path = os.path.join(args.out_dir, args.cand_name)
    meta_path = os.path.join(args.out_dir, args.meta_name)
    with open(cand_path, "wb") as fp:
        fp.write(image)
    with open(meta_path, "wb") as fp:
        fp.write(rec[:args.torn] if args.torn else rec)

    if not args.no_hex:
        with open(os.path.join(args.out_dir, os.path.splitext(args.cand_name)[0] + ".hex"), "w", newline="\n") as fp:
            fp.write(to_ihex(image, IAP_CAND_START))
        with open(os.path.join(args.out_dir, os.path.splitext(args.meta_name)[0] + ".hex"), "w", newline="\n") as fp:
            # 残缺记录也给 hex，方便“元数据写入中掉电”的场景直接烧进去
            fp.write(to_ihex(rec[:args.torn] if args.torn else rec, 0x08010000))

    log("")
    log("镜像长度       : %d 字节（上限 %d）" % (len(image), IAP_IMAGE_MAX_LEN))
    log("向量表         : SP=0x%08X Reset=0x%08X" % (sp, reset))
    log("镜像 SHA-256   : %s" % sha256.hex().upper())
    if args.bad == "sha":
        log("记录内 SHA-256 : %s （故意与真实值不同）" % sha_for_record.hex().upper())
    log("记录 CRC32     : 0x%08X" % crc32)
    log("记录字段       : state=%s(=%d) flags=0x%02X image_len=%d progress=%d version=0x%08X"
        % (args.state, state, flags, image_len, progress, parse_version(args.version)))
    log("")
    log("输出文件：")
    log("  %-28s %8d B  → 烧到 0x%08X（候选区）" % (cand_path, len(image), IAP_CAND_START))
    log("  %-28s %8d B  → 烧到 0x%08X（元数据）" % (meta_path, min(args.torn, 128) if args.torn else 128, 0x08010000))
    if args.torn:
        log("  [torn] 只有前 %d 字节，Boot 会把它判为残缺记录并跳过" % args.torn)
    log("")
    log("烧录顺序：先烧候选（0x08080000），再烧元数据（0x08010000），最后复位。")
    log("注意：擦除 0x08010000 的扇区会带走旧记录，ST-Link 里请只擦“扇区 S4”或用本工具生成的 hex。")


if __name__ == "__main__":
    main()
