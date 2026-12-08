#!/usr/bin/env python3
"""把若干 bin 按地址拼成一个 Intel HEX，供 CubeProgrammer 一次性烧录。

用法:
    python iap_pack.py out.hex 0x08000000:boot.bin 0x08010000:meta.bin 0x08020000:app.bin

- 段可以重叠，后写的覆盖先写的（例如先用出厂元数据铺底、再用升级元数据覆盖）。
- 每段按 16 字节一条数据记录输出，地址用类型 04 扩展线性地址记录。
- 输出前会回读自检：拼出来的 HEX 再解析一遍，逐字节比对输入。
"""

import sys


def read_bin(path):
    with open(path, "rb") as f:
        return f.read()


def to_ihex(segments, out_path):
    """segments: [(addr, bytes)]，按地址升序输出。"""
    lines = []
    upper = None

    for addr, data in segments:
        off = 0
        while off < len(data):
            cur = addr + off
            hi = (cur >> 16) & 0xFFFF
            if hi != upper:
                rec = bytes([0x02, 0x00, 0x00, 0x04, (hi >> 8) & 0xFF, hi & 0xFF])
                lines.append(":" + (rec + bytes([(-sum(rec)) & 0xFF])).hex().upper())
                upper = hi

            n = min(16, len(data) - off)
            low = cur & 0xFFFF
            rec = bytes([n, (low >> 8) & 0xFF, low & 0xFF, 0x00]) + data[off:off + n]
            lines.append(":" + (rec + bytes([(-sum(rec)) & 0xFF])).hex().upper())
            off += n

    lines.append(":00000001FF")
    with open(out_path, "w", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    return len(lines)


def parse_ihex(path):
    mem = {}
    upper = 0
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line.startswith(":"):
                continue
            raw = bytes.fromhex(line[1:])
            n, t = raw[0], raw[3]
            payload = raw[4:4 + n]
            if t == 0x04:
                upper = ((payload[0] << 8) | payload[1]) << 16
            elif t == 0x00:
                base = upper + ((raw[1] << 8) | raw[2])
                for i, b in enumerate(payload):
                    mem[base + i] = b
            elif t == 0x01:
                break
    return mem


def main(argv):
    if len(argv) < 3:
        print(__doc__)
        return 2

    out_path = argv[1]
    mem = {}
    for item in argv[2:]:
        spec_addr, _, spec_file = item.partition(":")
        addr = int(spec_addr, 0)
        data = read_bin(spec_file)
        if not data:
            print(f"  空文件: {spec_file}")
            return 3
        for i, b in enumerate(data):
            mem[addr + i] = b
        print(f"  + 0x{addr:08X} .. 0x{addr + len(data) - 1:08X}  {len(data):>7} B  {spec_file}")

    addrs = sorted(mem)
    segments = []
    start = addrs[0]
    prev = addrs[0]
    for a in addrs[1:]:
        if a != prev + 1:
            segments.append((start, bytes(mem[i] for i in range(start, prev + 1))))
            start = a
        prev = a
    segments.append((start, bytes(mem[i] for i in range(start, prev + 1))))

    count = to_ihex(segments, out_path)

    # 回读自检
    back = parse_ihex(out_path)
    if back != mem:
        print("  自检失败：HEX 解析结果与输入不一致")
        return 4

    print(f"  -> {out_path}: {count} 条记录, 数据 {len(mem)} 字节, "
          f"0x{addrs[0]:08X} .. 0x{addrs[-1]:08X}, 自检通过")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
