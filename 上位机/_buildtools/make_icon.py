# -*- coding: utf-8 -*-
"""生成程序图标 app.ico（十六进制串口波形 + 发送箭头）。

    python _buildtools/make_icon.py app.ico
"""

import sys

from PIL import Image, ImageDraw

BG = (15, 28, 43, 255)          # 深蓝底
CYAN = (47, 211, 198, 255)      # 串口方波
ORANGE = (255, 159, 28, 255)    # 发送箭头
GREY = (86, 110, 138, 255)      # 网格线


def draw(size: int) -> Image.Image:
    s = 1024                              # 先画大图再缩，边缘干净
    img = Image.new("RGBA", (s, s), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)

    r = int(s * 0.22)
    d.rounded_rectangle([0, 0, s - 1, s - 1], radius=r, fill=BG)

    # 两条淡淡的参考基线
    d.line([s * 0.12, s * 0.34, s * 0.88, s * 0.34], fill=GREY, width=int(s * 0.012))
    d.line([s * 0.12, s * 0.72, s * 0.88, s * 0.72], fill=GREY, width=int(s * 0.012))

    w = int(s * 0.10)                     # 线宽
    lo, hi = s * 0.72, s * 0.30
    pts = [(0.12, lo), (0.24, lo), (0.24, hi), (0.42, hi),
           (0.42, lo), (0.54, lo), (0.54, hi), (0.70, hi), (0.70, lo), (0.75, lo)]
    d.line([(x * s, y) for x, y in pts], fill=CYAN, width=w, joint="curve")

    # 发送箭头
    ax, ay = s * 0.845, s * 0.62
    d.polygon([(ax, ay - s * 0.20), (ax + s * 0.14, ay + s * 0.02),
               (ax, ay - s * 0.02), (ax - s * 0.14, ay + s * 0.02)],
              fill=ORANGE)

    return img.resize((size, size), Image.LANCZOS)


def main() -> int:
    out = sys.argv[1] if len(sys.argv) > 1 else "app.ico"
    sizes = [256, 128, 64, 48, 32, 16]
    imgs = [draw(n) for n in sizes]
    imgs[0].save(out, format="ICO", sizes=[(n, n) for n in sizes])
    print("saved", out, [n for n in sizes])
    return 0


if __name__ == "__main__":
    sys.exit(main())
