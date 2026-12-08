# -*- coding: utf-8 -*-
"""打包上位机为可双击的 exe。

    python 打包.py              # 单文件、无控制台窗口（发布用）
    python 打包.py --console    # 单文件、带控制台（排错用，产物在 dist_console）
    python 打包.py --onedir     # 目录版（不压成单文件，启动更快）

三条踩过的坑，改脚本前先看：

1. `pkg_resources` 兼容层
   setuptools 84 移除了 pkg_resources，而 PyInstaller 依赖的 altgraph 在 import 时
   还要用（`pkg_resources.require("altgraph")`）。`_buildtools\pkg_resources.py`
   是最小兼容层，只插进构建进程的 sys.path，**不走 --paths**，否则会被打进 exe。

2. 入口必须是 `_entry.py`
   直接把 main.py 交给 PyInstaller 当入口，打出来的 exe 启动即死在 ucrtbase
   （0xc0000409）。换 `_entry.py`（薄包装，import main 后调 main.main()）后稳定。

3. exe 文件名必须是 ASCII
   叫 `串口助手.exe` 会在启动几秒内随机崩（同一二进制改名 ASCII 后 5/5 存活，
   中文名多次 0xc0000409）。所以产物固定叫 `BM_Serial_Assistant.exe`，
   中文名挂在快捷方式上（见 `建快捷方式.ps1`）。

4. Defender 可能在写图标资源那步拦截（BeginUpdateResourceW 报 225 =
   ERROR_VIRUS_INFECTED，并把产物当 Wacatac 删掉）。默认先带图标构建；一旦撞上，
   自动去掉图标重打一次，并提示用快捷方式挂 app.ico。
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.join(HERE, "_buildtools")

# pkg_resources 兼容层：只给构建进程用
sys.path.insert(0, TOOLS)

from PyInstaller.utils.win32 import icon as _icon   # noqa: E402

_NAME = "BM_Serial_Assistant"
_NOOP = lambda *a, **k: None                        # noqa: E731


def _build(args: list, icon_path: str) -> None:
    from PyInstaller.__main__ import run as pyi_run
    pyi_run(args + (["--icon", icon_path] if icon_path else []))


def main() -> int:
    argv = sys.argv[1:]
    console = "--console" in argv
    onedir = "--onedir" in argv

    out = os.path.join(HERE, "_build_console" if console else "_build")
    dist = os.path.join(HERE, "dist_console" if console else "dist")
    name = _NAME + ("_console" if console else "")
    ico = os.path.join(HERE, "app.ico")

    args = [
        "--noconfirm", "--clean",
        "--onedir" if onedir else "--onefile",
        "--console" if console else "--windowed",
        "--name", name,
        "--hidden-import", "serial.tools.list_ports",
        "--hidden-import", "serial.tools.list_ports_windows",
        "--distpath", dist,
        "--workpath", out,
        "--specpath", out,
        os.path.join(HERE, "_entry.py"),
    ]

    original_copy_icons = _icon.CopyIcons
    try:
        _build(args, ico if os.path.exists(ico) else "")
    except Exception as exc:                        # 225 / BeginUpdateResourceW
        print("\n[WARN] 带图标构建失败（多半是 Defender 拦了写资源那一步）：%s" % exc)
        print("[WARN] 去掉图标重打一次，图标改由快捷方式挂载。\n")
        _icon.CopyIcons = _NOOP
        _build(args, "")
    finally:
        _icon.CopyIcons = original_copy_icons

    exe = os.path.join(dist, name, name + ".exe") if onedir else os.path.join(dist, name + ".exe")
    if not os.path.exists(exe):
        print("\n[FAIL] 没有生成 %s" % exe)
        return 1
    print("\n[OK] %s  %.1f MB" % (exe, os.path.getsize(exe) / 1048576.0))
    print("     双击方式：运行同目录的「BM串口助手.lnk」（中文名 + 图标都在快捷方式上）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
