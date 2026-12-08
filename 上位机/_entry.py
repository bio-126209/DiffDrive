# -*- coding: utf-8 -*-
"""exe 的真实入口：把 main.main() 转到薄包装里调用。

为什么要多这一层：直接用 main.py 当 PyInstaller 入口时，本机上打出的 exe
会在启动几秒后死在 ucrtbase（0xc0000409），而同样代码由薄脚本 import 后调用
一切正常；打包入口换成这个文件后现象消失。
"""

import sys

import main


if __name__ == "__main__":
    sys.exit(main.main())
