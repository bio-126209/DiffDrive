# -*- coding: utf-8 -*-
"""PYTHONPATH 里的 sitecustomize：解释器启动时自动打上打包补丁。

只影响打包进程，不影响运行 exe 的用户环境。
"""

try:
    import pyi_norepack  # noqa: F401
except Exception:       # 补丁失败不影响 pyinstaller 自身启动，错误会自己冒出来
    pass
