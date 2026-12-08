# -*- coding: utf-8 -*-
"""打包补丁：跳过 PyInstaller 往 exe 里写图标的步骤。

为什么：本机 Windows Defender 实时防护会在 PyInstaller「剥离资源后重新写入图标」
这一步直接拦截（`BeginUpdateResourceW` 报 225 = ERROR_VIRUS_INFECTED），
并把刚生成的 exe 当 Wacatac 类家族删掉（ThreatID 2147782947，两小时内两例）。
实测单独复制 PyInstaller 的 bootloader 不会被删，所以问题出在资源改写这一步，
而不是 bootloader 内容本身。

跳过 CopyIcons 后 exe 不带自定义图标，但能正常生成；图标在资源管理器里
用同目录的快捷方式（`创建快捷方式.ps1`）挂 app.ico 即可。
"""

from PyInstaller.utils.win32 import icon as _icon

_icon.CopyIcons = lambda *a, **k: None       # noqa: E731
