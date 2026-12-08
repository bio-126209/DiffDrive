# -*- coding: utf-8 -*-
"""极简 pkg_resources 兼容层（只在打包阶段用，不进 exe）。

背景：setuptools 84 起不再提供 pkg_resources，而 PyInstaller 6.x 的依赖 altgraph
在 import 时执行 `pkg_resources.require("altgraph")[0].version`，于是打包直接崩在
`ModuleNotFoundError: No module named 'pkg_resources'`。

这里顶一个只实现「取版本号」的壳，通过 PYTHONPATH 注入给打包进程用；
系统 Python 环境一个字节都不改。打包完成后本目录可以直接删。
"""

import importlib.metadata as _md


class DistributionNotFound(Exception):
    """与真实 pkg_resources 同名，供调用方 except。"""


class _Distribution(object):
    def __init__(self, name):
        self.project_name = name
        try:
            self.version = _md.version(name)
        except Exception:
            self.version = "0.0.0"

    @property
    def key(self):
        return self.project_name.lower()


def get_distribution(name):
    return _Distribution(name)


def require(name):
    return [get_distribution(name)]


def iter_entry_points(*_a, **_k):
    return iter(())


def resource_filename(package_or_requirement, resource_name):
    import os
    return os.path.join(os.path.dirname(package_or_requirement), resource_name)


class _WorkingSet(object):
    @staticmethod
    def require(_name):
        return []


working_set = _WorkingSet()
