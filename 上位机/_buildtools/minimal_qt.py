# -*- coding: utf-8 -*-
"""最小 PyQt5 窗口（打包自检用）。开了窗口 2 秒自己退出。"""

import sys

from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication, QLabel


def main() -> int:
    app = QApplication(sys.argv)
    w = QLabel("pack test ok")
    w.resize(240, 80)
    w.show()
    QTimer.singleShot(2000, app.quit)
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
