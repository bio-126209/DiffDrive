# -*- coding: utf-8 -*-
"""截一张界面图，用来检查布局（不接串口）。python shot.py [输出文件]"""

import sys

from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication

import bm_protocol as P
import main as app_main


def run() -> int:
    out = sys.argv[1] if len(sys.argv) > 1 else "shot.png"
    app = QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    win = app_main.MainWindow()
    win.resize(1500, 900)
    win.show()

    sess = 0x0123456789ABCDEF
    fb = bytearray(58)
    P.struct.pack_into("<I", fb, 0, 4242)
    P.struct.pack_into("<I", fb, 4, 17)
    P.struct.pack_into("<H", fb, 8, 23)
    fb[10], fb[11], fb[16], fb[17] = 1, 2, 0x1F, 1
    P.struct.pack_into("<i", fb, 18, 199)
    P.struct.pack_into("<i", fb, 22, -12)
    P.struct.pack_into("<i", fb, 26, 205)
    P.struct.pack_into("<i", fb, 30, 193)
    P.struct.pack_into("<q", fb, 34, -1234)
    P.struct.pack_into("<q", fb, 42, 5678)
    P.struct.pack_into("<i", fb, 50, 200)
    P.struct.pack_into("<i", fb, 54, 200)
    win.client.session = sess
    win.client.next_seq = 2
    win.client.attach(lambda b: (True, ""))       # 假传输层，只为了看发送面板渲染

    ack = P.build_frame(P.T_ACK, 1, sess, bytes([P.T_ARM, 0, 1, 2]) + P.struct.pack("<I", 0))
    vel = P.build_frame(P.T_SET_VEL, 2, sess, P.value_set_vel(200, 0))
    fbf = P.build_frame(P.T_FEEDBACK, 33, sess, bytes(fb))
    win.client.on_bytes(ack + fbf)
    win.client.send_arm()
    win.client.send_set_vel(200, 0)
    win.client.send_set_vel(200, 500)
    win.client.send_stop(soft=True)
    win._set_velocity(200, 500)

    def grab() -> None:
        win.grab().save(out)
        app.quit()

    QTimer.singleShot(400, grab)
    app.exec_()
    print("saved", out)
    return 0


if __name__ == "__main__":
    sys.exit(run())
