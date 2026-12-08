# -*- coding: utf-8 -*-
"""离屏冒烟测试：不接串口，只验证界面能构建、协议自测能过、假帧能渲染。

    python smoke_test.py
"""

import sys

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QApplication

import bm_protocol as P
import main as app_main


def run() -> int:
    app = QApplication(sys.argv)
    app.setStyle("Fusion")

    for line in P.self_test():
        print("[PASS]", line)

    win = app_main.MainWindow()
    win.show()

    # 灌一帧真实的反馈（58 B）与一条 ACK，检查解码与渲染不炸
    fb = bytearray(58)
    P.struct.pack_into("<I", fb, 0, 4242)
    P.struct.pack_into("<I", fb, 4, 17)
    P.struct.pack_into("<H", fb, 8, 23)
    fb[10] = 1
    fb[11] = 2
    P.struct.pack_into("<I", fb, 12, 0)
    fb[16] = 0x1F
    fb[17] = 1
    P.struct.pack_into("<i", fb, 18, 199)
    P.struct.pack_into("<i", fb, 22, -12)
    P.struct.pack_into("<i", fb, 26, 205)
    P.struct.pack_into("<i", fb, 30, 193)
    P.struct.pack_into("<q", fb, 34, -1234)
    P.struct.pack_into("<q", fb, 42, 5678)
    P.struct.pack_into("<i", fb, 50, 200)
    P.struct.pack_into("<i", fb, 54, 200)

    sess = 0x0123456789ABCDEF
    ack = P.build_frame(P.T_ACK, 1, sess,
                        bytes([P.T_ARM, 0, 1, 2]) + P.struct.pack("<I", 0))
    fb_frame = P.build_frame(P.T_FEEDBACK, 33, sess, bytes(fb))
    win.client.on_bytes(ack + fb_frame)

    # 检查表格确实被填了
    cell = win.tbl.item(0, 1).text()
    assert "REMOTE" in cell, cell
    assert win.lbl_core.text().find("REMOTE") >= 0
    print("[PASS] ACK/FEEDBACK 已解码并刷进界面：", cell)

    # 发送侧：没有串口时点发送应只在事件面板报错，不崩
    win._send_once()
    print("[PASS] 未打开串口时发送被安全拒绝")

    # 组帧预览
    win._set_velocity(200, 0)
    win.client.session = sess
    win.client.next_seq = 2
    win._on_velocity_changed()
    preview = win.lbl_preview.text()
    assert "AA 55 01 02 08 00 02 00 00 00 EF CD AB 89 67 45 23 01 C8 00 00 00 00 00 00 00" in preview, preview
    print("[PASS] 预览帧与 BM.9 例帧一致")

    QTimer.singleShot(300, app.quit)
    app.exec_()
    print("[PASS] 界面构建与退出正常")
    return 0


if __name__ == "__main__":
    sys.exit(run())
