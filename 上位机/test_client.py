# -*- coding: utf-8 -*-
"""上位机客户端逻辑测试（不弹界面、不接串口）。

覆盖：
  1. 收到 ACK ARM OK 后自动接管令牌、序号归 2；
  2. SET_VEL 逐条组帧、序号递增、字节数正确；
  3. 反馈超时 500 ms 自动停持续发送（对应 BM.8 只断 TX 的收尾）；
  4. BAD_SESSION 的 ACK 会被识别成告警；
  5. 未接传输层时发送被拒，不抛异常。

    python test_client.py
"""

import sys
import time

from PyQt5.QtCore import QCoreApplication

import bm_protocol as P
from link_client import LinkClient

SESS = 0x0123456789ABCDEF
OK = []


def check(cond, msg):
    if not cond:
        raise AssertionError(msg)
    OK.append(msg)


def main() -> int:
    app = QCoreApplication(sys.argv)

    sent = []
    c = LinkClient()
    c.attach(lambda b: (sent.append(bytes(b)) or (True, "")))

    # --- 1. ARM ACK 接管令牌 ---
    ack = P.build_frame(P.T_ACK, 1, SESS,
                        bytes([P.T_ARM, 0, 1, 2]) + P.struct.pack("<I", 0))
    c.on_bytes(ack)
    check(c.session == SESS, "ARM ACK 后令牌被接管：%016X" % c.session)
    check(c.next_seq == 2, "ARM ACK 后下一序号 = 2（实际 %d）" % c.next_seq)

    # --- 2. SET_VEL 组帧 ---
    del sent[:]
    r = c.send_set_vel(200, 500)
    check(r, "SET_VEL 已发出")
    check(len(sent) == 1 and len(sent[0]) == 30, "SET_VEL 帧长 30 B（实际 %s）"
          % [len(s) for s in sent])
    f = P.check_frame(sent[0])
    check(f[0], "发出去的 SET_VEL 自己也能被校验通过")
    fr = P.Frame.parse(sent[0])
    check(fr.seq == 2 and fr.ftype == P.T_SET_VEL, "帧内 SEQ=2、TYPE=SET_VEL")
    check(c.next_seq == 3, "序号自增到 3")

    # --- 3. 反馈超时停流 ---
    c.start_stream(200, 0, 20)
    check(c.streaming, "持续发送已启动")
    logs = []
    c.log.connect(lambda m, lv: logs.append((lv, m)))
    c.last_rx = time.monotonic() - 0.6          # 假装 600 ms 没收到反馈
    del sent[:]
    c.poll()
    check(not c.streaming, "反馈超时 500 ms 后自动停止持续发送")
    check(any(lv == 2 and "反馈已" in m for lv, m in logs),
          "停流同时给出「反馈超时」告警，不静默停")

    # --- 4. BAD_SESSION 告警 ---
    warns = []
    c.log.connect(lambda m, lv: warns.append((lv, m)))
    bad = P.build_frame(P.T_ACK, 2, 0xDEADBEEFDEADBEEF,
                        bytes([P.T_SET_VEL, 2, 1, 2])
                        + P.struct.pack("<I", 0))
    c.on_bytes(bad)
    check(any(lv >= 1 and "令牌不符" in m for lv, m in warns),
          "SET_VEL 被回 BAD_SESSION 时界面收到「令牌不符」告警")

    # --- 5. 无传输层 ---
    c2 = LinkClient()
    check(c2.send_set_vel(1, 1) is False, "未接传输层时发送返回 False 而不是抛异常")

    # --- 6. 未取到令牌不许发 SET_VEL ---
    c2.attach(lambda b: (True, ""))
    c3 = LinkClient()
    c3.attach(lambda b: (True, ""))
    check(c3.send_set_vel(1, 1) is False, "没有令牌时不发 SET_VEL")

    for m in OK:
        print("[PASS]", m)
    print("\n%d 项全通过" % len(OK))
    return 0


if __name__ == "__main__":
    sys.exit(main())
