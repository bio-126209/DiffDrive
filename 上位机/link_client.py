# -*- coding: utf-8 -*-
"""
BM V1 协议客户端（会话、序号、持续发送、反馈超时自停）

它只做协议语义，不碰界面；界面通过信号拿到结果。

与固件的对应关系（app_Link.c）：
- ARM/CLEAR_FAULT 必须 SEQ=1；SET_VEL 严格递增且从 2 开始。
- QUERY 用 SESSION=0、SEQ=0，只读状态、不取控制权、不续命。
- DISARM_STOP/SOFT_ESTOP 不受 SESSION/SEQ 约束（失联后仍能关断）。
- 令牌会因 STOP/故障/失联而滚动：反馈或 ACK 帧头里的 SESSION 一旦变化，
  这里立刻作废旧序号并从 1 重新开始，同时停掉持续发送（BM.5）。
- 只断 TX 时 MCU 收不到新帧，500 ms 后自己关断；上位机这边按反馈超时
  先停发，两边同时生效（BM.8）。
"""

from __future__ import annotations

import time
from typing import Callable, Dict, Optional, Tuple

from PyQt5.QtCore import QObject, QTimer, pyqtSignal

import bm_protocol as P


class LinkClient(QObject):
    """把"用户点了什么"变成"线上发什么"，把"线上收到什么"变成语义。"""

    txFrame = pyqtSignal(object)        # bm_protocol.Frame（已发出的帧）
    rxFrame = pyqtSignal(object)        # bm_protocol.Frame（已校验的帧）
    log = pyqtSignal(str, int)          # 文本, 级别 0=info 1=warn 2=error
    feedback = pyqtSignal(dict)         # decode_feedback 的结果
    ack = pyqtSignal(dict)              # decode_ack 的结果
    sessionChanged = pyqtSignal(int)    # 新令牌
    streamChanged = pyqtSignal(bool)    # 持续发送开关
    counters = pyqtSignal(dict)         # 计数快照

    LOG_INFO, LOG_WARN, LOG_ERR = 0, 1, 2

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.parser = P.FrameParser()
        self.session: Optional[int] = None
        self.next_seq = 1
        self.last_rx = 0.0
        self.last_tx = 0.0
        self.fb_timeout_ms = 500

        self._tx: Optional[Callable[[bytes], Tuple[bool, str]]] = None
        self._stream_timer: Optional[QTimer] = None
        self._stream_v = 0
        self._stream_w = 0
        self._stream_hz = 20
        self._stale_warned = False

        self.channel_ok = False          # 串口是否打开
        self.n = {
            "tx_frames": 0, "tx_bytes": 0, "rx_frames": 0, "rx_bytes": 0,
            "acks": 0, "feedbacks": 0, "bad_result": 0,
            "tx_fail": 0, "dropped": 0,
        }

    # ------------------------------------------------------------------ #
    # 传输层
    # ------------------------------------------------------------------ #
    def attach(self, tx: Callable[[bytes], Tuple[bool, str]]) -> None:
        self._tx = tx

    def detach(self) -> None:
        self._tx = None
        self.stop_stream()

    def set_channel_ok(self, ok: bool) -> None:
        self.channel_ok = ok
        if not ok:
            self.stop_stream()
            self.parser.reset()
            self.last_rx = 0.0

    # ------------------------------------------------------------------ #
    # 接收
    # ------------------------------------------------------------------ #
    def on_bytes(self, data: bytes) -> None:
        self.n["rx_bytes"] += len(data)
        for f in self.parser.feed(data):
            self.n["rx_frames"] += 1
            self.last_rx = time.monotonic()
            self._adopt_session(f.session, f.type_name)
            self.rxFrame.emit(f)

            if f.ftype == P.T_ACK:
                d = P.decode_ack(f.value)
                if d["valid"]:
                    self.n["acks"] += 1
                    if d["result"] != 0:
                        self.n["bad_result"] += 1
                    self.ack.emit(d)
                    self._on_ack(d)
                else:
                    self.log.emit("ACK 长度异常：%s" % d.get("error", ""), self.LOG_WARN)
            elif f.ftype == P.T_FEEDBACK:
                d = P.decode_feedback(f.value)
                if d["valid"]:
                    self.n["feedbacks"] += 1
                    self.feedback.emit(d)
                    self._stale_warned = False
                else:
                    self.log.emit("FEEDBACK 长度异常：%s" % d.get("error", ""), self.LOG_WARN)
        self.n["dropped"] = self.parser.dropped
        self.counters.emit(dict(self.n))

    def poll(self) -> None:
        """界面 50 ms 定时器调用：半帧超时 + 反馈超时自停。"""
        self.parser.tick()
        if not self._stream_timer:
            return
        if self.last_rx > 0 and (time.monotonic() - self.last_rx) * 1000.0 > self.fb_timeout_ms:
            self.stop_stream()
            self.log.emit(
                "反馈已 %.0f ms 未到达，按 BM.8 停止发送运动帧"
                "（MCU 侧 500 ms 许可到期后自行关断）"
                % ((time.monotonic() - self.last_rx) * 1000.0), self.LOG_ERR)

    # ------------------------------------------------------------------ #
    # 会话与序号
    # ------------------------------------------------------------------ #
    def _adopt_session(self, s: int, source: str) -> None:
        if s == 0:
            return
        if self.session is None:
            self.session = s
            self.sessionChanged.emit(s)
            self.log.emit("取得令牌 %016X（来源 %s）" % (s, source), self.LOG_INFO)
        elif s != self.session:
            old = self.session
            self.session = s
            self.next_seq = 1
            was_stream = self._stream_timer is not None
            self.stop_stream()
            self.sessionChanged.emit(s)
            self.log.emit("令牌已更新 %016X -> %016X（旧会话作废，序号重置为 1%s）"
                          % (old, s, "，持续发送已停止" if was_stream else ""),
                          self.LOG_WARN)

    def _on_ack(self, d: Dict) -> None:
        name = "%s -> %s" % (d["req_name"], d["result_name"])
        if d["result"] == 0:
            self.log.emit("ACK %s（state=%s owner=%s）"
                          % (name, d["state_name"], d["owner_name"]), self.LOG_INFO)
        else:
            lvl = self.LOG_WARN if d["result"] != 5 else self.LOG_ERR
            self.log.emit("ACK %s（state=%s fault=%s）"
                          % (name, d["state_name"], d["fault_text"]), lvl)
        if d["req_name"] == "ARM" and d["result"] == 0:
            self.next_seq = 2               # BM.5：ARM 成功后 SET_VEL 从 2 开始
            self.log.emit("已取得控制权，SET_VEL 将从未序号 2 开始", self.LOG_INFO)
        if d["result"] == 2:                # BAD_SESSION
            self.log.emit("令牌不符：先点 QUERY 取新令牌再 ARM", self.LOG_WARN)

    def clear_session(self) -> None:
        self.session = None
        self.next_seq = 1
        self.stop_stream()

    # ------------------------------------------------------------------ #
    # 发送
    # ------------------------------------------------------------------ #
    def _send(self, raw: bytes, note: str = "") -> bool:
        if self._tx is None:
            self.log.emit("串口未打开，无法发送", self.LOG_ERR)
            return False
        ok, err = self._tx(raw)
        if not ok:
            self.n["tx_fail"] += 1
            self.log.emit(err, self.LOG_ERR)
            self.counters.emit(dict(self.n))
            return False
        self.n["tx_frames"] += 1
        self.n["tx_bytes"] += len(raw)
        self.last_tx = time.monotonic()
        f = P.Frame.parse(raw, self.last_tx)
        self.txFrame.emit(f)
        if note:
            self.log.emit(note, self.LOG_INFO)
        self.counters.emit(dict(self.n))
        return True

    def _require_session(self, what: str) -> bool:
        if self.session is None:
            self.log.emit("%s 需要令牌：先点「QUERY 取令牌」" % what, self.LOG_WARN)
            return False
        return True

    def send_query(self) -> None:
        raw = P.build_frame(P.T_QUERY, 0, 0)
        self._send(raw, "QUERY（SESSION=0 SEQ=0，只读状态）")

    def send_arm(self) -> None:
        if not self._require_session("ARM"):
            return
        raw = P.build_frame(P.T_ARM, 1, self.session)
        if self._send(raw, "ARM seq=1"):
            self.next_seq = 2

    def send_clear_fault(self) -> None:
        if not self._require_session("CLEAR_FAULT"):
            return
        self._send(P.build_frame(P.T_CLEAR_FAULT, 1, self.session),
                   "CLEAR_FAULT seq=1（成功后会换新令牌，届时重新 QUERY→ARM）")

    def send_stop(self, soft: bool = False) -> None:
        """STOP/SOFT_ESTOP 不受 SESSION/SEQ 约束，令牌未知也能发。"""
        sess = self.session if self.session is not None else 0
        t = P.T_SOFT_ESTOP if soft else P.T_DISARM_STOP
        self._send(P.build_frame(t, self.next_seq, sess),
                   "%s（不受令牌/序号约束）" % P.TYPE_NAMES[t])

    def send_set_vel(self, v_mm_s: int, w_mrad_s: int, quiet: bool = False) -> bool:
        if not self._require_session("SET_VEL"):
            return False
        if self.next_seq >= 0xFFFFFF00:
            self.stop_stream()
            self.log.emit("序号接近 u32 上限，按 BM.5 必须先 STOP 再 ARM 新会话", self.LOG_ERR)
            return False
        raw = P.build_frame(P.T_SET_VEL, self.next_seq, self.session,
                            P.value_set_vel(v_mm_s, w_mrad_s))
        note = "" if quiet else "SET_VEL seq=%d v=%d w=%d" % (self.next_seq, v_mm_s, w_mrad_s)
        if not self._send(raw, note):
            return False
        self.next_seq += 1
        return True

    def send_custom(self, ftype: int, seq: int, session: int, value: bytes) -> bool:
        raw = P.build_frame(ftype, seq, session, value)
        return self._send(raw, "自定义帧 %s seq=%d len=%d"
                          % (P.TYPE_NAMES.get(ftype, "0x%02X" % ftype), seq, len(value)))

    def send_raw(self, data: bytes) -> bool:
        """原始字节直发，不做任何组帧（调试用）。"""
        return self._send(data, "原始字节 %d B" % len(data))

    # ------------------------------------------------------------------ #
    # 持续发送
    # ------------------------------------------------------------------ #
    def start_stream(self, v_mm_s: int, w_mrad_s: int, hz: int = 20) -> None:
        if not self._require_session("持续发送"):
            return
        self._stream_v = int(v_mm_s)
        self._stream_w = int(w_mrad_s)
        self._stream_hz = max(1, min(200, int(hz)))
        if self._stream_timer is None:
            self._stream_timer = QTimer(self)
            self._stream_timer.timeout.connect(self._on_stream_tick)
        self._stream_timer.start(max(1, int(1000 / self._stream_hz)))
        self.streamChanged.emit(True)
        self.log.emit("开始持续发送 SET_VEL：%d mm/s, %d mrad/s @ %d Hz"
                      % (self._stream_v, self._stream_w, self._stream_hz), self.LOG_INFO)

    def update_stream_velocity(self, v_mm_s: int, w_mrad_s: int) -> None:
        self._stream_v = int(v_mm_s)
        self._stream_w = int(w_mrad_s)

    def stop_stream(self, quiet: bool = False) -> None:
        if self._stream_timer is not None and self._stream_timer.isActive():
            self._stream_timer.stop()
            self.streamChanged.emit(False)
            if not quiet:
                self.log.emit("停止持续发送", self.LOG_INFO)

    def _on_stream_tick(self) -> None:
        self.send_set_vel(self._stream_v, self._stream_w, quiet=True)

    @property
    def streaming(self) -> bool:
        return self._stream_timer is not None and self._stream_timer.isActive()

    # ------------------------------------------------------------------ #
    def fb_age_ms(self) -> Optional[float]:
        if self.last_rx <= 0:
            return None
        return (time.monotonic() - self.last_rx) * 1000.0
