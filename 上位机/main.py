# -*- coding: utf-8 -*-
"""
BM V1 串口助手（PyQt5）

- 串口参数：端口、波特率、数据位、停止位、校验、流控。
- 指令面板：ARM / DISARM_STOP / SOFT_ESTOP / CLEAR_FAULT / QUERY，
  速度（v mm/s、w mrad/s，可单发可 20/50 Hz 持续发），自定义帧，原始字节。
- 自动组帧：选好参数点发送，本程序按 BM.3 组帧、算 CRC16/CCITT-FALSE 再发出。
- 发送面板：记下每一帧的语义摘要与线上十六进制。
- 接收面板：解析 ACK / FEEDBACK，逐字段解码；也可切到纯 HEX 看原始字节。

协议细节见 D:\\VScode\\STM32F407\\Demo\\联调.md 第 6781-6899 行。
"""

from __future__ import annotations

import html
import os
import sys
import time
from datetime import datetime
from typing import List, Optional, Tuple

from PyQt5.QtCore import QSettings, QSize, Qt, QTimer
from PyQt5.QtGui import QFont, QIcon, QTextCursor
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QFileDialog, QFormLayout, QGridLayout,
    QGroupBox, QHBoxLayout, QHeaderView, QLabel, QLineEdit, QMainWindow,
    QMessageBox, QPlainTextEdit, QPushButton, QScrollArea, QSizePolicy,
    QSlider, QSpinBox, QSplitter, QTableWidget, QTableWidgetItem, QVBoxLayout,
    QWidget,
)

import bm_protocol as P
import serial_worker as SW
from link_client import LinkClient

APP_TITLE = "BM V1 串口助手 — STM32F407 差速底盘"

COLOR_TX = "#1565C0"
COLOR_RX = "#2E7D32"
COLOR_ACK = "#00695C"
COLOR_WARN = "#E65100"
COLOR_ERR = "#C62828"
COLOR_DIM = "#607D8B"

MONO = QFont("Consolas", 9)
MONO.setStyleHint(QFont.Monospace)


def ts_text(ts: Optional[float] = None) -> str:
    t = datetime.fromtimestamp(ts) if ts else datetime.now()
    return t.strftime("%H:%M:%S.") + "%03d" % (t.microsecond // 1000)


def hex_text(data: bytes, limit: int = 0) -> str:
    body = data if not limit or len(data) <= limit else data[:limit]
    s = " ".join("%02X" % b for b in body)
    if limit and len(data) > limit:
        s += " …(%d B)" % len(data)
    return s


def hex_block(data: bytes, per_line: int = 16, indent: str = "&nbsp;" * 5) -> str:
    """按 16 B 折行的十六进制，长帧（反馈 58 B）不会把 CRC 挤出面板外。"""
    out = []
    for i in range(0, len(data), per_line):
        out.append("<br>%s%s" % (indent, " ".join("%02X" % b for b in data[i:i + per_line])))
    return "".join(out)


class LogPanel(QGroupBox):
    """发送/接收/事件共用的一块只读日志窗，带时间戳、HEX、清空、保存。"""

    def __init__(self, title: str, show_hex_default: bool = True, parent=None) -> None:
        super().__init__(title, parent)
        self.view = QPlainTextEdit()
        self.view.setReadOnly(True)
        self.view.setFont(MONO)
        self.view.setMaximumBlockCount(20000)
        self.view.setLineWrapMode(QPlainTextEdit.WidgetWidth)

        self.cb_ts = QCheckBox("时间戳")
        self.cb_ts.setChecked(True)
        self.cb_hex = QCheckBox("HEX")
        self.cb_hex.setChecked(show_hex_default)
        self.cb_auto = QCheckBox("自动滚动")
        self.cb_auto.setChecked(True)
        btn_clear = QPushButton("清空")
        btn_save = QPushButton("保存…")
        btn_clear.setMaximumWidth(64)
        btn_save.setMaximumWidth(74)

        bar = QHBoxLayout()
        bar.setContentsMargins(2, 0, 2, 0)
        bar.addWidget(self.cb_ts)
        bar.addWidget(self.cb_hex)
        bar.addWidget(self.cb_auto)
        bar.addStretch(1)
        bar.addWidget(btn_clear)
        bar.addWidget(btn_save)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(6, 4, 6, 6)
        lay.addLayout(bar)
        lay.addWidget(self.view, 1)

        btn_clear.clicked.connect(self.view.clear)
        btn_save.clicked.connect(self.save)

    def append_line(self, color: str, head: str, desc: str, raw: Optional[bytes] = None) -> None:
        parts: List[str] = []
        if self.cb_ts.isChecked():
            parts.append('<span style="color:%s">[%s]</span> ' % (COLOR_DIM, ts_text()))
        parts.append('<span style="color:%s"><b>%s</b> %s</span>'
                     % (color, html.escape(head), html.escape(desc)))
        if raw is not None and self.cb_hex.isChecked():
            parts.append('<span style="color:%s">%s</span>'
                         % (COLOR_DIM, hex_block(raw)))
        self.view.appendHtml("".join(parts))
        if self.cb_auto.isChecked():
            self.view.moveCursor(QTextCursor.End)
            self.view.verticalScrollBar().setValue(self.view.verticalScrollBar().maximum())
            # 光标会被带到行尾把内容横向卷走，这里强制回到行首
            self.view.horizontalScrollBar().setValue(0)

    def save(self) -> None:
        path, _ = QFileDialog.getSaveFileName(
            self, "保存日志", "bm_log_%s.txt" % datetime.now().strftime("%Y%m%d_%H%M%S"),
            "文本文件 (*.txt);;所有文件 (*)")
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8") as fh:
                fh.write(self.view.toPlainText())
        except Exception as exc:
            QMessageBox.warning(self, "保存失败", str(exc))


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle(APP_TITLE)
        self.resize(1500, 900)
        self.setMinimumSize(1180, 720)

        self.client = LinkClient(self)
        self.worker: Optional[SW.SerialWorker] = None

        self._build_ui()
        self._wire()
        self.refresh_ports()
        self._restore_settings()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._on_poll)
        self.timer.start(50)

    # ------------------------------------------------------------------ #
    # 界面
    # ------------------------------------------------------------------ #
    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 8)

        root.addWidget(self._build_serial_bar())

        split = QSplitter(Qt.Horizontal)
        split.addWidget(self._build_left_panel())
        split.addWidget(self._build_center_panel())
        split.addWidget(self._build_right_panel())
        split.setStretchFactor(0, 0)
        split.setStretchFactor(1, 1)
        split.setStretchFactor(2, 0)
        split.setSizes([510, 660, 400])
        root.addWidget(split, 1)

        self.lbl_status = QLabel("未连接")
        self.statusBar().addWidget(self.lbl_status, 1)
        self.lbl_counters = QLabel("")
        self.statusBar().addPermanentWidget(self.lbl_counters)

    def _build_serial_bar(self) -> QWidget:
        box = QGroupBox("串口")
        lay = QHBoxLayout(box)
        lay.setContentsMargins(8, 6, 8, 6)

        self.cmb_port = QComboBox()
        self.cmb_port.setEditable(True)
        self.cmb_port.setMinimumWidth(210)
        self.btn_refresh = QPushButton("刷新")
        self.btn_refresh.setMaximumWidth(56)

        self.cmb_baud = QComboBox()
        self.cmb_baud.setEditable(True)
        for b in ("115200", "921600", "460800", "230400", "57600", "38400", "19200", "9600"):
            self.cmb_baud.addItem(b)
        self.cmb_baud.setCurrentText("115200")
        self.cmb_baud.setMinimumWidth(96)

        self.cmb_bytesize = QComboBox()
        self.cmb_bytesize.addItems(["8", "7", "6", "5"])
        self.cmb_stop = QComboBox()
        self.cmb_stop.addItems(["1", "1.5", "2"])
        self.cmb_parity = QComboBox()
        self.cmb_parity.addItems(list(SW.PARITY_MAP.keys()))
        self.cmb_flow = QComboBox()
        self.cmb_flow.addItems(list(SW.FLOW_MAP.keys()))

        self.btn_open = QPushButton("打开串口")
        self.btn_open.setCheckable(True)
        self.btn_open.setMinimumWidth(96)

        for w in (QLabel("端口"), self.cmb_port, self.btn_refresh,
                  QLabel("波特率"), self.cmb_baud,
                  QLabel("数据位"), self.cmb_bytesize,
                  QLabel("停止位"), self.cmb_stop,
                  QLabel("校验"), self.cmb_parity,
                  QLabel("流控"), self.cmb_flow):
            lay.addWidget(w)
        lay.addStretch(1)
        lay.addWidget(self.btn_open)

        tip = ("固件固定 115200 8N1 无流控（USART2）；其余组合留给调试，"
               "改错参数只会得到一堆坏帧。")
        for w in (self.cmb_baud, self.cmb_bytesize, self.cmb_stop, self.cmb_parity, self.cmb_flow):
            w.setToolTip(tip)
        return box

    def _build_left_panel(self) -> QWidget:
        panel = QWidget()
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 6, 0)

        # --- 令牌 ---
        gb_sess = QGroupBox("会话令牌 SESSION")
        f = QFormLayout(gb_sess)
        row = QHBoxLayout()
        self.ed_session = QLineEdit()
        self.ed_session.setFont(MONO)
        self.ed_session.setMinimumWidth(150)
        self.ed_session.setPlaceholderText("16 位十六进制，如 0123456789ABCDEF")
        self.btn_query = QPushButton("QUERY 取令牌")
        self.btn_query.setMinimumWidth(104)
        row.addWidget(self.ed_session, 1)
        row.addWidget(self.btn_query)
        f.addRow("令牌", row)

        self.lbl_core = QLabel("state=— owner=— drive_en=— 故障：—")
        self.lbl_core.setWordWrap(True)
        self.lbl_core.setStyleSheet(
            "QLabel{background:#ECEFF1;border:1px solid #CFD8DC;border-radius:3px;"
            "padding:4px;font-family:Consolas;}")
        f.addRow("当前状态", self.lbl_core)

        self.lbl_age = QLabel("反馈年龄：—")
        self.lbl_age.setFont(MONO)
        f.addRow("", self.lbl_age)
        lay.addWidget(gb_sess)

        # --- 控制命令 ---
        gb_cmd = QGroupBox("控制命令")
        g = QGridLayout(gb_cmd)
        self.btn_arm = QPushButton("ARM（取控制权）")
        self.btn_disarm = QPushButton("DISARM_STOP（撤权关断）")
        self.btn_estop = QPushButton("SOFT_ESTOP（软件急停）")
        self.btn_clear = QPushButton("CLEAR_FAULT（清故障）")
        self.btn_arm.setMinimumHeight(32)
        self.btn_disarm.setMinimumHeight(32)
        self.btn_estop.setMinimumHeight(32)
        self.btn_clear.setMinimumHeight(32)
        g.addWidget(self.btn_arm, 0, 0)
        g.addWidget(self.btn_clear, 0, 1)
        g.addWidget(self.btn_disarm, 1, 0)
        g.addWidget(self.btn_estop, 1, 1)
        hint = QLabel("ARM/CLEAR_FAULT 必须 SEQ=1；STOP/ESTOP 不受令牌约束，"
                      "失联后仍可请求关断。CLEAR_FAULT 需已停稳且故障源消失。")
        hint.setWordWrap(True)
        hint.setStyleSheet("color:%s;" % COLOR_DIM)
        g.addWidget(hint, 2, 0, 1, 2)
        lay.addWidget(gb_cmd)

        # --- 速度 ---
        gb_vel = QGroupBox("速度指令 SET_VEL")
        v = QVBoxLayout(gb_vel)

        row_v = QHBoxLayout()
        self.sl_v = QSlider(Qt.Horizontal)
        self.sl_v.setRange(-2000, 2000)
        self.sl_v.setMinimumWidth(80)
        self.sp_v = QSpinBox()
        self.sp_v.setRange(-2000, 2000)
        self.sp_v.setSuffix(" mm/s")
        self.sp_v.setMaximumWidth(112)
        row_v.addWidget(QLabel("v"))
        row_v.addWidget(self.sl_v, 1)
        row_v.addWidget(self.sp_v)
        v.addLayout(row_v)

        row_w = QHBoxLayout()
        self.sl_w = QSlider(Qt.Horizontal)
        self.sl_w.setRange(-4000, 4000)
        self.sl_w.setMinimumWidth(80)
        self.sp_w = QSpinBox()
        self.sp_w.setRange(-4000, 4000)
        self.sp_w.setSuffix(" mrad/s")
        self.sp_w.setMaximumWidth(124)
        row_w.addWidget(QLabel("w"))
        row_w.addWidget(self.sl_w, 1)
        row_w.addWidget(self.sp_w)
        v.addLayout(row_w)

        presets = QGridLayout()
        presets.setSpacing(4)
        for i, (text, vv, ww) in enumerate((("前进 200", 200, 0), ("后退 200", -200, 0),
                                            ("左转 500", 0, 500), ("右转 500", 0, -500),
                                            ("停 (0,0)", 0, 0))):
            b = QPushButton(text)
            b.setMinimumWidth(72)
            b.clicked.connect(lambda _c=False, a=vv, b2=ww: self._set_velocity(a, b2))
            presets.addWidget(b, i // 3, i % 3)
        v.addLayout(presets)

        send_row = QHBoxLayout()
        self.btn_send_once = QPushButton("发送一次")
        self.btn_stream = QPushButton("持续发送")
        self.btn_stream.setCheckable(True)
        self.cmb_rate = QComboBox()
        self.cmb_rate.addItems(["20 Hz", "50 Hz", "10 Hz", "100 Hz"])
        self.cmb_rate.setCurrentText("20 Hz")
        send_row.addWidget(self.btn_send_once)
        send_row.addWidget(self.btn_stream)
        send_row.addWidget(self.cmb_rate)
        v.addLayout(send_row)

        self.lbl_preview = QLabel()
        self.lbl_preview.setFont(MONO)
        self.lbl_preview.setWordWrap(True)
        self.lbl_preview.setStyleSheet("color:%s;" % COLOR_DIM)
        v.addWidget(self.lbl_preview)
        lay.addWidget(gb_vel)

        # --- 自定义帧 ---
        gb_cust = QGroupBox("自定义帧（手工指定 TYPE / VALUE）")
        f2 = QFormLayout(gb_cust)
        self.ed_type = QLineEdit("02")
        self.ed_type.setFont(MONO)
        self.ed_type.setMaximumWidth(60)
        self.sp_seq = QSpinBox()
        self.sp_seq.setRange(0, 2147483647)
        row_t = QHBoxLayout()
        row_t.addWidget(QLabel("TYPE(hex)"))
        row_t.addWidget(self.ed_type)
        row_t.addWidget(QLabel("SEQ"))
        row_t.addWidget(self.sp_seq)
        row_t.addStretch(1)
        f2.addRow(row_t)

        self.ed_cust_value = QLineEdit()
        self.ed_cust_value.setFont(MONO)
        self.ed_cust_value.setPlaceholderText("VALUE 的十六进制，如 C8 00 00 00 00 00 00 00")
        f2.addRow("VALUE", self.ed_cust_value)

        row_c = QHBoxLayout()
        self.btn_fill = QPushButton("填入当前令牌/序号")
        self.btn_send_cust = QPushButton("组帧并发送")
        row_c.addWidget(self.btn_fill)
        row_c.addWidget(self.btn_send_cust)
        f2.addRow(row_c)
        lay.addWidget(gb_cust)

        # --- 原始字节 ---
        gb_raw = QGroupBox("原始字节（不组帧，调试用）")
        h = QHBoxLayout(gb_raw)
        self.ed_raw = QLineEdit()
        self.ed_raw.setFont(MONO)
        self.ed_raw.setPlaceholderText("AA 55 01 ...")
        self.btn_send_raw = QPushButton("发送")
        self.btn_send_raw.setMaximumWidth(64)
        h.addWidget(self.ed_raw, 1)
        h.addWidget(self.btn_send_raw)
        lay.addWidget(gb_raw)

        lay.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidget(panel)
        scroll.setWidgetResizable(True)
        scroll.setMinimumWidth(0)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        return scroll

    def _build_center_panel(self) -> QWidget:
        split = QSplitter(Qt.Vertical)
        self.panel_tx = LogPanel("发送记录（已组帧发出）", show_hex_default=True)
        self.panel_rx = LogPanel("接收记录（已解析）", show_hex_default=True)
        self.panel_ev = LogPanel("事件", show_hex_default=False)
        self.panel_ev.setMaximumHeight(200)
        split.addWidget(self.panel_tx)
        split.addWidget(self.panel_rx)
        split.addWidget(self.panel_ev)
        split.setSizes([380, 380, 140])
        return split

    def _build_right_panel(self) -> QWidget:
        box = QGroupBox("反馈字段（BM.7，58 B）")
        lay = QVBoxLayout(box)
        lay.setContentsMargins(6, 6, 6, 6)

        self.tbl = QTableWidget(0, 2)
        self.tbl.setHorizontalHeaderLabels(["字段", "值"])
        self.tbl.verticalHeader().setVisible(False)
        self.tbl.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl.setSelectionMode(QTableWidget.NoSelection)
        self.tbl.setColumnWidth(0, 168)
        self.tbl.horizontalHeader().setSectionResizeMode(0, QHeaderView.Interactive)
        self.tbl.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        self.tbl.setFont(MONO)
        lay.addWidget(self.tbl, 1)

        self.lbl_fault = QLabel("故障位：—")
        self.lbl_fault.setWordWrap(True)
        self.lbl_fault.setStyleSheet("color:%s;" % COLOR_WARN)
        lay.addWidget(self.lbl_fault)

        self._fb_rows = [
            ("state", "控制状态"),
            ("owner", "控制者"),
            ("drive_en", "驱动许可 drive_en"),
            ("cmd_age_ms", "命令年龄 (ms)"),
            ("last_cmd_seq", "最近接受 SET_VEL 序号"),
            ("sample_ms", "采样毫秒"),
            ("v_actual_mm_s", "实际线速度 (mm/s)"),
            ("w_actual_mrad_s", "实际角速度 (mrad/s)"),
            ("left_actual_mm_s", "左轮实际 (mm/s)"),
            ("right_actual_mm_s", "右轮实际 (mm/s)"),
            ("left_target_mm_s", "左轮目标 (mm/s)"),
            ("right_target_mm_s", "右轮目标 (mm/s)"),
            ("left_count", "左轮累计计数"),
            ("right_count", "右轮累计计数"),
            ("valid_text", "有效位"),
        ]
        self.tbl.setRowCount(len(self._fb_rows))
        for i, (_k, label) in enumerate(self._fb_rows):
            self.tbl.setItem(i, 0, QTableWidgetItem(label))
            self.tbl.setItem(i, 1, QTableWidgetItem("—"))
        box.setMinimumWidth(360)
        return box

    # ------------------------------------------------------------------ #
    # 信号
    # ------------------------------------------------------------------ #
    def _wire(self) -> None:
        self.btn_refresh.clicked.connect(self.refresh_ports)
        self.btn_open.clicked.connect(self._toggle_port)

        self.sl_v.valueChanged.connect(self.sp_v.setValue)
        self.sp_v.valueChanged.connect(self.sl_v.setValue)
        self.sl_w.valueChanged.connect(self.sp_w.setValue)
        self.sp_w.valueChanged.connect(self.sl_w.setValue)
        for w in (self.sp_v, self.sp_w):
            w.valueChanged.connect(self._on_velocity_changed)

        self.btn_query.clicked.connect(self.client.send_query)
        self.btn_arm.clicked.connect(self.client.send_arm)
        self.btn_disarm.clicked.connect(lambda: self.client.send_stop(soft=False))
        self.btn_estop.clicked.connect(lambda: self.client.send_stop(soft=True))
        self.btn_clear.clicked.connect(self.client.send_clear_fault)

        self.btn_send_once.clicked.connect(self._send_once)
        self.btn_stream.toggled.connect(self._toggle_stream)

        self.btn_fill.clicked.connect(self._fill_custom)
        self.btn_send_cust.clicked.connect(self._send_custom)
        self.btn_send_raw.clicked.connect(self._send_raw)

        c = self.client
        c.txFrame.connect(self._on_tx_frame)
        c.rxFrame.connect(self._on_rx_frame)
        c.log.connect(self._on_log)
        c.feedback.connect(self._on_feedback)
        c.ack.connect(self._on_ack)
        c.sessionChanged.connect(self._on_session)
        c.streamChanged.connect(self._on_stream_changed)
        c.counters.connect(self._on_counters)

        self._on_velocity_changed()

    # ------------------------------------------------------------------ #
    # 串口
    # ------------------------------------------------------------------ #
    def refresh_ports(self) -> None:
        cur = self.cmb_port.currentText()
        self.cmb_port.blockSignals(True)
        self.cmb_port.clear()
        ports = SW.list_serial_ports()
        if ports:
            self.cmb_port.addItems(ports)
        if ports:
            idx = self.cmb_port.findText(cur)
            if idx >= 0:
                self.cmb_port.setCurrentIndex(idx)
            else:
                # 记住的端口不在了（重插 USB 会让 CH340 换号，例如 COM5→COM8）
                # 落到列表第一项：list_serial_ports() 已把 USB 转串口排在蓝牙前面。
                self.cmb_port.setCurrentIndex(0)
                if cur.strip():
                    self._on_log("端口 %s 不在了，已切换到 %s"
                                 % (cur.strip(), self.cmb_port.currentText()),
                                 LinkClient.LOG_WARN)
        self.cmb_port.blockSignals(False)
        if not ports:
            self._on_log("没有检测到串口，插线后点「刷新」", LinkClient.LOG_WARN)

    def _serial_cfg(self) -> dict:
        return {
            "port": SW.port_device(self.cmb_port.currentText()),
            "baud": self.cmb_baud.currentText().strip() or "115200",
            "bytesize": self.cmb_bytesize.currentText(),
            "stopbits": self.cmb_stop.currentText(),
            "parity": self.cmb_parity.currentText(),
            "flow": self.cmb_flow.currentText(),
        }

    def _toggle_port(self) -> None:
        if self.worker is not None:
            self._close_port()
            return

        cfg = self._serial_cfg()
        if not cfg["port"]:
            self._on_log("先选一个串口", LinkClient.LOG_WARN)
            self.btn_open.setChecked(False)
            return
        try:
            int(cfg["baud"])
        except ValueError:
            self._on_log("波特率必须是数字", LinkClient.LOG_ERR)
            self.btn_open.setChecked(False)
            return

        self.worker = SW.SerialWorker(cfg)
        self.worker.dataReceived.connect(self.client.on_bytes)
        self.worker.opened.connect(self._on_port_opened)
        self.worker.closed.connect(self._on_port_closed)
        self.worker.errorOccurred.connect(
            lambda m: self._on_log(m, LinkClient.LOG_ERR))
        self.client.attach(self.worker.send)
        self.btn_open.setText("正在打开…")
        self.worker.start()

    def _close_port(self) -> None:
        self.client.stop_stream(quiet=True)
        self.client.detach()
        if self.worker is not None:
            self.worker.stop()
            self.worker = None
        self._on_port_closed()

    def _set_cfg_enabled(self, on: bool) -> None:
        for w in (self.cmb_port, self.btn_refresh, self.cmb_baud, self.cmb_bytesize,
                  self.cmb_stop, self.cmb_parity, self.cmb_flow):
            w.setEnabled(on)

    def _on_port_opened(self, desc: str) -> None:
        self.btn_open.setChecked(True)
        self.btn_open.setText("关闭串口")
        self._set_cfg_enabled(False)
        self.client.set_channel_ok(True)
        self.lbl_status.setText("已连接：%s" % desc)
        self._on_log("串口已打开：%s" % desc, LinkClient.LOG_INFO)
        self.client.send_query()

    def _on_port_closed(self) -> None:
        # 打开失败也会走到这里：把 worker 清掉，否则下次点「打开串口」变成了先关再开
        if self.worker is not None and not self.worker.isRunning():
            self.worker = None
        self.btn_open.setChecked(False)
        self.btn_open.setText("打开串口")
        self._set_cfg_enabled(True)
        self.client.set_channel_ok(False)
        self.lbl_status.setText("未连接")
        self.btn_stream.setChecked(False)

    # ------------------------------------------------------------------ #
    # 速度
    # ------------------------------------------------------------------ #
    def _set_velocity(self, v: int, w: int) -> None:
        self.sp_v.setValue(int(v))
        self.sp_w.setValue(int(w))

    def _velocity(self) -> Tuple[int, int]:
        return self.sp_v.value(), self.sp_w.value()

    def _on_velocity_changed(self) -> None:
        v, w = self._velocity()
        if self.client.streaming:
            self.client.update_stream_velocity(v, w)
        sess = self.client.session or 0
        seq = self.client.next_seq
        raw = P.build_frame(P.T_SET_VEL, seq, sess, P.value_set_vel(v, w))
        self.lbl_preview.setText("下一帧预览（%d B）：%s" % (len(raw), hex_text(raw)))

    def _send_once(self) -> None:
        v, w = self._velocity()
        self.client.send_set_vel(v, w)

    def _toggle_stream(self, on: bool) -> None:
        if on:
            hz = int(self.cmb_rate.currentText().split()[0])
            v, w = self._velocity()
            self.client.start_stream(v, w, hz)
        else:
            self.client.stop_stream()

    def _on_stream_changed(self, on: bool) -> None:
        if self.btn_stream.isChecked() != on:
            self.btn_stream.blockSignals(True)
            self.btn_stream.setChecked(on)
            self.btn_stream.blockSignals(False)

    # ------------------------------------------------------------------ #
    # 自定义帧 / 原始字节
    # ------------------------------------------------------------------ #
    def _fill_custom(self) -> None:
        self.sp_seq.setValue(min(self.client.next_seq, 2147483647))
        if self.client.session is not None:
            self.ed_session.setText("%016X" % self.client.session)
        self._on_log("已填入当前序号 %d 与令牌 %s"
                     % (self.client.next_seq, self.ed_session.text()), LinkClient.LOG_INFO)

    def _send_custom(self) -> None:
        try:
            ftype = int(self.ed_type.text().strip() or "0", 16)
        except ValueError:
            self._on_log("TYPE 不是合法十六进制", LinkClient.LOG_ERR)
            return
        try:
            value = bytes.fromhex(self.ed_cust_value.text())
        except ValueError:
            self._on_log("VALUE 不是合法十六进制（用空格分隔的两位字节）", LinkClient.LOG_ERR)
            return
        if len(value) > P.MAX_VALUE_LEN:
            self._on_log("VALUE 超过 64 B", LinkClient.LOG_ERR)
            return
        sess = self.client.session
        if sess is None:
            try:
                sess = int(self.ed_session.text().strip() or "0", 16)
            except ValueError:
                sess = 0
        self.client.send_custom(ftype, self.sp_seq.value(), sess, value)

    def _send_raw(self) -> None:
        try:
            data = bytes.fromhex(self.ed_raw.text())
        except ValueError:
            self._on_log("原始字节不是合法十六进制", LinkClient.LOG_ERR)
            return
        if data:
            self.client.send_raw(data)

    # ------------------------------------------------------------------ #
    # 客户端事件
    # ------------------------------------------------------------------ #
    def _on_tx_frame(self, f: P.Frame) -> None:
        self.panel_tx.append_line(COLOR_TX, "→ " + f.type_name, P.describe_frame(f), f.raw)

    def _on_rx_frame(self, f: P.Frame) -> None:
        color = COLOR_ACK if f.ftype == P.T_ACK else COLOR_RX
        self.panel_rx.append_line(color, "← " + f.type_name, P.describe_frame(f), f.raw)

    def _on_log(self, text: str, level: int) -> None:
        color = {0: COLOR_DIM, 1: COLOR_WARN, 2: COLOR_ERR}.get(level, COLOR_DIM)
        tag = {0: "·", 1: "!", 2: "×"}.get(level, "·")
        self.panel_ev.append_line(color, tag, text)

    def _on_session(self, session: int) -> None:
        self.ed_session.setText("%016X" % session)
        self.sp_seq.setValue(min(self.client.next_seq, 2147483647))

    def _on_ack(self, d: dict) -> None:
        color = COLOR_ACK if d["result"] == 0 else COLOR_WARN
        txt = "%s → %s｜state=%s owner=%s fault=%s" % (
            d["req_name"], d["result_name"], d["state_name"], d["owner_name"], d["fault_text"])
        self.panel_ev.append_line(color, "ACK", txt)
        if d["result"] == 2:
            self.client.send_query()            # 令牌不符：自动补一次 QUERY
        if d["result"] != 0:
            self._set_core_label(d["state_name"], d["owner_name"], "-", d["fault_text"])

    def _on_feedback(self, d: dict) -> None:
        for i, (key, _label) in enumerate(self._fb_rows):
            if key == "state":
                val = "%s (%d)" % (d["state_name"], d["state"])
            elif key == "owner":
                val = "%s (%d)" % (d["owner_name"], d["owner"])
            elif key in ("valid_text",):
                val = d["valid_text"]          # valid_text 自带 0x1F 前缀，不再重复拼
            else:
                val = str(d.get(key, "—"))
            item = self.tbl.item(i, 1)
            if item is not None:
                item.setText(val)
        self.lbl_fault.setText("故障位 0x%08X：%s" % (d["fault_bits"], d["fault_text"]))
        self.lbl_fault.setStyleSheet(
            "color:%s;" % (COLOR_WARN if d["fault_bits"] else COLOR_RX))
        self._set_core_label(d["state_name"], d["owner_name"], d["drive_en"], d["fault_text"])

    def _set_core_label(self, state: str, owner: str, drive, fault: str) -> None:
        self.lbl_core.setText("state=%s  owner=%s  drive_en=%s\n故障：%s"
                              % (state, owner, drive, fault))

    def _on_counters(self, n: dict) -> None:
        self.lbl_counters.setText(
            "TX %d 帧 / %d B ｜ RX %d 帧 / %d B ｜ ACK %d ｜ 反馈 %d ｜ 坏帧 %d"
            % (n["tx_frames"], n["tx_bytes"], n["rx_frames"], n["rx_bytes"],
               n["acks"], n["feedbacks"], self.client.parser.bad_frames))

    def _on_poll(self) -> None:
        self.client.poll()
        age = self.client.fb_age_ms()
        if age is None:
            self.lbl_age.setText("反馈年龄：—（还没收到帧）")
        else:
            color = COLOR_RX if age < 100 else (COLOR_WARN if age < 500 else COLOR_ERR)
            self.lbl_age.setText(
                '<span style="color:%s">反馈年龄：%.0f ms%s</span>'
                % (color, age, "（已超时）" if age > self.client.fb_timeout_ms else ""))

    # ------------------------------------------------------------------ #
    # 参数记忆：下次打开还是上次的端口/波特率/令牌，省得每次重选
    # ------------------------------------------------------------------ #
    def _restore_settings(self) -> None:
        st = QSettings("BMV1", "SerialAssistant")
        self.cmb_port.setEditText(st.value("port/sel", "COM3", str))
        self.cmb_baud.setCurrentText(st.value("port/baud", "115200", str))
        for box, key, default in ((self.cmb_bytesize, "port/data", "8"),
                                  (self.cmb_stop, "port/stop", "1"),
                                  (self.cmb_parity, "port/parity", "无 (N)"),
                                  (self.cmb_flow, "port/flow", "无")):
            box.setCurrentText(st.value(key, default, str))
        self.ed_session.setText(st.value("link/session", "", str))
        geom = st.value("ui/geometry")
        if geom is not None:
            self.restoreGeometry(geom)

    def _save_settings(self) -> None:
        st = QSettings("BMV1", "SerialAssistant")
        st.setValue("port/sel", self.cmb_port.currentText().strip())
        st.setValue("port/baud", self.cmb_baud.currentText().strip())
        st.setValue("port/data", self.cmb_bytesize.currentText().strip())
        st.setValue("port/stop", self.cmb_stop.currentText().strip())
        st.setValue("port/parity", self.cmb_parity.currentText().strip())
        st.setValue("port/flow", self.cmb_flow.currentText().strip())
        st.setValue("link/session", self.ed_session.text().strip())
        st.setValue("ui/geometry", self.saveGeometry())

    # ------------------------------------------------------------------ #
    def closeEvent(self, ev) -> None:
        self.timer.stop()
        self._close_port()
        self._save_settings()
        super().closeEvent(ev)


def main() -> int:
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setApplicationName(APP_TITLE)

    # 协议自测：CRC 与 BM.9 例帧必须逐字节一致，否则不让人以为是协议写错了
    try:
        P.self_test()
    except AssertionError as exc:
        QMessageBox.critical(None, "协议自测失败", "内置自测未通过，程序不启动：\n%s" % exc)
        return 2

    win = MainWindow()
    win.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
