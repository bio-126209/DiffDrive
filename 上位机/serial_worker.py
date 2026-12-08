# -*- coding: utf-8 -*-
"""
串口收发线程（pyserial + QThread）

- 接收在独立线程里阻塞读，主线程只处理信号，界面不会卡。
- 发送从界面线程直接调用 send()，内部加锁；写超时 0.5 s，不会长期堵塞。
- 打开后强制把 DTR/RTS 拉低：不少 USB-串口桥（CH340/CP210x）在 DTR 跳变时
  会让 MCU 复位，保持低电平可以避免"一连上就重启"。
"""

from __future__ import annotations

import re
import threading
import time
from typing import Dict, List, Optional, Tuple

import serial
from serial.tools import list_ports
from PyQt5.QtCore import QThread, pyqtSignal

PARITY_MAP: Dict[str, str] = {
    "无 (N)": serial.PARITY_NONE,
    "偶 (E)": serial.PARITY_EVEN,
    "奇 (O)": serial.PARITY_ODD,
    "标记 (M)": serial.PARITY_MARK,
    "空格 (S)": serial.PARITY_SPACE,
}

STOP_MAP: Dict[str, float] = {
    "1": serial.STOPBITS_ONE,
    "1.5": serial.STOPBITS_ONE_POINT_FIVE,
    "2": serial.STOPBITS_TWO,
}

BYTESIZE_MAP: Dict[str, int] = {
    "5": serial.FIVEBITS,
    "6": serial.SIXBITS,
    "7": serial.SEVENBITS,
    "8": serial.EIGHTBITS,
}

FLOW_MAP: Dict[str, Tuple[bool, bool, bool]] = {   # (xonxoff, rtscts, dsrdtr)
    "无": (False, False, False),
    "RTS/CTS": (False, True, False),
    "XON/XOFF": (True, False, False),
    "DSR/DTR": (False, False, True),
}


def _port_key(dev: str) -> int:
    """COM3 排在 COM11 前面，别按字符串排。"""
    m = re.search(r"(\d+)$", dev)
    return int(m.group(1)) if m else 0


def list_serial_ports() -> List[str]:
    """列出当前可见的串口，格式 'COM3 (USB-SERIAL CH340)'。"""
    out = []
    for p in sorted(list_ports.comports(), key=lambda x: _port_key(x.device)):
        desc = (p.description or "").strip()
        # 不少驱动（蓝牙串口就是）把端口号也写进描述，去掉重复的 "(COM3)"
        desc = re.sub(r"\s*\(\s*%s\s*\)\s*$" % re.escape(p.device), "", desc, flags=re.I).strip()
        if desc and desc.lower() != p.device.lower():
            out.append("%s (%s)" % (p.device, desc))
        else:
            out.append(p.device)
    return out


def port_device(text: str) -> str:
    """把 'COM3 (CH340)' 还原成 'COM3'；已经是 COM3 就原样返回。"""
    m = re.match(r"^(COM\d+)", (text or "").strip(), re.I)
    if m:
        return m.group(1).upper()
    return (text or "").split("(")[0].split()[0].strip() if (text or "").strip() else ""


class SerialWorker(QThread):
    """常驻收发线程。open/close 由界面按钮控制。"""

    dataReceived = pyqtSignal(bytes)
    opened = pyqtSignal(str)          # 打开成功，参数是描述文本
    closed = pyqtSignal()
    errorOccurred = pyqtSignal(str)

    def __init__(self, cfg: dict, parent=None) -> None:
        super().__init__(parent)
        self._cfg = dict(cfg)
        self._stop = False
        self._lock = threading.Lock()
        self._ser: Optional[serial.Serial] = None
        self._open_error = ""

    # ------------------------------------------------------------------ #
    def run(self) -> None:
        cfg = self._cfg
        try:
            self._ser = serial.Serial(
                port=cfg["port"],
                baudrate=int(cfg["baud"]),
                bytesize=BYTESIZE_MAP[cfg["bytesize"]],
                parity=PARITY_MAP[cfg["parity"]],
                stopbits=STOP_MAP[cfg["stopbits"]],
                timeout=0.05,
                write_timeout=0.5,
                xonxoff=FLOW_MAP[cfg["flow"]][0],
                rtscts=FLOW_MAP[cfg["flow"]][1],
                dsrdtr=FLOW_MAP[cfg["flow"]][2],
            )
            try:
                self._ser.dtr = False
                self._ser.rts = False
            except Exception:
                pass
            self._ser.reset_input_buffer()
        except Exception as exc:                     # 打开失败
            self._open_error = str(exc)
            self.errorOccurred.emit("打开 %s 失败：%s" % (cfg["port"], exc))
            self._ser = None
            self.closed.emit()
            return

        self.opened.emit("%s %d %s%s%s" % (
            cfg["port"], int(cfg["baud"]), cfg["bytesize"],
            cfg["parity"][0], cfg["stopbits"]))

        while not self._stop:
            try:
                n = self._ser.in_waiting
            except Exception:
                n = 0
            try:
                data = self._ser.read(n if n > 0 else 1)
            except Exception as exc:
                if not self._stop:
                    self.errorOccurred.emit("读取中断：%s" % exc)
                break
            if data:
                self.dataReceived.emit(bytes(data))

        with self._lock:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
        self.closed.emit()

    # ------------------------------------------------------------------ #
    def send(self, data: bytes) -> Tuple[bool, str]:
        """线程安全发送。返回 (成功, 原因)。"""
        with self._lock:
            if self._ser is None or not self._ser.is_open:
                return False, "串口未打开"
            try:
                self._ser.write(data)
                self._ser.flush()
                return True, ""
            except Exception as exc:
                return False, "写入失败：%s" % exc

    def stop(self, wait_ms: int = 800) -> None:
        self._stop = True
        self.wait(wait_ms)

    @property
    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open
