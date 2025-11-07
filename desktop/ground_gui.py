#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Ground Station GUI (PySide6) — live-updating, fixed formats, safe POLL.
- Ground->USV: '=Qfffffff' (36 bytes)
- Telemetry:   '=Qffffffff' (40 bytes)
- POLL: unsigned (=BB) or b'\\xFF\\xBB'
"""
import sys
import math
import time
import struct
import socket
from pathlib import Path

from PySide6.QtCore import Qt, QThread, Signal
from PySide6.QtWidgets import (
    QApplication, QWidget, QMainWindow, QLabel, QLineEdit, QDoubleSpinBox,
    QSpinBox, QCheckBox, QPushButton, QTextEdit, QGridLayout, QGroupBox,
    QHBoxLayout, QVBoxLayout, QFileDialog, QMessageBox
)

def import_packets(path_hint: str = None):
    import importlib.util
    candidates = []
    if path_hint:
        candidates.append(Path(path_hint))
    candidates += [Path("packets.py"), Path(__file__).parent / "packets.py"]
    for p in candidates:
        if p.exists():
            spec = importlib.util.spec_from_file_location("packets", str(p))
            mod = importlib.util.module_from_spec(spec)
            sys.modules["packets"] = mod
            spec.loader.exec_module(mod)
            return mod
    import packets as mod
    return mod

def flags_to_list(v: int, n: int = 3):
    return [ (v >> i) & 1 for i in range(n) ]

def unpack_telemetry(packet: bytes):
    if len(packet) != 40:
        raise ValueError(f"Wrong telemetry packet length: {len(packet)}")
    data = struct.unpack_from('=Qffffffff', packet)  # Q + 8 floats
    flags_raw = data[0]
    flags = flags_to_list(flags_raw, 3)
    return {
        "flags": flags,
        "id": int(data[1]),
        "self_x": float(data[2]),
        "self_y": float(data[3]),
        "yaw": float(data[4]),
        "target_x": float(data[5]),
        "target_y": float(data[6]),
        "next_point_x": float(data[7]),
        "next_point_y": float(data[8]),
    }

def build_ground_packet(packets, cfg):
    enable = int(cfg["enable"]); swarm = int(cfg["swarm"]); move_to_target = int(cfg["move_to_target"])
    data_flags = (enable << 0) | (swarm << 1) | (move_to_target << 2)
    values = [
        int(data_flags),
        float(cfg["usv_id"]),
        float(cfg["self_x"]),
        float(cfg["self_y"]),
        float(cfg["forward_thrust"]),
        float(cfg["yaw_thrust"]),
        float(cfg["target_x"]),
        float(cfg["target_y"]),
    ]
    return packets.pack_ground_to_usv(values, None)

class UdpWorker(QThread):
    log = Signal(str)
    telemetry = Signal(dict)
    started_ok = Signal()
    stopped = Signal()

    def _drain_telemetry(self, sock):
        try:
            sock.settimeout(0.0)
            drained = 0
            while drained < 16:
                try:
                    data, _ = sock.recvfrom(1024)
                except (BlockingIOError, InterruptedError, TimeoutError, OSError):
                    break
                if len(data) == 40:
                    try:
                        tel = unpack_telemetry(data)
                        self.telemetry.emit(tel)
                    except Exception as e:
                        self.log.emit(f"Telemetry parse error: {e}")
                drained += 1
        finally:
            sock.settimeout(0.2)

    def __init__(self, cfg: dict, packets_module):
        super().__init__()
        self.cfg = cfg.copy()
        self.packets = packets_module
        self._stop = False

    def stop(self):
        self._stop = True

    def run(self):
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.settimeout(0.2)
        except Exception as e:
            self.log.emit(f"Socket error: {e}")
            self.stopped.emit()
            return

        t0 = time.time()
        next_tx = 0.0
        next_poll = 0.0
        self.started_ok.emit()
        self.log.emit("Started. (Параметры можно менять на лету)")

        try:
            while not self._stop:
                cfg = self.cfg.copy()
                ip = cfg.get("ip", "127.0.0.1")
                port = int(cfg.get("port", 9000))
                dest = (ip, port)
                cmd_rate = float(cfg.get("cmd_rate", 10.0))
                poll = bool(cfg.get("poll", False))
                poll_rate = float(cfg.get("poll_rate", 2.0))
                demo_wave = bool(cfg.get("demo_wave", False))

                t = time.time() - t0
                fwd = float(cfg.get("forward_thrust", 0.0))
                yaw = float(cfg.get("yaw_thrust", 0.0))
                if demo_wave:
                    fwd = fwd + 0.2 * math.sin(2*math.pi*0.2*t)
                    yaw = yaw + 0.2 * math.cos(2*math.pi*0.1*t)

                if t >= next_tx:
                    try:
                        cfg_send = cfg.copy()
                        cfg_send["forward_thrust"] = fwd
                        cfg_send["yaw_thrust"] = yaw
                        pkt = build_ground_packet(self.packets, cfg_send)
                        if len(pkt) != 36:
                            raise RuntimeError(f"Ground packet length {len(pkt)} != 36")
                        sock.sendto(pkt, dest)
                    except Exception as e:
                        self.log.emit(f"Build/Send error: {e}")
                    next_tx = t + 1.0 / max(1e-3, cmd_rate)

                if poll and t >= next_poll:
                    try:
                        poll_sig = (struct.pack('=BB', *(int(x) & 0xFF for x in self.packets.POLL_PACKET))
                                    if hasattr(self.packets, "POLL_PACKET") else b'\\xFF\\xBB')
                        sock.sendto(poll_sig, dest)
                        try:
                            data, _ = sock.recvfrom(1024)
                            if len(data) == 40:
                                tel = unpack_telemetry(data)
                                self.telemetry.emit(tel)
                        except socket.timeout:
                            pass
                    except Exception as e:
                        self.log.emit(f"POLL/Recv error: {e}")
                    next_poll = t + 1.0 / max(1e-3, poll_rate)

                # always try to drain in each loop to keep UI fresh
                self._drain_telemetry(sock)
                self.msleep(10)  # ~100 Hz UI/IO loop
        finally:
            sock.close()
            self.stopped.emit()
            self.log.emit("Stopped.")

class MainWindow(QMainWindow):
    def __init__(self, packets_path: str | None = None):
        super().__init__()
        self.setWindowTitle("Ground Station GUI (PySide6)")
        self.resize(900, 600)

        self.packets_path = packets_path
        try:
            self.packets = import_packets(packets_path)
        except Exception as e:
            QMessageBox.critical(self, "packets.py error", f"Не удалось импортировать packets.py:\\n{e}")
            raise

        self.worker: UdpWorker | None = None

        # Controls
        self.ip = QLineEdit("127.0.0.1")
        self.port = QSpinBox(); self.port.setRange(1, 65535); self.port.setValue(9000)

        self.usv_id = QSpinBox(); self.usv_id.setRange(0, 1_000_000); self.usv_id.setValue(1)
        self.self_x = QDoubleSpinBox(); self.self_x.setRange(-1e6, 1e6); self.self_x.setDecimals(3)
        self.self_y = QDoubleSpinBox(); self.self_y.setRange(-1e6, 1e6); self.self_y.setDecimals(3)
        self.forward_thrust = QDoubleSpinBox(); self.forward_thrust.setRange(-1000, 1000); self.forward_thrust.setDecimals(3); self.forward_thrust.setValue(0.5)
        self.yaw_thrust = QDoubleSpinBox(); self.yaw_thrust.setRange(-1000, 1000); self.yaw_thrust.setDecimals(3); self.yaw_thrust.setValue(0.1)
        self.target_x = QDoubleSpinBox(); self.target_x.setRange(-1e6, 1e6); self.target_x.setDecimals(3); self.target_x.setValue(50)
        self.target_y = QDoubleSpinBox(); self.target_y.setRange(-1e6, 1e6); self.target_y.setDecimals(3); self.target_y.setValue(20)

        self.enable = QCheckBox("Enable"); self.enable.setChecked(True)
        self.swarm = QCheckBox("Swarm")
        self.move_to_target = QCheckBox("Move to target"); self.move_to_target.setChecked(True)

        self.cmd_rate = QDoubleSpinBox(); self.cmd_rate.setRange(0.1, 200); self.cmd_rate.setValue(10.0)
        self.poll = QCheckBox("Poll telemetry"); self.poll.setChecked(True)
        self.poll_rate = QDoubleSpinBox(); self.poll_rate.setRange(0.1, 50); self.poll_rate.setValue(2.0)
        self.demo_wave = QCheckBox("Demo wave")

        self.btn_packets = QPushButton("Выбрать packets.py…")
        self.btn_start = QPushButton("Старт")
        self.btn_stop = QPushButton("Стоп"); self.btn_stop.setEnabled(False)

        self.log = QTextEdit(); self.log.setReadOnly(True)

        # Telemetry panel
        self.tel_id = QLabel("-")
        self.tel_pos = QLabel("-")
        self.tel_yaw = QLabel("-")
        self.tel_target = QLabel("-")
        self.tel_flags = QLabel("-")

        tel_box = QGroupBox("Telemetry")
        tel_layout = QGridLayout()
        tel_layout.addWidget(QLabel("ID:"), 0, 0); tel_layout.addWidget(self.tel_id, 0, 1)
        tel_layout.addWidget(QLabel("Pos (x,y):"), 1, 0); tel_layout.addWidget(self.tel_pos, 1, 1)
        tel_layout.addWidget(QLabel("Yaw (deg):"), 2, 0); tel_layout.addWidget(self.tel_yaw, 2, 1)
        tel_layout.addWidget(QLabel("Target (x,y):"), 3, 0); tel_layout.addWidget(self.tel_target, 3, 1)
        tel_layout.addWidget(QLabel("Flags [E,S,M]:"), 4, 0); tel_layout.addWidget(self.tel_flags, 4, 1)
        tel_box.setLayout(tel_layout)

        # Layout
        grid = QGridLayout()
        r = 0
        grid.addWidget(QLabel("IP:"), r,0); grid.addWidget(self.ip, r,1)
        grid.addWidget(QLabel("Port:"), r,2); grid.addWidget(self.port, r,3)
        r += 1
        grid.addWidget(QLabel("USV ID:"), r,0); grid.addWidget(self.usv_id, r,1)
        grid.addWidget(QLabel("Self X:"), r,2); grid.addWidget(self.self_x, r,3)
        r += 1
        grid.addWidget(QLabel("Self Y:"), r,0); grid.addWidget(self.self_y, r,1)
        grid.addWidget(QLabel("Fwd thrust:"), r,2); grid.addWidget(self.forward_thrust, r,3)
        r += 1
        grid.addWidget(QLabel("Yaw thrust:"), r,0); grid.addWidget(self.yaw_thrust, r,1)
        grid.addWidget(QLabel("Target X:"), r,2); grid.addWidget(self.target_x, r,3)
        r += 1
        grid.addWidget(QLabel("Target Y:"), r,0); grid.addWidget(self.target_y, r,1)
        grid.addWidget(self.enable, r,2); grid.addWidget(self.swarm, r,3)
        r += 1
        grid.addWidget(self.move_to_target, r,0)
        grid.addWidget(QLabel("Cmd rate, Hz:"), r,2); grid.addWidget(self.cmd_rate, r,3)
        r += 1
        grid.addWidget(self.poll, r,0)
        grid.addWidget(QLabel("Poll rate, Hz:"), r,2); grid.addWidget(self.poll_rate, r,3)
        r += 1
        grid.addWidget(self.demo_wave, r,0)
        grid.addWidget(self.btn_packets, r,2)
        r += 1
        grid.addWidget(self.btn_start, r,2); grid.addWidget(self.btn_stop, r,3)

        left_box = QGroupBox("Параметры")
        left_box.setLayout(grid)

        central = QWidget()
        h = QHBoxLayout(central)
        h.addWidget(left_box, 2)
        vright = QVBoxLayout()
        vright.addWidget(tel_box)
        vright.addWidget(QLabel("Лог:"))
        vright.addWidget(self.log, 1)
        h.addLayout(vright, 3)
        self.setCentralWidget(central)

        # Signals
        self.btn_packets.clicked.connect(self.choose_packets)
        self.btn_start.clicked.connect(self.start_worker)
        self.btn_stop.clicked.connect(self.stop_worker)

        # live updates
        for w, sig in [
            (self.ip, self.ip.textChanged),
            (self.port, self.port.valueChanged),
            (self.usv_id, self.usv_id.valueChanged),
            (self.self_x, self.self_x.valueChanged),
            (self.self_y, self.self_y.valueChanged),
            (self.forward_thrust, self.forward_thrust.valueChanged),
            (self.yaw_thrust, self.yaw_thrust.valueChanged),
            (self.target_x, self.target_x.valueChanged),
            (self.target_y, self.target_y.valueChanged),
            (self.enable, self.enable.toggled),
            (self.swarm, self.swarm.toggled),
            (self.move_to_target, self.move_to_target.toggled),
            (self.cmd_rate, self.cmd_rate.valueChanged),
            (self.poll, self.poll.toggled),
            (self.poll_rate, self.poll_rate.valueChanged),
            (self.demo_wave, self.demo_wave.toggled),
        ]:
            sig.connect(self.on_any_change)

    def choose_packets(self):
        fn, _ = QFileDialog.getOpenFileName(self, "Выберите packets.py", "", "Python (*.py)")
        if fn:
            try:
                self.packets = import_packets(fn)
                self.packets_path = fn
                self.log.append(f"Загружен packets.py: {fn}")
                if self.worker and self.worker.isRunning():
                    self.worker.packets = self.packets
                    self.log.append("Применён новый packets.py без перезапуска.")
            except Exception as e:
                QMessageBox.critical(self, "Ошибка", f"Не удалось загрузить packets.py:\\n{e}")

    def on_any_change(self, *args, **kwargs):
        if self.worker and self.worker.isRunning():
            self.push_cfg_to_worker()

    def push_cfg_to_worker(self):
        if not (self.worker and self.worker.isRunning()):
            return
        self.worker.cfg = self.collect_cfg()

    def collect_cfg(self) -> dict:
        return dict(
            ip=self.ip.text().strip(),
            port=int(self.port.value()),
            usv_id=int(self.usv_id.value()),
            self_x=float(self.self_x.value()),
            self_y=float(self.self_y.value()),
            forward_thrust=float(self.forward_thrust.value()),
            yaw_thrust=float(self.yaw_thrust.value()),
            target_x=float(self.target_x.value()),
            target_y=float(self.target_y.value()),
            enable=self.enable.isChecked(),
            swarm=self.swarm.isChecked(),
            move_to_target=self.move_to_target.isChecked(),
            cmd_rate=float(self.cmd_rate.value()),
            poll=self.poll.isChecked(),
            poll_rate=float(self.poll_rate.value()),
            demo_wave=self.demo_wave.isChecked(),
        )

    def start_worker(self):
        if self.worker and self.worker.isRunning():
            return
        cfg = self.collect_cfg()
        try:
            test_pkt = build_ground_packet(self.packets, cfg)
            if len(test_pkt) != 36:
                raise RuntimeError("Неверный размер ground-пакета (ожидалось 36 байт).")
        except Exception as e:
            QMessageBox.critical(self, "Ошибка параметров", str(e))
            return
        self.worker = UdpWorker(cfg, self.packets)
        self.worker.log.connect(self.log.append)
        self.worker.telemetry.connect(self.update_telemetry)
        self.worker.started_ok.connect(self.on_started)
        self.worker.stopped.connect(self.on_stopped)
        self.worker.start()
        self.push_cfg_to_worker()
        self.log.append("Live-обновление параметров включено: меняйте значения без перезапуска.")

    def stop_worker(self):
        if self.worker and self.worker.isRunning():
            self.worker.stop()
            self.worker.wait(1500)

    def on_started(self):
        self.btn_start.setEnabled(False)
        self.btn_stop.setEnabled(True)

    def on_stopped(self):
        self.btn_start.setEnabled(True)
        self.btn_stop.setEnabled(False)

    def update_telemetry(self, tel: dict):
        self.tel_id.setText(str(tel.get("id", "-")))
        self.tel_pos.setText(f"{tel.get('self_x', 0):.2f}, {tel.get('self_y', 0):.2f}")
        self.tel_yaw.setText(f"{tel.get('yaw', 0):.1f}")
        self.tel_target.setText(f"{tel.get('target_x', 0):.2f}, {tel.get('target_y', 0):.2f}")
        self.tel_flags.setText(str(tel.get("flags", "-")))

    def closeEvent(self, ev):
        self.stop_worker()
        super().closeEvent(ev)

def main():
    import argparse
    ap = argparse.ArgumentParser(description="Ground Station GUI (PySide6)")
    ap.add_argument("--packets-path", default=None, help="Path to packets.py")
    args = ap.parse_args()

    app = QApplication(sys.argv)
    win = MainWindow(args.packets_path)
    win.show()
    sys.exit(app.exec())

if __name__ == "__main__":
    main()
