"""Compact health strip shared by the daily and sport acquisition views."""
from __future__ import annotations

import time
from pathlib import Path

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QHBoxLayout, QMessageBox, QPushButton, QWidget

from acquisition_health import AcquisitionHealth, Check, HealthLog, MODES, OK, reset_reasons
from protocol import HealthPacket, RawDataPacket, StatusPacket


class HealthBar(QWidget):
    def __init__(self, window):
        super().__init__(window)
        self.window = window
        self.model = AcquisitionHealth()
        self.log: HealthLog | None = None
        self.warning = ""
        self.items = {}
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(5)
        for key in ("设备", "PPG", "热膜", "MIMU", "通信", "Polar"):
            button = QPushButton()
            button.setCursor(Qt.PointingHandCursor)
            button.setMinimumHeight(28)
            button.clicked.connect(lambda _, name=key: self.show_detail(name))
            layout.addWidget(button, 2 if key == "设备" else 1)
            self.items[key] = button
        self.timer = QTimer(self)
        self.timer.setInterval(1000)
        self.timer.timeout.connect(self.tick)
        self.refresh()

    def start(self, path: Path, port: str) -> None:
        self.model = AcquisitionHealth()
        self.log = HealthLog(path, port, self.window._bind_mac)
        self.warning = ""
        self.timer.start()
        self.refresh("连接开始")

    def stop(self) -> None:
        if self.log:
            self.refresh("连接结束")
            self.log = None
        self.timer.stop()
        self.refresh()

    def raw(self, packet: RawDataPacket) -> None:
        if self.timer.isActive():
            self.model.observe_raw(packet)

    def status(self, packet: StatusPacket) -> None:
        if not self.timer.isActive():
            return
        if self.model.observe_status(packet):
            self.window._raw_panel._quality.rebase()
            self.refresh("检测到设备重新启动")
        else:
            self.refresh()

    def info(self, packet: HealthPacket) -> None:
        if self.timer.isActive():
            changed = self.model.info is not None and packet.uid != self.model.info.uid
            self.model.observe_info(packet)
            if changed:
                self.window._raw_panel._quality.rebase()
            self.refresh("主板 UID 变化" if changed else "")

    def parser(self, total: int, invalid: int) -> None:
        self.model.invalid = invalid

    def device_text(self, line: str) -> None:
        if not self.timer.isActive():
            return
        if line.startswith("DEBUG: Power On"):
            self.model.boot_messages += 1
            self.window._raw_panel._quality.rebase()
            self.model.quality.rebase()
            self.model.frames.clear()
            self.model.last_raw = None
        if line.startswith(("DEBUG: Power On", "[MIMU] power settling", "GYRO CALIB:")):
            self.model.init_message = "标定中" if "GYRO" in line else "启动中"
            self.model.init_time = time.monotonic()
        if line.startswith("[PPG]") and ("FAIL" in line or "MISMATCH" in line):
            self.model.boot_message = line
            self.refresh("PPG 启动检查异常")

    def checks(self) -> dict[str, Check]:
        win = self.window
        if self.timer.isActive():
            checks = self.model.checks(win.sport_hr_mode, win._bind_mac)
        else:
            state = Check("off", "模拟" if win._simulating else "未连接")
            checks = dict.fromkeys(list(self.items)[:-1], state)
        if win._raw_panel.polar_sync_enabled:
            pm = win._polar_manager
            polar = OK if pm.is_ready else Check("warn", "未就绪")
            if pm.is_ready and pm.last_hr and pm.last_hr.contact_detected is False:
                polar = Check("warn", "接触不良")
            checks["Polar"] = polar
        return checks

    def detail(self, key: str, check: Check) -> str:
        m = self.model
        s, i = m.status, m.info
        lines = [f"{key} · {check.label}", check.detail]
        if not self.timer.isActive():
            return lines[0]
        if key == "设备":
            if i:
                lines.extend([f"UID  {i.uid}", f"固件 {i.firmware}    复位标志 {reset_reasons(i.reset_flags)}"])
            if s:
                lines.append(f"STATUS v{s.protocol_version}    运行 {s.mcu_time_ms / 1000:.1f} 秒")
                if s.work_mode is not None:
                    mode = MODES[s.work_mode] if s.work_mode < len(MODES) else "未知"
                    lines.append(f"PPG{s.ppg_channel} · {mode}" if s.ppg_channel else "PPG 未启用")
            lines.append(f"本次连接收到启动消息 {m.boot_messages} 条，检测到计时回退 {m.restarts} 次")
        elif key == "PPG" and s and s.ppg_channel:
            lines.append(f"PPG{s.ppg_channel} · IIC{s.ppg_channel}    FIFO {m.rates.get('fifo', '—')} sps")
            lines.append(f"累计空读 {s.ppg_fifo_empty_counter}    成功读取 {s.ppg_fifo_sample_total_counter}")
            if i:
                lines.extend([f"连续空读 {i.ppg_empty_run}    溢出丢样记录 {i.ppg_lost}",
                              f"错误 {i.ppg_errors}    恢复 {i.ppg_recoveries}    上次错误 {i.last_fault} @ 0x{i.last_reg:02X}"])
        elif key == "热膜" and s:
            lines.extend(["高速平均" if s.fast_average else "单次采集" if s.fast_average is not None else "采集方式未知",
                          f"DRDY {m.rates.get('drdy', '—')} 次/秒    组帧 {m.rates.get('produced', '—')} Hz",
                          f"降级或异常 {s.adc_error_counter}    等待或停滞 {i.adc_timeouts if i else '—'}"])
        elif key == "MIMU" and s:
            lines.append(f"初始化状态 {s.mimu_state}    失败 {s.imu_error_counter} 次")
        elif key == "通信":
            lines.extend(["蓝牙接收" if self.window._bind_mac else "有线接收",
                          f"Raw {m.rates.get('raw', '—')} Hz    缺帧 {m.quality.missing_count}    无效帧 {m.invalid}"])
            if self.window._bind_mac:
                lines.append({True: "绑定已确认", False: "绑定未确认", None: "等待绑定"}[m.binding])
            if s and s.ble_reset is not None:
                lines.append("固件保持蓝牙复位" if s.ble_reset else "固件允许蓝牙运行")
        if i and key in ("MIMU", "热膜"):
            lines.append(f"SPI 异常 {i.imu_spi_errors if key == 'MIMU' else i.adc_spi_errors} 次")
        if self.warning:
            lines.append(self.warning)
        return "\n".join(filter(None, lines))

    def show_detail(self, key: str) -> None:
        QMessageBox.information(self, "运行诊断", self.items[key].toolTip())

    def tick(self) -> None:
        self.refresh("定时")

    def refresh(self, event: str = "") -> None:
        checks = self.checks()
        if self.log and (event or self.log.previous != {k: v.label for k, v in checks.items()}):
            try:
                self.log.recording = self.window._raw_panel.is_recording
                self.log.update(self.model, checks, event)
            except OSError as exc:
                self.warning = f"诊断文件写入失败，Raw 接收继续运行。{exc}"
                self.window.show_error(self.warning)
                self.log = None
        th = self.window._theme
        self.items["Polar"].setVisible("Polar" in checks)
        for name, check in checks.items():
            button = self.items[name]
            label = check.label
            if name == "设备" and self.warning:
                check = Check("warn", "诊断写入失败")
                label = check.label
            elif name == "设备" and self.model.info and check == OK:
                label = self.model.info.uid[:8]
            elif name == "通信" and check == OK:
                label = f"{self.model.rates['raw']:g} Hz"
            button.setText(f"●  {name}  {label}")
            button.setToolTip(self.detail(name, check))
            color = {"ok": th.green, "bad": th.red, "warn": th.orange, "off": th.text_dim}[check.level]
            style = (f"QPushButton {{ color:{color}; background:{th.surface}; border:1px solid {th.border};"
                     f"border-radius:5px; font-size:9pt; padding:2px 4px; }}"
                     f"QPushButton:hover {{ border-color:{color}; }}")
            if button.styleSheet() != style:
                button.setStyleSheet(style)

    def confirm_recording(self) -> bool:
        if self.window._simulating:
            return True
        if not self.timer.isActive():
            # 无串口会话时沿用离线数据注入流程，交互使用时提示尚未接入数据。
            if self.window.isVisible() and not self.window._connected:
                self.window.show_error("尚未连接设备，请先连接串口")
                return False
            return True
        issues = [f"{name} · {item.label}  {item.detail}" for name, item in self.checks().items()
                  if name != "Polar" and item.level in ("warn", "bad")]
        if self.warning:
            issues.append(self.warning)
        if not issues:
            return True
        box = QMessageBox(QMessageBox.Warning, "录制前检查", "\n".join(issues), parent=self)
        proceed = box.addButton("仍然录制", QMessageBox.AcceptRole)
        cancel = box.addButton("返回检查", QMessageBox.RejectRole)
        box.setDefaultButton(cancel)
        box.exec_()
        return box.clickedButton() == proceed and self.timer.isActive()
