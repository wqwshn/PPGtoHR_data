"""Nonblocking configure/build/verify/flash workflow using QProcess."""
from __future__ import annotations

import hashlib
import json
import sys
from datetime import datetime

from PyQt5.QtCore import QProcess, QProcessEnvironment, pyqtSignal, Qt, QUrl
from PyQt5.QtGui import QDesktopServices
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QFormLayout,
                            QLabel, QComboBox, QPushButton, QPlainTextEdit,
                            QMessageBox, QGroupBox, QScrollArea, QCheckBox, QToolButton,
                            QListView)

from firmware_build import (ROOT, BUILD, FirmwareSettings, tool_environment,
                            find_tools, flash_args, OPENOCD_CONFIG)
from dashboard import ui_font, COMBO_POPUP_QSS
from board_check_panel import BoardCheckPanel
from debug_logging import LogTools, append_log_text
from theme import ThemePalette, firmware_panel_qss, get_theme


class FirmwarePanel(QWidget):
    busy_changed = pyqtSignal(bool)
    acquisition_flashed = pyqtSignal(bool)

    def __init__(self, prepare_hardware, parent=None):
        super().__init__(parent)
        self.setFont(ui_font())
        self.prepare_hardware = prepare_hardware
        self.busy = False
        self._queue = []
        self._flash = False
        self._log_file = None
        self._log_path = None
        self._phase = ""
        self._theme: ThemePalette = get_theme("dark")
        self.setObjectName("firmwarePage")
        root = QVBoxLayout(self)
        root.setContentsMargins(22, 18, 22, 16)
        root.setSpacing(12)
        header = QHBoxLayout()
        heading = QVBoxLayout()
        self._title_label = QLabel("固件配置与烧录")
        heading.addWidget(self._title_label)
        self._intro_label = QLabel("选择用途，检查参数，再编译或烧录。STM32L452CEU6 · ST-Link")
        self._intro_label.setWordWrap(True)
        heading.addWidget(self._intro_label)
        header.addLayout(heading, 1)
        self.manual_button = QPushButton("使用手册")
        self.manual_button.clicked.connect(lambda: QDesktopServices.openUrl(
            QUrl.fromLocalFile(str(ROOT / "docs" / "固件烧录与版本使用手册.md"))))
        header.addWidget(self.manual_button)
        root.addLayout(header)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setStyleSheet("QScrollArea { background: transparent; }")
        content = QWidget()
        content.setObjectName("firmwareContent")
        content.setStyleSheet("QWidget#firmwareContent { background: transparent; }")
        body = QVBoxLayout(content)
        body.setContentsMargins(0, 0, 8, 0)
        body.setSpacing(12)
        scroll.setWidget(content)
        root.addWidget(scroll, 1)
        self.form_box = QGroupBox("01  选择固件用途与采集参数")
        form = QFormLayout(self.form_box)
        self._form = form
        form.setSpacing(12)
        form.setFieldGrowthPolicy(QFormLayout.AllNonFixedFieldsGrow)
        form.setRowWrapPolicy(QFormLayout.WrapLongRows)
        self.purpose = self._combo([("日常采集 · 稳定运行", 0), ("新板验收 · 通信检查与首次配置", 1),
                                    ("运动心率专项 · 仅绿光（蓝牙无线）", 2),
                                    ("运动心率专项 · 仅绿光（仅有线 · 蓝牙常复位）", 3)])
        self.channel = self._combo([("不使用 PPG · 双 IIC 关闭 / PPG 填 0", 0),
                                   ("PPG 1 · IIC1", 1), ("PPG 2 · IIC2", 2)])
        self.ble = self._combo([("保留模块现有配置（推荐）", 0),
                               ("首次配置 · 每次上电恢复出厂并写项目参数", 1),
                               ("不使用蓝牙 · 仅有线采集（保持模块复位）", 2)])
        self.mode = self._combo([("绿光 + 红光 + 红外 · 三路采集", 0),
                                ("红光 + 红外 · 血氧光模式", 1),
                                ("仅绿光 · 高质量运动心率（800 sps/4×, 18-bit）", 2)])
        self.hotfilm = self._combo([("原采集方式 · 每路 Ut 单次转换（默认）", 0),
                                   ("高速 10 点平均 · Ut 4000 SPS → 100 Hz", 1)])
        self.hotfilm.setToolTip("STM32对每路Ut的10个新ADC结果平均；不足时按实际点数平均，零点保持最近有效值并报警。\n"
                                "Uc各约10Hz单点；PPG/MIMU及35字节Raw帧保留。烧录后生效，降噪效果需实测。")
        form.addRow("固件用途", self.purpose)
        form.addRow("PPG / IIC 通道", self.channel)
        form.addRow("采集光模式", self.mode)
        form.addRow("蓝牙模式", self.ble)
        form.addRow("热膜采集方式", self.hotfilm)
        self.output_note = QLabel()
        self.output_note.setWordWrap(True)
        self.output_note.setStyleSheet("color: #98B5CB;")
        form.addRow("输出方式", self.output_note)
        body.addWidget(self.form_box)
        self.note = QLabel()
        self.note.setWordWrap(True)
        self.note.setStyleSheet("color: #A9BED0; padding: 3px 4px;")
        body.addWidget(self.note)
        self.advanced_toggle = QToolButton()
        self.advanced_toggle.setText("高级设置与实验")
        self.advanced_toggle.setCheckable(True)
        self.advanced_toggle.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
        self.advanced_toggle.setArrowType(Qt.RightArrow)
        body.addWidget(self.advanced_toggle)
        self.advanced_box = QGroupBox("高级参数 · 对照实验")
        advanced = QFormLayout(self.advanced_box)
        self._advanced_form = advanced
        advanced.setSpacing(10)
        advanced.setFieldGrowthPolicy(QFormLayout.AllNonFixedFieldsGrow)
        advanced.setRowWrapPolicy(QFormLayout.WrapLongRows)
        self.rf = self._combo([
            ("日常运行 · 保留模块配置", 0),
            ("不使用蓝牙 · 仅有线采集（保持模块复位）", 1),
            ("射频复位三轮 · 连接 / 复位对照", 2),
            ("功率七段 · 写入并尝试读回", 3),
            ("功率自检 · 只读，不设置功率", 4),
            ("功率七段 · 只写，不读回", 5),
            ("固定 -10 dBm · 启动复位后写入", 6),
            ("批量5帧 / 50 ms · 启动写 +2.5 dBm", 7),
            ("单帧100 Hz · 启动复位并写 +2.5 dBm", 8)])
        self.mimu = self._combo([("稳健启动 · 延时重试与后台恢复（推荐）", 1),
                                 ("常规启动 · 单次检测（对照）", 0)])
        self.mimu.setToolTip("检测前等待1秒，最多5次；失败后每2秒重试，后台恢复使用历史零偏。")
        self.speed = self._combo([(f"{x} kHz", x) for x in (100, 400, 1000, 1800)])
        self.debug = QCheckBox("启用详细诊断（寄存器读回与故障探测）")
        self.debug.setToolTip("只增加诊断详情；日常版本仍核验身份、配置并记录重要错误。")
        advanced.addRow("MIMU 启动方案", self.mimu)
        advanced.addRow("蓝牙策略 / 实验", self.rf)
        advanced.addRow("诊断日志", self.debug)
        advanced.addRow("ST-Link SWD 速度", self.speed)
        self.dual_button = QPushButton("打开双路采集窗口 · 有线参考 / 无线链路")
        self.dual_button.clicked.connect(self._open_dual_capture)
        advanced.addRow(self.dual_button)
        body.addWidget(self.advanced_box)
        self.advanced_toggle.toggled.connect(self._toggle_advanced)
        self.summary = QLabel()
        self.summary.setWordWrap(True)
        self.summary.setStyleSheet("color: #BCE6ED; padding: 12px; background: #152C3A; "
                                  "border-left: 3px solid #50B1C5; border-radius: 6px;")
        body.addWidget(self.summary)
        self.artifact_note = QLabel()
        self.artifact_note.setWordWrap(True)
        self.artifact_note.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.artifact_note.setStyleSheet("color: #8FA9BD; padding-left: 4px;")
        body.addWidget(self.artifact_note)
        row = QHBoxLayout()
        self.save_button = QPushButton("保存选择")
        self.probe_button = QPushButton("检查 ST-Link")
        self.build_button = QPushButton("仅编译")
        self.flash_button = QPushButton("编译并烧录")
        self.flash_button.setStyleSheet("QPushButton { background: #237F9B; border: 1px solid #5BBAD2; "
                                       "font-weight: 600; } QPushButton:hover { background: #2C96B4; }")
        for button in (self.save_button, self.probe_button, self.build_button, self.flash_button):
            button.setMinimumHeight(38)
            row.addWidget(button)
        body.addLayout(row)
        self.status = QLabel("就绪 · 选择参数后可编译；保存选择不会更改板上程序")
        self.status.setWordWrap(True)
        self.status.setStyleSheet("color: #9CB6C9; padding: 3px;")
        body.addWidget(self.status)
        self.check_panel = BoardCheckPanel(self.prepare_hardware, self,
            metadata_provider=lambda: {"settings": self.settings().__dict__,
                                      "build_log": str(self._log_path) if self._log_path else None})
        body.addWidget(self.check_panel)
        log_box = QGroupBox("02  编译与烧录日志")
        log_layout = QVBoxLayout(log_box)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(4000)
        self.log.setMinimumHeight(140)
        self.log.setMaximumHeight(220)
        self.log.setStyleSheet("background: #0B1520; border: none; padding: 8px; color: #B6CBDC;")
        log_layout.addWidget(self.log)
        self.log_tools = LogTools(self.log, self)
        log_layout.addWidget(self.log_tools)
        body.addWidget(log_box)
        body.addStretch()
        try:
            settings = FirmwareSettings.load()
        except (ValueError, TypeError, OSError) as exc:
            settings = FirmwareSettings()
            self.status.setText(f"配置文件无效，已显示默认值（原文件未覆盖）：{exc}")
        purpose_value = (
            1 if settings.board_check else
            3 if settings.sport_hr == 2 else
            2 if settings.sport_hr == 1 else
            0
        )
        selections = ((self.channel, settings.channel), (self.ble, settings.ble_init),
                      (self.mode, settings.work_mode), (self.speed, settings.swd_speed),
                      (self.rf, settings.ble_rf_disabled), (self.purpose, purpose_value),
                      (self.mimu, settings.mimu_recovery), (self.hotfilm, settings.hotfilm_average))
        for combo, value in selections:
            combo.setCurrentIndex(combo.findData(value))
        if not settings.board_check and settings.ble_rf_disabled == 1:
            self.ble.setCurrentIndex(self.ble.findData(2))
        self.debug.setChecked(bool(settings.acquisition_debug))
        self.advanced_toggle.setChecked(bool(settings.ble_rf_disabled or settings.acquisition_debug or
                                              not settings.mimu_recovery or settings.swd_speed != 1000))
        self._toggle_advanced(self.advanced_toggle.isChecked())
        for combo, _ in selections:
            if combo not in (self.ble, self.rf, self.purpose):
                combo.currentIndexChanged.connect(self._update_summary)
        self.ble.currentIndexChanged.connect(self._on_ble_changed)
        self.rf.currentIndexChanged.connect(self._on_rf_changed)
        self.purpose.currentIndexChanged.connect(self._on_purpose_changed)
        self.debug.toggled.connect(self._update_summary)
        self._on_purpose_changed()
        self.save_button.clicked.connect(self._save)
        self.build_button.clicked.connect(lambda: self.start_build(False))
        self.flash_button.clicked.connect(lambda: self.start_build(True))
        self.probe_button.clicked.connect(self.probe)
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.MergedChannels)
        self.process.readyReadStandardOutput.connect(self._read_output)
        self.process.finished.connect(self._finished)
        self.process.errorOccurred.connect(self._error)
        self.set_theme("dark")

    def set_theme(self, theme_name: str) -> None:
        self._theme = get_theme(theme_name)
        th = self._theme
        self.setStyleSheet(firmware_panel_qss(th))
        self._title_label.setStyleSheet(f"font-size: 18pt; font-weight: 600; color: {th.text_strong};")
        self._intro_label.setStyleSheet(f"color: {th.text_dim};")
        self.output_note.setStyleSheet(f"color: {th.text_dim};")
        self.note.setStyleSheet(f"color: {th.text_dim}; padding: 3px 4px;")
        self.summary.setStyleSheet(
            f"color: {th.fw_summary_text}; padding: 12px; background: {th.fw_summary_bg}; "
            f"border-left: 3px solid {th.fw_summary_border}; border-radius: 6px;"
        )
        self.artifact_note.setStyleSheet(f"color: {th.text_dim}; padding-left: 4px;")
        self.flash_button.setStyleSheet(
            f"QPushButton {{ background: {th.fw_flash_bg}; color: #FFFFFF; border: 1px solid {th.fw_flash_border}; "
            f"font-weight: 600; }} QPushButton:hover {{ background: {th.fw_flash_hover}; }}"
        )
        self.status.setStyleSheet(f"color: {th.text_dim}; padding: 3px;")
        self.log.setStyleSheet(
            f"background: {th.log_bg}; border: 1px solid {th.log_border}; border-radius: 6px; "
            f"padding: 8px; color: {th.log_text};"
        )
        self.check_panel.set_theme(th.name)

    def _toggle_advanced(self, expanded):
        self.advanced_box.setVisible(expanded)
        self.advanced_toggle.setArrowType(Qt.DownArrow if expanded else Qt.RightArrow)

    @staticmethod
    def _combo(options):
        combo = QComboBox()
        combo.setView(QListView(combo))
        for label, value in options:
            combo.addItem(label, value)
        combo.setMinimumHeight(34)
        combo.setMinimumContentsLength(18)
        combo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        return combo

    def _open_dual_capture(self):
        for link in ('wired', 'wireless'):
            ok = QProcess.startDetached(sys.executable,
                 [str(ROOT / 'tools/monitor/main.py'), '--capture-link', link], str(ROOT))
            if isinstance(ok, tuple):
                ok = ok[0]
            if not ok:
                self.status.setText(f"无法打开 {link} 窗口，请查看 Python 环境。")
                return
        self.status.setText("双路窗口已打开 · 各自选择不同 COM 口并录制；保存到 recordings/wired 与 wireless")

    def _on_ble_changed(self):
        if self.purpose.currentData() == 0:
            if self.ble.currentData() == 2 and self.rf.currentData() != 1:
                self.rf.setCurrentIndex(self.rf.findData(1))
            elif self.ble.currentData() != 2 and self.rf.currentData() == 1:
                self.rf.setCurrentIndex(self.rf.findData(0))
        self._update_summary()

    def _on_rf_changed(self):
        if self.purpose.currentData() == 0:
            if self.rf.currentData() == 1:
                target = 2
            elif self.rf.currentData() != 0 or self.ble.currentData() == 2:
                target = 0
            else:
                target = self.ble.currentData()
            if self.ble.currentData() != target:
                self.ble.setCurrentIndex(self.ble.findData(target))
        self._update_summary()

    def _on_purpose_changed(self):
        purpose = self.purpose.currentData()
        checking = purpose == 1
        sport_hr = purpose in (2, 3)
        self.ble.model().item(self.ble.findData(1)).setEnabled(not sport_hr)
        self.ble.model().item(self.ble.findData(2)).setEnabled(not checking)
        if checking and self.ble.currentData() == 2:
            self.ble.setCurrentIndex(self.ble.findData(0))
        elif purpose == 0 and self.rf.currentData() == 1 and self.ble.currentData() != 2:
            self.ble.setCurrentIndex(self.ble.findData(2))
        self._update_summary()

    def select_sport_hr_preset(self):
        """一键切换至「运动心率专项 · 仅绿光（蓝牙无线）」用途预设。"""
        idx = self.purpose.findData(2)
        if idx >= 0 and self.purpose.currentIndex() != idx:
            self.purpose.setCurrentIndex(idx)

    def select_sport_hr_wired_preset(self):
        """一键切换至「运动心率专项 · 仅绿光（仅有线 · 蓝牙常复位）」用途预设。"""
        idx = self.purpose.findData(3)
        if idx >= 0 and self.purpose.currentIndex() != idx:
            self.purpose.setCurrentIndex(idx)

    def settings(self):
        purpose = self.purpose.currentData()
        if purpose == 1:
            return FirmwareSettings(channel=self.channel.currentData(), ble_init=self.ble.currentData(),
                                    swd_speed=self.speed.currentData(), board_check=1, mimu_recovery=0)
        if purpose in (2, 3):
            wired = purpose == 3
            return FirmwareSettings(
                channel=2,
                ble_init=0,
                work_mode=2,
                swd_speed=self.speed.currentData(),
                ble_rf_disabled=1 if wired else 0,
                board_check=0,
                mimu_recovery=1,
                acquisition_debug=0,
                hotfilm_average=0,
                sport_hr=2 if wired else 1,
            )
        ble_init = 0 if self.ble.currentData() == 2 else self.ble.currentData()
        return FirmwareSettings(self.channel.currentData(), ble_init,
                                self.mode.currentData(), self.speed.currentData(), self.rf.currentData(),
                                mimu_recovery=self.mimu.currentData(), acquisition_debug=int(self.debug.isChecked()),
                                hotfilm_average=self.hotfilm.currentData(), sport_hr=0)

    def _update_summary(self):
        purpose = self.purpose.currentData()
        checking = purpose == 1
        sport_hr_ble = purpose == 2
        sport_hr_wired = purpose == 3
        sport_hr = sport_hr_ble or sport_hr_wired
        if checking and self.channel.currentData() == 1:
            self.channel.setCurrentIndex(self.channel.findData(2))
            return
        self.channel.model().item(self.channel.findData(1)).setEnabled(not checking)
        self.note.setText(
            "新板先按需完成蓝牙首次配置，再验收并换回日常采集固件。检查不运行采集或陀螺标定。\n"
            "USB-TTL RX → PA2、GND 共地；TX 与蓝牙 TX 硬件并接 PA3，电脑端勿发送。\n"
            "MAG 固定跳过，未接小板可跳过 PPG。蓝牙连接与数据需用 HJ-380 人工确认。"
            if checking else
            "运动心率专项（仅有线 / 蓝牙常复位）：固定 PPG 2 (IIC2) 仅绿光最高信噪比模式（18-bit 411 µs · 800 sps / 4×硬件平均 = 200 sps FIFO · LED3/4=0xFF 满驱），红光/红外彻底关闭。\n"
            "从 GPIO 初始化起将 PB13 持续拉高保持蓝牙模块硬件复位，杜绝蓝牙射频与串口干扰；烧录后在采集页选择“有线接收”并连接 USB-TTL 串口。构建产物独立保存在 build/desktop/sport-hr-wired/。"
            if sport_hr_wired else
            "运动心率专项（蓝牙无线）：固定 PPG 2 (IIC2) 仅绿光最高信噪比模式（18-bit 411 µs · 800 sps / 4×硬件平均 = 200 sps FIFO · LED3/4=0xFF 满驱），红光/红外彻底关闭。\n"
            "蓝牙保留模块现有配置、热膜默认原采集方式、MIMU 稳健启动，Raw 35 字节帧与 20 列 CSV 保持兼容；构建产物独立保存在 build/desktop/sport-hr/。"
            if sport_hr_ble else
            "仅有线采集：蓝牙模块保持复位；烧录后在采集页选择“有线接收”。\n"
            "ST-Link：SWDIO → PA13，SWCLK → PA14，GND 共地；建议连接 NRST，主板独立供电。"
            if self.rf.currentData() == 1 else
            "推荐：MIMU 稳健启动，蓝牙保留现有配置。保存选择后需重新编译烧录才会生效。\n"
            "ST-Link：SWDIO → PA13，SWCLK → PA14，GND 共地；建议连接 NRST，主板独立供电。")
        if not checking and not self.check_panel.stop_listening():
            self.purpose.setCurrentIndex(self.purpose.findData(1))
            return
        self.check_panel.setVisible(checking)
        self.channel.setVisible(not sport_hr)
        self.channel.setEnabled(not sport_hr)
        self._form.labelForField(self.channel).setVisible(not sport_hr)
        self.ble.setVisible(not sport_hr)
        self.ble.setEnabled(checking or (purpose == 0 and self.rf.currentData() in (0, 1)))
        self._form.labelForField(self.ble).setVisible(not sport_hr)
        self.mode.setEnabled(purpose == 0 and self.channel.currentData() != 0)
        for widget in (self.rf, self.mimu, self.debug):
            widget.setVisible(purpose == 0)
            widget.setEnabled(purpose == 0)
            self._advanced_form.labelForField(widget).setVisible(purpose == 0)
        self.mode.setVisible(purpose == 0)
        self._form.labelForField(self.mode).setVisible(purpose == 0)
        self.hotfilm.setVisible(purpose == 0)
        self.hotfilm.setEnabled(purpose == 0)
        self._form.labelForField(self.hotfilm).setVisible(purpose == 0)
        self.dual_button.setVisible(not checking)
        if purpose == 0 and self.rf.currentData() not in (0, 1) and self.ble.currentData() != 0:
            self.ble.setCurrentIndex(self.ble.findData(0))
        self.output_note.setText(
            "通信检查结果 · USB-TTL 115200 / 8N1 · MAG 跳过" if checking else
            "PPG 2 (IIC2) · 仅绿光 800 sps/4× 18-bit · Raw 100 Hz（Red/IR=0） · 仅有线 USB-TTL（PB13 保持蓝牙复位） · 独立 sport-hr-wired 产物" if sport_hr_wired else
            "PPG 2 (IIC2) · 仅绿光 800 sps/4× 18-bit · Raw 100 Hz（Red/IR=0） · 蓝牙无线 · 独立 sport-hr 产物" if sport_hr_ble else
            "Raw 100 Hz · 仅有线 USB-TTL 接收 · 蓝牙保持复位" if self.rf.currentData() == 1 else
            "Raw 100 Hz · 持续状态上报 · 自动保存接收日志"
        )
        chosen = self.settings()
        self.summary.setText(chosen.summary())
        self.artifact_note.setText(f"构建产物：{chosen.build_dir.relative_to(ROOT).as_posix()}/L452CEU6.elf / .hex / .bin")

    def _save(self):
        try:
            self._preferences().save()
            self.status.setText("选择已保存 · 编译并烧录后才会应用到板子")
        except OSError as exc:
            self.status.setText(f"保存失败：{exc}")

    def _preferences(self):
        # 验收与专项构建覆盖运行参数，但保存时保留用户隐藏的高级选择。
        purpose = self.purpose.currentData()
        ble_init = 0 if self.ble.currentData() == 2 else self.ble.currentData()
        sport_hr_pref = 2 if purpose == 3 else 1 if purpose == 2 else 0
        return FirmwareSettings(channel=2 if purpose in (2, 3) else self.channel.currentData(), ble_init=ble_init,
                                work_mode=self.mode.currentData(), swd_speed=self.speed.currentData(),
                                ble_rf_disabled=self.rf.currentData(), board_check=int(purpose == 1),
                                mimu_recovery=self.mimu.currentData(), acquisition_debug=int(self.debug.isChecked()),
                                hotfilm_average=self.hotfilm.currentData(), sport_hr=sport_hr_pref)

    def _prepare(self):
        env = tool_environment()
        self.tools = find_tools(env)
        qenv = QProcessEnvironment()
        for key, value in env.items():
            qenv.insert(key, value)
        self.process.setProcessEnvironment(qenv)
        self.process.setWorkingDirectory(str(ROOT))

    def start_build(self, flash=False):
        if self.busy:
            return
        settings = self.settings()
        if flash:
            answer = QMessageBox.question(self, "确认烧录目标", settings.summary() +
                "\n\n将覆盖所连接 STM32L452CEU6 的程序。请确认芯片型号、供电与 SWD 接线。\n"
                "烧录期间请勿断电或拔线。是否继续？", QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if answer != QMessageBox.Yes or not self.prepare_hardware():
                return
        try:
            self._prepare()
            self._preferences().save()
            self._settings = settings
            self._flash = flash
            self._queue = [("配置工程", self.tools["cmake"], settings.cmake_args()),
                           ("编译固件", self.tools["cmake"], ["--build", str(settings.build_dir), "-j", "4"])]
            if flash:
                self._queue.append(("烧录与校验", self.tools["openocd"], flash_args(settings)))
            self._begin()
        except (OSError, ValueError) as exc:
            self.status.setText(str(exc))

    def probe(self):
        if self.busy or not self.prepare_hardware():
            return
        try:
            self._prepare()
            self._flash = False
            self._queue = [("检查 ST-Link", self.tools["openocd"],
                            ["-f", str(OPENOCD_CONFIG), "-c", f"adapter speed {self.settings().swd_speed}",
                             "-c", "init; shutdown"])]
            self._begin()
        except OSError as exc:
            self.status.setText(str(exc))

    def _begin(self):
        if not self.check_panel.stop_listening():
            raise OSError("检查串口尚未释放，请稍后重试。")
        logs = ROOT / ".local" / "logs"
        logs.mkdir(parents=True, exist_ok=True)
        self._log_path = logs / f"firmware-{datetime.now():%Y%m%d-%H%M%S-%f}.log"
        self._log_file = self._log_path.open("w", encoding="utf-8")
        self.log_tools.set_path(self._log_path)
        self.log.clear()
        self._set_busy(True)
        self._next()

    def _set_busy(self, value):
        self.busy = value
        self.form_box.setEnabled(not value)
        self.advanced_box.setEnabled(not value)
        self.advanced_toggle.setEnabled(not value)
        self.dual_button.setEnabled(not value)
        self.check_panel.setEnabled(not value)
        for button in (self.save_button, self.probe_button, self.build_button, self.flash_button):
            button.setEnabled(not value)
        self.busy_changed.emit(value)

    def _next(self):
        self._phase, program, args = self._queue.pop(0)
        self.status.setText(self._phase + "…")
        self._append(f"\n[{self._phase}] {program} {' '.join(args)}\n")
        self.process.start(program, args)

    def _append(self, text):
        append_log_text(self.log, text)
        if self._log_file:
            self._log_file.write(text)
            self._log_file.flush()

    def _read_output(self):
        self._append(bytes(self.process.readAllStandardOutput()).decode("utf-8", errors="replace"))

    def _finished(self, code, exit_status):
        if not self.busy:
            return
        self._read_output()
        if code != 0 or exit_status != QProcess.NormalExit:
            self._complete(f"{self._phase}失败（退出码 {code}），已停止后续操作。请查看日志。")
            return
        if self._phase == "编译固件":
            try:
                elf = self._settings.build_dir / "L452CEU6.elf"
                metadata = {"settings": self._settings.__dict__,
                            "sha256": hashlib.sha256(elf.read_bytes()).hexdigest(),
                            "built_at": datetime.now().isoformat(),
                            "profile": self._settings.profile, "elf_path": str(elf)}
                text = json.dumps(metadata, indent=2)
                (self._settings.build_dir / "firmware-manifest.json").write_text(text, encoding="utf-8")
                (BUILD / "firmware-manifest.json").write_text(text, encoding="utf-8")
            except OSError as exc:
                self._complete(f"构建产物检查失败：{exc}，未继续烧录。")
                return
        if self._queue:
            self._next()
        else:
            message = ("烧录、校验与复位完成" if self._flash else
                       "ST-Link 与目标芯片连接正常" if self._phase == "检查 ST-Link" else
                       f"编译成功 · {self._settings.build_dir.relative_to(ROOT).as_posix()}/L452CEU6.elf（尚未烧录）")
            self._complete(message)
            if self._flash and not self._settings.board_check:
                self.acquisition_flashed.emit(self._settings.ble_rf_disabled == 1)
            if self._flash and self._settings.board_check:
                self.check_panel.start_listening()

    def _error(self, error):
        if error == QProcess.FailedToStart and self.busy:
            self._complete(f"无法启动{self._phase}：{self.process.errorString()}")

    def _complete(self, message):
        self._queue.clear()
        self.status.setText(message)
        self._append("\n" + message + "\n")
        if self._log_file:
            self._log_file.close()
            self._log_file = None
        self._set_busy(False)

    def closeEvent(self, event):
        if not self.check_panel.stop_listening():
            event.ignore()
            return
        super().closeEvent(event)
