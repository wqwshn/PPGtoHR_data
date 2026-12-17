"""Sport-HR dedicated sidebar: one-time subject registration, scenario dropdown & protocol timeline."""
from __future__ import annotations

import time
from datetime import date
from pathlib import Path
from typing import Optional

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (
    QButtonGroup,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListView,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from recording_naming import RecordingMetadata, build_recording_paths, suggest_next_trial
from sport_hr_protocol import (
    DEVICE_OPTIONS,
    SPORT_HR_SCENARIO_MAP,
    SPORT_HR_SCENARIO_SPECS,
    SPORT_HR_SUBDIR,
    ProtocolStage,
    SportHRScenarioSpec,
    SubjectProfile,
    chinese_name_to_initials,
    count_completed_scenarios,
    load_subjects,
    suggest_next_subject_code,
    upsert_subject,
)
from theme import ThemePalette, get_theme, sidebar_qss


def _fmt_mmss(seconds: float) -> str:
    total = max(0, int(seconds))
    return f"{total // 60:02d}:{total % 60:02d}"


def _short_stage_name(stage: ProtocolStage) -> str:
    return stage.stage_label.split("（", 1)[0].strip()


def _styled_combo(parent: Optional[QWidget] = None) -> QComboBox:
    combo = QComboBox(parent)
    combo.setView(QListView(combo))
    combo.setFixedHeight(30)
    return combo


class _ProtocolStepRow(QFrame):
    """One visual phase row inside the Sport-HR protocol flow list."""

    def __init__(self, index: int, stage: ProtocolStage, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setObjectName("protocolStepRow")
        self.setFixedHeight(30)
        self._index = index
        self._stage = stage
        self._state = "pending"

        self.setToolTip(f"#{index + 1} {stage.marker_note}\n{stage.stage_label}")

        row = QHBoxLayout(self)
        row.setContentsMargins(8, 2, 8, 2)
        row.setSpacing(7)

        self._badge = QLabel(str(index + 1))
        self._badge.setObjectName("stepBadge")
        self._badge.setAlignment(Qt.AlignCenter)
        self._badge.setFixedSize(18, 18)
        row.addWidget(self._badge)

        self._name = QLabel(_short_stage_name(stage))
        self._name.setObjectName("stepName")
        self._name.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        row.addWidget(self._name, 1)

        default_meta = _fmt_mmss(stage.target_seconds) if stage.target_seconds > 0 else "计次"
        self._meta = QLabel(default_meta)
        self._meta.setObjectName("stepMeta")
        self._meta.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        row.addWidget(self._meta)

        self.set_step_state("pending")

    @property
    def step_state(self) -> str:
        return self._state

    def set_step_state(
        self,
        state: str,
        *,
        elapsed_seconds: Optional[float] = None,
    ) -> None:
        self._state = state
        stage = self._stage
        self.setProperty("state", state)
        self._badge.setProperty("state", state)
        self._name.setProperty("state", state)

        if state == "done":
            self._badge.setText("✓")
            if elapsed_seconds is not None:
                self._meta.setText(_fmt_mmss(elapsed_seconds))
            else:
                self._meta.setText("完成")
            self._meta.setProperty("state", "done")
        elif state == "active":
            self._badge.setText(str(self._index + 1))
            elapsed = max(0.0, elapsed_seconds or 0.0)
            if stage.target_seconds > 0:
                reached = elapsed >= stage.target_seconds
                self._meta.setText(f"{_fmt_mmss(elapsed)} / {_fmt_mmss(stage.target_seconds)}")
                self._meta.setProperty("state", "reached" if reached else "active")
            else:
                self._meta.setText(_fmt_mmss(elapsed))
                self._meta.setProperty("state", "active")
        else:
            self._badge.setText(str(self._index + 1))
            self._meta.setText(
                _fmt_mmss(stage.target_seconds) if stage.target_seconds > 0 else "计次"
            )
            self._meta.setProperty("state", "pending")

        self.repolish()

    def repolish(self) -> None:
        for w in (self, self._badge, self._name, self._meta):
            w.style().unpolish(w)
            w.style().polish(w)


class SportHRSidebar(QFrame):
    """Left docked sidebar for one-time participant registration and Sport-HR scenario workflow."""

    metadata_changed = pyqtSignal()
    marker_requested = pyqtSignal()

    def __init__(
        self,
        save_root: Path,
        parent: Optional[QWidget] = None,
        *,
        theme_name: str = "dark",
    ) -> None:
        super().__init__(parent)
        self.setObjectName("sportHrSidebar")
        self.setFixedWidth(348)

        self._theme: ThemePalette = get_theme(theme_name)
        self._save_root = Path(save_root)
        self._record_date = date.today()
        self._subjects: list[SubjectProfile] = []
        self._active_subject: Optional[SubjectProfile] = None
        self._initials_manual = False
        self._selected_token = SPORT_HR_SCENARIO_SPECS[0].token
        self._completion_counts: dict[str, int] = {spec.token: 0 for spec in SPORT_HR_SCENARIO_SPECS}
        self._recording = False
        self._rec_start_mono: Optional[float] = None
        self._stage_start_mono: Optional[float] = None
        self._marker_step = 0
        self._completed_stage_durations: dict[int, float] = {}
        self._step_rows: list[_ProtocolStepRow] = []

        self._tick_timer = QTimer(self)
        self._tick_timer.timeout.connect(self._refresh_recording_clock)

        self._build_ui()
        self._apply_styles()
        self._reload_registry(select_latest=False)
        self._refresh_completion_counts()
        self._select_scenario(self._selected_token)
        self._refresh_preview()

    # ── UI Construction ──────────────────────────────────────────────────

    def _build_ui(self) -> None:
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setStyleSheet("QScrollArea { background: transparent; }")

        body = QWidget()
        body.setObjectName("sidebarBody")
        layout = QVBoxLayout(body)
        layout.setContentsMargins(0, 0, 8, 2)
        layout.setSpacing(8)

        layout.addWidget(self._build_subject_card())
        layout.addWidget(self._build_scenario_card())
        layout.addWidget(self._build_protocol_card())
        layout.addStretch(1)

        scroll.setWidget(body)
        outer.addWidget(scroll)

    def _build_subject_card(self) -> QFrame:
        card = QFrame()
        card.setObjectName("sideCard")
        v = QVBoxLayout(card)
        v.setContentsMargins(12, 10, 12, 10)
        v.setSpacing(8)

        hdr = QHBoxLayout()
        hdr.setSpacing(6)
        title = QLabel("受试者登记")
        title.setObjectName("cardTitle")
        hdr.addWidget(title)
        hdr.addStretch(1)
        self._subject_badge = QLabel("未登记")
        self._subject_badge.setObjectName("statusPill")
        hdr.addWidget(self._subject_badge)
        v.addLayout(hdr)

        # ── Locked Summary View (shown after one-time registration) ──
        self._summary_box = QWidget()
        self._summary_box.setObjectName("transparentWrap")
        sv = QVBoxLayout(self._summary_box)
        sv.setContentsMargins(0, 0, 0, 0)
        sv.setSpacing(6)

        name_row = QHBoxLayout()
        name_row.setSpacing(6)
        self._lbl_subj_name = QLabel("--")
        self._lbl_subj_name.setObjectName("subjNameBig")
        name_row.addWidget(self._lbl_subj_name)
        self._lbl_subj_initials_pill = QLabel("--")
        self._lbl_subj_initials_pill.setObjectName("initialsPill")
        name_row.addWidget(self._lbl_subj_initials_pill)
        self._lbl_subj_code_pill = QLabel("")
        self._lbl_subj_code_pill.setObjectName("codePill")
        self._lbl_subj_code_pill.hide()
        name_row.addWidget(self._lbl_subj_code_pill)
        name_row.addStretch(1)
        sv.addLayout(name_row)

        self._lbl_subj_metrics = QLabel("--")
        self._lbl_subj_metrics.setObjectName("subjMetrics")
        self._lbl_subj_metrics.setWordWrap(True)
        sv.addWidget(self._lbl_subj_metrics)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(6)
        self._btn_edit_subject = QPushButton("编辑信息")
        self._btn_edit_subject.setProperty("ghost", True)
        self._btn_edit_subject.setFixedHeight(28)
        self._btn_edit_subject.setCursor(Qt.PointingHandCursor)
        self._btn_edit_subject.clicked.connect(self._enter_edit_mode)
        btn_row.addWidget(self._btn_edit_subject, 1)

        self._btn_new_subject = QPushButton("新建 / 切换")
        self._btn_new_subject.setProperty("ghost", True)
        self._btn_new_subject.setFixedHeight(28)
        self._btn_new_subject.setCursor(Qt.PointingHandCursor)
        self._btn_new_subject.clicked.connect(self._enter_new_subject_mode)
        btn_row.addWidget(self._btn_new_subject, 1)
        sv.addLayout(btn_row)

        self._summary_box.hide()
        v.addWidget(self._summary_box)

        # ── Registration Form View ──
        self._form_box = QWidget()
        self._form_box.setObjectName("transparentWrap")
        fv = QVBoxLayout(self._form_box)
        fv.setContentsMargins(0, 0, 0, 0)
        fv.setSpacing(7)

        self._existing_row = QWidget()
        self._existing_row.setObjectName("transparentWrap")
        er = QHBoxLayout(self._existing_row)
        er.setContentsMargins(0, 0, 0, 0)
        er.setSpacing(6)
        self._combo_existing = _styled_combo(self)
        self._combo_existing.setMinimumWidth(0)
        self._combo_existing.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self._combo_existing.currentIndexChanged.connect(self._on_existing_picked)
        er.addWidget(self._combo_existing, 1)
        self._existing_row.hide()
        fv.addWidget(self._existing_row)

        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(6)

        grid.addWidget(self._field_label("姓名（中文）"), 0, 0)
        grid.addWidget(self._field_label("文件缩写"), 0, 1)
        self._inp_name = QLineEdit()
        self._inp_name.setMinimumWidth(0)
        self._inp_name.setPlaceholderText("如：张三")
        self._inp_name.setFixedHeight(30)
        self._inp_name.textChanged.connect(self._on_name_changed)
        grid.addWidget(self._inp_name, 1, 0)

        self._inp_initials = QLineEdit()
        self._inp_initials.setMinimumWidth(0)
        self._inp_initials.setMaxLength(8)
        self._inp_initials.setPlaceholderText("自动生成")
        self._inp_initials.setFixedHeight(30)
        self._inp_initials.textEdited.connect(self._on_initials_edited)
        grid.addWidget(self._inp_initials, 1, 1)

        grid.addWidget(self._field_label("性别"), 2, 0)
        age_hdr = QHBoxLayout()
        age_hdr.setContentsMargins(0, 0, 0, 0)
        age_hdr.setSpacing(4)
        age_hdr.addWidget(self._field_label("年龄"))
        self._lbl_age_hint = QLabel("20–45")
        self._lbl_age_hint.setObjectName("ageWarnPill")
        self._lbl_age_hint.hide()
        age_hdr.addWidget(self._lbl_age_hint)
        age_hdr.addStretch(1)
        age_hdr_w = QWidget()
        age_hdr_w.setObjectName("transparentWrap")
        age_hdr_w.setLayout(age_hdr)
        grid.addWidget(age_hdr_w, 2, 1)

        gender_wrap = QWidget()
        gender_wrap.setObjectName("transparentWrap")
        gl = QHBoxLayout(gender_wrap)
        gl.setContentsMargins(0, 0, 0, 0)
        gl.setSpacing(4)
        self._gender_group = QButtonGroup(self)
        self._gender_group.setExclusive(True)
        self._btn_male = QPushButton("男")
        self._btn_female = QPushButton("女")
        for btn in (self._btn_male, self._btn_female):
            btn.setCheckable(True)
            btn.setProperty("seg", True)
            btn.setFixedHeight(30)
            btn.setCursor(Qt.PointingHandCursor)
            self._gender_group.addButton(btn)
            gl.addWidget(btn, 1)
        self._btn_male.setChecked(True)
        grid.addWidget(gender_wrap, 3, 0)

        self._inp_age = QSpinBox()
        self._inp_age.setMinimumWidth(0)
        self._inp_age.setRange(1, 120)
        self._inp_age.setValue(24)
        self._inp_age.setSuffix(" 岁")
        self._inp_age.setFixedHeight(30)
        self._inp_age.valueChanged.connect(self._update_age_hint)
        grid.addWidget(self._inp_age, 3, 1)

        grid.addWidget(self._field_label("身高"), 4, 0)
        grid.addWidget(self._field_label("体重"), 4, 1)
        self._inp_height = QDoubleSpinBox()
        self._inp_height.setMinimumWidth(0)
        self._inp_height.setRange(50.0, 250.0)
        self._inp_height.setDecimals(1)
        self._inp_height.setSingleStep(1.0)
        self._inp_height.setValue(170.0)
        self._inp_height.setSuffix(" cm")
        self._inp_height.setFixedHeight(30)
        grid.addWidget(self._inp_height, 5, 0)

        self._inp_weight = QDoubleSpinBox()
        self._inp_weight.setMinimumWidth(0)
        self._inp_weight.setRange(20.0, 250.0)
        self._inp_weight.setDecimals(1)
        self._inp_weight.setSingleStep(0.5)
        self._inp_weight.setValue(65.0)
        self._inp_weight.setSuffix(" kg")
        self._inp_weight.setFixedHeight(30)
        grid.addWidget(self._inp_weight, 5, 1)

        grid.addWidget(self._field_label("匿名编号（选填）"), 6, 0)
        grid.addWidget(self._field_label("样机编号（选填）"), 6, 1)
        self._inp_code = QLineEdit()
        self._inp_code.setMinimumWidth(0)
        self._inp_code.setMaxLength(4)
        self._inp_code.setPlaceholderText("S01")
        self._inp_code.setFixedHeight(30)
        grid.addWidget(self._inp_code, 7, 0)

        self._combo_device = _styled_combo(self)
        self._combo_device.setMinimumWidth(0)
        for dev in DEVICE_OPTIONS:
            self._combo_device.addItem(dev if dev else "未指定", dev)
        grid.addWidget(self._combo_device, 7, 1)

        grid.addWidget(self._field_label("室温（选填）"), 8, 0)
        grid.addWidget(self._field_label("湿度（选填）"), 8, 1)
        self._inp_temp = QLineEdit()
        self._inp_temp.setMinimumWidth(0)
        self._inp_temp.setPlaceholderText("如 24.0 °C")
        self._inp_temp.setFixedHeight(28)
        grid.addWidget(self._inp_temp, 9, 0)

        self._inp_humidity = QLineEdit()
        self._inp_humidity.setMinimumWidth(0)
        self._inp_humidity.setPlaceholderText("如 45 %RH")
        self._inp_humidity.setFixedHeight(28)
        grid.addWidget(self._inp_humidity, 9, 1)

        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        fv.addLayout(grid)

        action_row = QHBoxLayout()
        action_row.setSpacing(6)
        self._btn_confirm_subject = QPushButton("确认登记")
        self._btn_confirm_subject.setObjectName("btnConfirmSubject")
        self._btn_confirm_subject.setFixedHeight(34)
        self._btn_confirm_subject.setCursor(Qt.PointingHandCursor)
        self._btn_confirm_subject.clicked.connect(self._confirm_subject)
        action_row.addWidget(self._btn_confirm_subject, 1)

        self._btn_cancel_edit = QPushButton("取消")
        self._btn_cancel_edit.setProperty("ghost", True)
        self._btn_cancel_edit.setFixedHeight(34)
        self._btn_cancel_edit.setCursor(Qt.PointingHandCursor)
        self._btn_cancel_edit.clicked.connect(self._cancel_edit_mode)
        self._btn_cancel_edit.hide()
        action_row.addWidget(self._btn_cancel_edit)
        fv.addLayout(action_row)

        v.addWidget(self._form_box)
        return card

    def _build_scenario_card(self) -> QFrame:
        card = QFrame()
        card.setObjectName("sideCard")
        v = QVBoxLayout(card)
        v.setContentsMargins(12, 10, 12, 10)
        v.setSpacing(8)

        hdr = QHBoxLayout()
        hdr.setSpacing(6)
        title = QLabel("实验场景")
        title.setObjectName("cardTitle")
        hdr.addWidget(title)
        hdr.addStretch(1)
        self._lbl_progress_pill = QLabel("0/4 核心完成")
        self._lbl_progress_pill.setObjectName("progressPill")
        hdr.addWidget(self._lbl_progress_pill)
        v.addLayout(hdr)

        # Compact dropdown scenario picker + current scenario status badge
        pick_row = QHBoxLayout()
        pick_row.setSpacing(6)
        self._combo_scenario = _styled_combo(self)
        self._combo_scenario.setObjectName("scenarioCombo")
        self._combo_scenario.setFixedHeight(34)
        self._combo_scenario.setMinimumWidth(0)
        self._combo_scenario.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        for spec in SPORT_HR_SCENARIO_SPECS:
            self._combo_scenario.addItem(self._format_scenario_item(spec, 0), spec.token)
        self._combo_scenario.currentIndexChanged.connect(self._on_scenario_combo_changed)
        pick_row.addWidget(self._combo_scenario, 1)

        self._lbl_scenario_badge = QLabel("未采")
        self._lbl_scenario_badge.setObjectName("scenBadge")
        self._lbl_scenario_badge.setProperty("done", False)
        pick_row.addWidget(self._lbl_scenario_badge)
        v.addLayout(pick_row)

        # Compact trial & filename preview strip
        strip = QHBoxLayout()
        strip.setSpacing(6)
        strip.addWidget(self._field_label("试次"))
        self._spin_trial = QSpinBox()
        self._spin_trial.setRange(1, 9999)
        self._spin_trial.setValue(1)
        self._spin_trial.setFixedSize(64, 28)
        self._spin_trial.valueChanged.connect(self._on_trial_changed)
        strip.addWidget(self._spin_trial)

        self._lbl_file_preview = QLabel("--")
        self._lbl_file_preview.setObjectName("filePreview")
        self._lbl_file_preview.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        strip.addWidget(self._lbl_file_preview, 1)
        v.addLayout(strip)
        return card

    def _build_protocol_card(self) -> QFrame:
        card = QFrame()
        card.setObjectName("sideCard")
        v = QVBoxLayout(card)
        v.setContentsMargins(12, 10, 12, 10)
        v.setSpacing(8)

        hdr = QHBoxLayout()
        hdr.setSpacing(6)
        title = QLabel("协议打标")
        title.setObjectName("cardTitle")
        hdr.addWidget(title)
        hdr.addStretch(1)
        self._lbl_marker_progress = QLabel("0 / 8")
        self._lbl_marker_progress.setObjectName("markerPill")
        hdr.addWidget(self._lbl_marker_progress)
        self._lbl_rec_clock = QLabel("00:00")
        self._lbl_rec_clock.setObjectName("clockPill")
        hdr.addWidget(self._lbl_rec_clock)
        v.addLayout(hdr)

        # Progress summary + sleek horizontal progress bar
        prog_hdr = QHBoxLayout()
        prog_hdr.setSpacing(6)
        self._lbl_protocol_summary = QLabel("--")
        self._lbl_protocol_summary.setObjectName("protocolSummary")
        self._lbl_protocol_summary.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        prog_hdr.addWidget(self._lbl_protocol_summary, 1)
        self._lbl_protocol_pct = QLabel("0%")
        self._lbl_protocol_pct.setObjectName("protocolPct")
        prog_hdr.addWidget(self._lbl_protocol_pct)
        v.addLayout(prog_hdr)

        self._progress_bar = QProgressBar()
        self._progress_bar.setObjectName("protocolProgress")
        self._progress_bar.setRange(0, 100)
        self._progress_bar.setValue(0)
        self._progress_bar.setTextVisible(False)
        v.addWidget(self._progress_bar)

        # Visual stage timeline container (rebuilt per scenario)
        self._steps_wrap = QWidget()
        self._steps_wrap.setObjectName("transparentWrap")
        self._steps_layout = QVBoxLayout(self._steps_wrap)
        self._steps_layout.setContentsMargins(0, 2, 0, 2)
        self._steps_layout.setSpacing(4)
        v.addWidget(self._steps_wrap)

        # Guided marker button (synced with toolbar marker button)
        self._btn_guided_marker = QPushButton("开始录制后启用打标")
        self._btn_guided_marker.setObjectName("btnGuidedMarker")
        self._btn_guided_marker.setFixedHeight(36)
        self._btn_guided_marker.setEnabled(False)
        self._btn_guided_marker.setCursor(Qt.PointingHandCursor)
        self._btn_guided_marker.clicked.connect(self.marker_requested.emit)
        v.addWidget(self._btn_guided_marker)

        # Compact trial remark box
        self._inp_remark = QLineEdit()
        self._inp_remark.setPlaceholderText("本试次备注（如：跪姿俯卧撑 / 8 km/h）")
        self._inp_remark.setFixedHeight(28)
        v.addWidget(self._inp_remark)
        return card

    @staticmethod
    def _field_label(text: str) -> QLabel:
        lbl = QLabel(text)
        lbl.setObjectName("fieldLabel")
        return lbl

    @staticmethod
    def _format_scenario_item(spec: SportHRScenarioSpec, count: int) -> str:
        if count > 0:
            return f"✓ {spec.short_title} · {spec.duration_hint} · {count}次"
        return f"{spec.short_title} · {spec.duration_hint} · {spec.marker_count} 标"

    def _apply_styles(self) -> None:
        self.setStyleSheet(sidebar_qss(self._theme))
        for w in (
            self._subject_badge,
            self._lbl_progress_pill,
            self._lbl_scenario_badge,
            self._lbl_rec_clock,
            self._lbl_protocol_pct,
            self._progress_bar,
        ):
            self._repolish(w)
        for row in self._step_rows:
            row.repolish()

    def set_theme(self, theme_name: str) -> None:
        self._theme = get_theme(theme_name)
        self._apply_styles()

    # ── Public API ───────────────────────────────────────────────────────

    @property
    def active_subject(self) -> Optional[SubjectProfile]:
        return self._active_subject

    @property
    def selected_scenario_token(self) -> str:
        return self._selected_token

    @property
    def selected_scenario_spec(self) -> SportHRScenarioSpec:
        return SPORT_HR_SCENARIO_MAP[self._selected_token]

    @property
    def trial_remark(self) -> str:
        return self._inp_remark.text().strip()

    def select_scenario(self, token: str) -> None:
        self._select_scenario(token)

    def set_save_root(self, save_root: Path) -> None:
        self._save_root = Path(save_root)
        self._reload_registry(select_latest=False)
        self._refresh_completion_counts()
        self._suggest_trial()

    def current_metadata(self) -> Optional[RecordingMetadata]:
        if self._active_subject is None:
            return None
        return RecordingMetadata(
            save_root=self._save_root,
            scenario_token=self._selected_token,
            trial=self._spin_trial.value(),
            subject=self._active_subject.initials,
            record_date=self._record_date,
            subdir=SPORT_HR_SUBDIR,
        )

    def build_processing_metadata(self) -> dict[str, object]:
        spec = self.selected_scenario_spec
        meta: dict[str, object] = {
            "collection_mode": "sport_hr",
            "scenario_token": spec.token,
            "scenario_title": spec.title,
            "trial": self._spin_trial.value(),
            "expected_markers": spec.marker_count,
            "ppg_expected_mode": "green_only_800sps_4x_18bit_16384nA",
        }
        if self._active_subject is not None:
            meta["subject"] = self._active_subject.to_non_pii_metadata()
        if self.trial_remark:
            meta["trial_remark"] = self.trial_remark
        return meta

    def peek_next_marker_note(self) -> str:
        stages = self.selected_scenario_spec.stages
        if self._marker_step < len(stages):
            return stages[self._marker_step].marker_note
        return f"补充标记 {self._marker_step + 1}"

    def consume_next_marker_note(self) -> str:
        now = time.monotonic()
        active_phases = max(0, len(self.selected_scenario_spec.stages) - 1)
        if 1 <= self._marker_step <= active_phases and self._stage_start_mono is not None:
            self._completed_stage_durations[self._marker_step - 1] = max(
                0.0, now - self._stage_start_mono
            )
        note = self.peek_next_marker_note()
        self._marker_step += 1
        self._stage_start_mono = now
        self._refresh_protocol_view()
        self._refresh_recording_clock()
        return note

    def on_recording_started(self) -> None:
        self._recording = True
        self._rec_start_mono = time.monotonic()
        self._stage_start_mono = self._rec_start_mono
        self._marker_step = 0
        self._completed_stage_durations.clear()
        self._set_editing_locked(True)
        self._tick_timer.start(250)
        self._refresh_protocol_view()
        self._refresh_recording_clock()

    def on_recording_stopped(self) -> None:
        self._recording = False
        self._tick_timer.stop()
        self._rec_start_mono = None
        self._stage_start_mono = None
        self._marker_step = 0
        self._completed_stage_durations.clear()
        self._set_editing_locked(False)
        self._refresh_completion_counts()
        self._suggest_trial()
        self._refresh_protocol_view()
        self._refresh_recording_clock()

    # ── Internal Logic ───────────────────────────────────────────────────

    def _set_editing_locked(self, locked: bool) -> None:
        self._btn_edit_subject.setEnabled(not locked)
        self._btn_new_subject.setEnabled(not locked)
        self._btn_confirm_subject.setEnabled(not locked)
        self._spin_trial.setEnabled(not locked)
        self._combo_scenario.setEnabled(not locked)

    def _reload_registry(self, *, select_latest: bool = False) -> None:
        self._subjects = load_subjects(self._save_root)
        self._combo_existing.blockSignals(True)
        self._combo_existing.clear()
        self._combo_existing.addItem("从已登记受试者快速载入…", None)
        for subj in reversed(self._subjects):
            tag = f"{subj.subject_code} · " if subj.subject_code else ""
            self._combo_existing.addItem(
                f"{tag}{subj.name} ({subj.initials}) · {subj.gender} {subj.age}岁",
                subj,
            )
        self._combo_existing.blockSignals(False)
        self._existing_row.setVisible(bool(self._subjects))
        if self._active_subject is None and not self._inp_code.text().strip():
            self._inp_code.setPlaceholderText(suggest_next_subject_code(self._subjects))
        if select_latest and self._subjects:
            self._apply_subject(self._subjects[-1], persist=False)

    def _on_existing_picked(self, index: int) -> None:
        subj = self._combo_existing.itemData(index)
        if isinstance(subj, SubjectProfile):
            self._populate_form(subj)
            self._apply_subject(subj, persist=False)
            self._combo_existing.blockSignals(True)
            self._combo_existing.setCurrentIndex(0)
            self._combo_existing.blockSignals(False)

    def _on_name_changed(self, text: str) -> None:
        if not self._initials_manual:
            self._inp_initials.setText(chinese_name_to_initials(text))

    def _on_initials_edited(self, text: str) -> None:
        cleaned = "".join(ch for ch in text.upper() if "A" <= ch <= "Z")[:8]
        if cleaned != text:
            pos = self._inp_initials.cursorPosition()
            self._inp_initials.setText(cleaned)
            self._inp_initials.setCursorPosition(min(pos, len(cleaned)))
        self._initials_manual = bool(cleaned)

    def _update_age_hint(self, age: int) -> None:
        self._lbl_age_hint.setVisible(not (20 <= age <= 45))

    def _populate_form(self, subj: SubjectProfile) -> None:
        self._initials_manual = False
        self._inp_name.setText(subj.name)
        self._inp_initials.setText(subj.initials)
        self._initials_manual = subj.initials != chinese_name_to_initials(subj.name)
        self._btn_male.setChecked(subj.gender != "女")
        self._btn_female.setChecked(subj.gender == "女")
        self._inp_age.setValue(subj.age)
        self._inp_height.setValue(subj.height_cm)
        self._inp_weight.setValue(subj.weight_kg)
        self._inp_code.setText(subj.subject_code)
        dev_idx = self._combo_device.findData(subj.device_no)
        self._combo_device.setCurrentIndex(max(dev_idx, 0))
        self._inp_temp.setText("" if subj.env_temp_c is None else f"{subj.env_temp_c:g}")
        self._inp_humidity.setText(
            "" if subj.env_humidity_rh is None else f"{subj.env_humidity_rh:g}"
        )
        self._update_age_hint(subj.age)

    def _parse_optional_number(self, widget: QLineEdit, label: str, lo: float, hi: float) -> Optional[float]:
        raw = widget.text().strip()
        if not raw:
            return None
        try:
            val = float(raw)
        except ValueError as exc:
            raise ValueError(f"{label}须为数字") from exc
        if not (lo <= val <= hi):
            raise ValueError(f"{label}超出合理范围（{lo:g}–{hi:g}）")
        return val

    def _confirm_subject(self) -> None:
        try:
            name = self._inp_name.text().strip()
            initials = self._inp_initials.text().strip().upper()
            if not initials and name:
                initials = chinese_name_to_initials(name)
                self._inp_initials.setText(initials)
            env_temp = self._parse_optional_number(self._inp_temp, "室温", -10.0, 50.0)
            env_rh = self._parse_optional_number(self._inp_humidity, "相对湿度", 0.0, 100.0)
            code = self._inp_code.text().strip().upper()
            profile = SubjectProfile(
                name=name,
                initials=initials,
                gender="女" if self._btn_female.isChecked() else "男",
                age=self._inp_age.value(),
                height_cm=self._inp_height.value(),
                weight_kg=self._inp_weight.value(),
                subject_code=code,
                device_no=str(self._combo_device.currentData() or ""),
                env_temp_c=env_temp,
                env_humidity_rh=env_rh,
                registered_date=(
                    self._active_subject.registered_date
                    if self._active_subject is not None
                    and self._active_subject.name == name
                    and self._active_subject.initials == initials
                    and self._active_subject.registered_date
                    else self._record_date.isoformat()
                ),
            )
            profile.validate()
        except ValueError as exc:
            QMessageBox.warning(self, "受试者信息校验", str(exc))
            return
        self._apply_subject(profile, persist=True)

    def _apply_subject(self, profile: SubjectProfile, *, persist: bool) -> None:
        if persist:
            try:
                upsert_subject(self._save_root, profile)
            except OSError as exc:
                QMessageBox.warning(self, "保存受试者台账失败", str(exc))
                return
            self._reload_registry(select_latest=False)
        self._active_subject = profile
        self._lbl_subj_name.setText(profile.name)
        self._lbl_subj_initials_pill.setText(profile.initials)
        if profile.subject_code:
            self._lbl_subj_code_pill.setText(profile.subject_code)
            self._lbl_subj_code_pill.show()
        else:
            self._lbl_subj_code_pill.hide()

        parts = [f"{profile.gender}", f"{profile.age}岁", f"{profile.height_cm:g}cm", f"{profile.weight_kg:g}kg"]
        if profile.device_no:
            parts.append(profile.device_no)
        if profile.env_temp_c is not None or profile.env_humidity_rh is not None:
            t_txt = f"{profile.env_temp_c:g}°C" if profile.env_temp_c is not None else "--"
            h_txt = f"{profile.env_humidity_rh:g}%RH" if profile.env_humidity_rh is not None else "--"
            parts.append(f"{t_txt}/{h_txt}")
        self._lbl_subj_metrics.setText(" · ".join(parts))

        self._subject_badge.setText("已登记")
        self._subject_badge.setProperty("registered", True)
        self._repolish(self._subject_badge)

        self._form_box.hide()
        self._summary_box.show()
        self._btn_cancel_edit.hide()

        self._refresh_completion_counts()
        self._suggest_trial()
        self.metadata_changed.emit()

    def _enter_edit_mode(self) -> None:
        if self._recording or self._active_subject is None:
            return
        self._populate_form(self._active_subject)
        self._btn_cancel_edit.show()
        self._summary_box.hide()
        self._form_box.show()

    def _enter_new_subject_mode(self) -> None:
        if self._recording:
            return
        self._initials_manual = False
        self._inp_name.clear()
        self._inp_initials.clear()
        self._btn_male.setChecked(True)
        self._inp_age.setValue(24)
        self._inp_height.setValue(170.0)
        self._inp_weight.setValue(65.0)
        self._inp_code.clear()
        self._inp_code.setPlaceholderText(suggest_next_subject_code(self._subjects))
        self._update_age_hint(24)
        self._btn_cancel_edit.setVisible(self._active_subject is not None)
        self._summary_box.hide()
        self._form_box.show()
        self._inp_name.setFocus()

    def _cancel_edit_mode(self) -> None:
        if self._active_subject is not None:
            self._form_box.hide()
            self._summary_box.show()

    def _on_scenario_combo_changed(self, index: int) -> None:
        token = self._combo_scenario.itemData(index)
        if isinstance(token, str):
            self._select_scenario(token)

    def _select_scenario(self, token: str) -> None:
        if token not in SPORT_HR_SCENARIO_MAP:
            return
        self._selected_token = token
        idx = self._combo_scenario.findData(token)
        if idx >= 0 and self._combo_scenario.currentIndex() != idx:
            self._combo_scenario.blockSignals(True)
            self._combo_scenario.setCurrentIndex(idx)
            self._combo_scenario.blockSignals(False)
        self._update_selected_scenario_badge()
        self._rebuild_step_rows()
        self._suggest_trial()
        self._refresh_protocol_view()
        self.metadata_changed.emit()

    def _rebuild_step_rows(self) -> None:
        while self._steps_layout.count():
            item = self._steps_layout.takeAt(0)
            widget = item.widget()
            if widget is not None:
                widget.deleteLater()
        self._step_rows.clear()
        spec = self.selected_scenario_spec
        for idx, stage in enumerate(spec.stages[:-1]):
            row = _ProtocolStepRow(idx, stage, self._steps_wrap)
            self._steps_layout.addWidget(row)
            self._step_rows.append(row)

    def _on_trial_changed(self, _value: int) -> None:
        self._refresh_preview()
        self.metadata_changed.emit()

    def _suggest_trial(self) -> None:
        meta = self.current_metadata()
        if meta is None:
            self._refresh_preview()
            return
        try:
            nxt = suggest_next_trial(meta)
            self._spin_trial.blockSignals(True)
            self._spin_trial.setValue(nxt)
            self._spin_trial.blockSignals(False)
        except ValueError:
            pass
        self._refresh_preview()

    def _refresh_preview(self) -> None:
        meta = self.current_metadata()
        if meta is None:
            self._lbl_file_preview.setText("请先登记受试者")
            self._lbl_file_preview.setToolTip("")
            return
        try:
            paths = build_recording_paths(meta)
        except ValueError:
            self._lbl_file_preview.setText("--")
            self._lbl_file_preview.setToolTip("")
            return
        self._lbl_file_preview.setText(paths.raw_path.name)
        self._lbl_file_preview.setToolTip(str(paths.raw_path))

    def _update_selected_scenario_badge(self) -> None:
        spec = self.selected_scenario_spec
        cnt = self._completion_counts.get(spec.token, 0)
        if cnt > 0:
            self._lbl_scenario_badge.setText(f"✓ {cnt}次")
            self._lbl_scenario_badge.setProperty("done", True)
        else:
            self._lbl_scenario_badge.setText("未采" if spec.core_required else "试采")
            self._lbl_scenario_badge.setProperty("done", False)
        self._repolish(self._lbl_scenario_badge)

    def _refresh_completion_counts(self) -> None:
        if self._active_subject is None:
            counts = {spec.token: 0 for spec in SPORT_HR_SCENARIO_SPECS}
        else:
            counts = count_completed_scenarios(
                self._save_root, self._active_subject.initials, self._record_date
            )
        self._completion_counts = counts
        core_done = 0
        tooltip_lines: list[str] = []
        for idx, spec in enumerate(SPORT_HR_SCENARIO_SPECS):
            cnt = counts.get(spec.token, 0)
            if spec.core_required and cnt > 0:
                core_done += 1
            self._combo_scenario.setItemText(idx, self._format_scenario_item(spec, cnt))
            status_txt = f"✓ {cnt}次" if cnt > 0 else ("未采" if spec.core_required else "试采")
            tooltip_lines.append(f"{spec.short_title}：{status_txt}")
        self._lbl_progress_pill.setText(f"{core_done}/4 核心完成")
        self._lbl_progress_pill.setToolTip("\n".join(tooltip_lines))
        self._lbl_progress_pill.setProperty("complete", core_done >= 4)
        self._repolish(self._lbl_progress_pill)
        self._update_selected_scenario_badge()

    def _compute_progress_percent(self, elapsed_stage: float = 0.0) -> int:
        spec = self.selected_scenario_spec
        total = spec.marker_count
        phases = max(1, len(spec.stages) - 1)
        if not self._recording or self._marker_step <= 0:
            return 0
        if self._marker_step >= total:
            return 100
        active_idx = self._marker_step - 1
        cur = spec.stages[active_idx]
        if cur.target_seconds > 0:
            frac = min(max(elapsed_stage, 0.0) / cur.target_seconds, 1.0)
        else:
            frac = 0.5
        pct = int(round(((active_idx + frac) / phases) * 100.0))
        return max(1, min(99, pct))

    def _set_progress_visual(self, pct: int) -> None:
        complete = pct >= 100
        self._progress_bar.setValue(pct)
        self._progress_bar.setProperty("complete", complete)
        self._repolish(self._progress_bar)
        self._lbl_protocol_pct.setText(f"{pct}%")
        self._lbl_protocol_pct.setProperty("complete", complete)
        self._repolish(self._lbl_protocol_pct)

    def _refresh_protocol_view(self) -> None:
        spec = self.selected_scenario_spec
        total = spec.marker_count
        phases = len(self._step_rows)
        self._lbl_marker_progress.setText(f"{self._marker_step} / {total}")

        if not self._recording:
            self._lbl_protocol_summary.setText(
                f"{spec.short_title} · 共 {phases} 阶段 · {spec.duration_hint}"
            )
            self._set_progress_visual(0)
            for row in self._step_rows:
                row.set_step_state("pending")
            self._btn_guided_marker.setEnabled(False)
            self._btn_guided_marker.setText(f"开始录制后启用打标（共 {total} 标）")
            return

        self._btn_guided_marker.setEnabled(True)
        elapsed_stage = (
            max(0.0, time.monotonic() - self._stage_start_mono)
            if self._stage_start_mono is not None
            else 0.0
        )

        if self._marker_step == 0:
            self._lbl_protocol_summary.setText("已开始录制 · 点击打标 #1 进入首阶段")
            self._set_progress_visual(0)
            for row in self._step_rows:
                row.set_step_state("pending")
            self._btn_guided_marker.setText(f"打标 #1 · {spec.stages[0].marker_note}")
        elif self._marker_step < total:
            active_idx = self._marker_step - 1
            cur = spec.stages[active_idx]
            nxt = spec.stages[self._marker_step]
            self._lbl_protocol_summary.setText(
                f"进行中 {active_idx + 1}/{phases} · {_short_stage_name(cur)}"
            )
            self._set_progress_visual(self._compute_progress_percent(elapsed_stage))
            for idx, row in enumerate(self._step_rows):
                if idx < active_idx:
                    row.set_step_state("done", elapsed_seconds=self._completed_stage_durations.get(idx))
                elif idx == active_idx:
                    row.set_step_state("active", elapsed_seconds=elapsed_stage)
                else:
                    row.set_step_state("pending")
            self._btn_guided_marker.setText(f"打标 #{self._marker_step + 1} · {nxt.marker_note}")
        else:
            self._lbl_protocol_summary.setText(f"全部 {phases} 个阶段已完成 · 可停止录制")
            self._set_progress_visual(100)
            for idx, row in enumerate(self._step_rows):
                row.set_step_state("done", elapsed_seconds=self._completed_stage_durations.get(idx))
            self._btn_guided_marker.setText(f"补充打标 #{self._marker_step + 1}")

    def _refresh_recording_clock(self) -> None:
        if not self._recording or self._rec_start_mono is None:
            self._lbl_rec_clock.setText("00:00")
            self._lbl_rec_clock.setProperty("recording", False)
            self._repolish(self._lbl_rec_clock)
            return
        now = time.monotonic()
        self._lbl_rec_clock.setText(_fmt_mmss(now - self._rec_start_mono))
        self._lbl_rec_clock.setProperty("recording", True)
        self._repolish(self._lbl_rec_clock)

        spec = self.selected_scenario_spec
        if 0 < self._marker_step < spec.marker_count and self._stage_start_mono is not None:
            active_idx = self._marker_step - 1
            elapsed_stage = max(0.0, now - self._stage_start_mono)
            if 0 <= active_idx < len(self._step_rows):
                self._step_rows[active_idx].set_step_state("active", elapsed_seconds=elapsed_stage)
            self._set_progress_visual(self._compute_progress_percent(elapsed_stage))

    @staticmethod
    def _repolish(widget: QWidget) -> None:
        widget.style().unpolish(widget)
        widget.style().polish(widget)
