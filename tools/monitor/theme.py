"""Centralized Dark / Light theme tokens and QSS builders for PPG Monitor & Workbench."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

_ASSETS_DIR = Path(__file__).resolve().parent / "assets"


@dataclass(frozen=True)
class ThemePalette:
    name: str
    # Base surfaces
    bg: str
    surface: str
    card: str
    card_alt: str
    input_bg: str
    border: str
    border_strong: str
    divider: str
    # Text
    text: str
    text_strong: str
    text_dim: str
    text_muted: str
    # Accents & semantic colors
    primary: str
    primary_hover: str
    accent_light: str
    green: str
    green_bg: str
    green_border: str
    orange: str
    orange_bg: str
    orange_border: str
    red: str
    red_hover: str
    red_bg: str
    red_border: str
    blue: str
    magenta: str
    purple: str
    purple_bg: str
    purple_hover: str
    purple_text: str
    purple_border: str
    polar: str
    # Tabs & corner buttons
    tab_bar_bg: str
    tab_bg: str
    tab_hover_bg: str
    tab_border: str
    tab_selected_bg: str
    tab_selected_border: str
    # Secondary / ghost buttons
    sec_bg: str
    sec_hover: str
    sec_border: str
    sec_hover_border: str
    disabled_bg: str
    disabled_text: str
    disabled_border: str
    # Dropdown popup
    combo_popup_bg: str
    combo_popup_text: str
    combo_popup_border: str
    combo_popup_sel_bg: str
    combo_popup_sel_text: str
    # Status bar & scrollbars
    statusbar_bg: str
    statusbar_border: str
    scroll_handle: str
    scroll_handle_hover: str
    # Plots (PyQtGraph)
    plot_bg: str
    plot_border: str
    plot_axis: str
    plot_tick: str
    plot_title: str
    plot_grid_alpha: float
    plot_pen_width: float
    pen_ppg_green: str
    pen_ppg_red: str
    pen_ppg_ir: str
    pen_ut1: str
    pen_ut2: str
    pen_uc1: str
    pen_uc2: str
    pen_x: str
    pen_y: str
    pen_z: str
    # Badges & pills
    pill_info_text: str
    pill_info_bg: str
    pill_info_border: str
    pill_sport_text: str
    pill_sport_bg: str
    pill_sport_border: str
    # Sidebar protocol timeline
    step_bg: str
    step_border: str
    step_active_bg: str
    step_active_border: str
    step_done_bg: str
    step_done_border: str
    step_num_bg: str
    step_num_text: str
    progress_track: str
    # Polar H10 states
    polar_box_bg: str
    polar_box_border: str
    polar_box_alert_border: str
    polar_alert_bg: str
    polar_alert_text: str
    polar_sim_bg: str
    polar_sim_border: str
    polar_ready_bg: str
    polar_ready_border: str
    polar_wait_border: str
    polar_armed_border: str
    polar_dot_idle: str
    polar_unit_active: str
    polar_rr_active: str
    # Firmware & logs
    fw_group_title: str
    fw_summary_bg: str
    fw_summary_text: str
    fw_summary_border: str
    fw_flash_bg: str
    fw_flash_border: str
    fw_flash_hover: str
    log_bg: str
    log_text: str
    log_border: str
    table_header_bg: str
    table_grid: str
    check_pass: str
    check_fail: str
    check_warn: str
    check_skip: str


DARK_THEME = ThemePalette(
    name="dark",
    bg="#0B121B",
    surface="#121C29",
    card="#162231",
    card_alt="#14202E",
    input_bg="#0C141F",
    border="#25374C",
    border_strong="#36506B",
    divider="#25374C",
    text="#E6EEF7",
    text_strong="#FFFFFF",
    text_dim="#8FA3B8",
    text_muted="#5C7085",
    primary="#0891B2",
    primary_hover="#0EA5C9",
    accent_light="#38BDF8",
    green="#22C55E",
    green_bg="#0E291F",
    green_border="#1E5A42",
    orange="#F59E0B",
    orange_bg="#2B1F0F",
    orange_border="#6B4916",
    red="#EF4444",
    red_hover="#DC2626",
    red_bg="#331320",
    red_border="#9F1239",
    blue="#3B82F6",
    magenta="#D946EF",
    purple="#7E57C2",
    purple_bg="#4C3375",
    purple_hover="#5E3F91",
    purple_text="#F5EEFF",
    purple_border="#51377D",
    polar="#FB7185",
    tab_bar_bg="#0E1722",
    tab_bg="#14202E",
    tab_hover_bg="#1A2A3B",
    tab_border="#223244",
    tab_selected_bg="#0891B2",
    tab_selected_border="#22D3EE",
    sec_bg="#1B2A39",
    sec_hover="#24374B",
    sec_border="#2E4257",
    sec_hover_border="#3D5A76",
    disabled_bg="#16202C",
    disabled_text="#55687C",
    disabled_border="#1E2C3B",
    combo_popup_bg="#1B2A39",
    combo_popup_text="#E4EDF5",
    combo_popup_border="#466278",
    combo_popup_sel_bg="#24566C",
    combo_popup_sel_text="#FFFFFF",
    statusbar_bg="#080E16",
    statusbar_border="#1E2E40",
    scroll_handle="#2A3F57",
    scroll_handle_hover="#3B5878",
    plot_bg="#111B27",
    plot_border="#25374C",
    plot_axis="#364B63",
    plot_tick="#8CA1B8",
    plot_title="#8FA3B8",
    plot_grid_alpha=0.10,
    plot_pen_width=1.6,
    pen_ppg_green="#22C55E",
    pen_ppg_red="#EF4444",
    pen_ppg_ir="#3B82F6",
    pen_ut1="#F59E0B",
    pen_ut2="#D946EF",
    pen_uc1="#EF4444",
    pen_uc2="#3B82F6",
    pen_x="#EF4444",
    pen_y="#22C55E",
    pen_z="#3B82F6",
    pill_info_text="#7DD3FC",
    pill_info_bg="#132B3D",
    pill_info_border="#1F4A66",
    pill_sport_text="#6EE7B7",
    pill_sport_bg="#0E2B25",
    pill_sport_border="#1E6354",
    step_bg="#0E1722",
    step_border="#223447",
    step_active_bg="#133246",
    step_active_border="#38BDF8",
    step_done_bg="#0E241C",
    step_done_border="#1D4F3B",
    step_num_bg="#1C2C3D",
    step_num_text="#8FA3B8",
    progress_track="#0C141F",
    polar_box_bg="#0E1722",
    polar_box_border="#24364B",
    polar_box_alert_border="#7F1D1D",
    polar_alert_bg="#28141C",
    polar_alert_text="#FCA5A5",
    polar_sim_bg="#142230",
    polar_sim_border="#0E7490",
    polar_ready_bg="#142331",
    polar_ready_border="#1F6F78",
    polar_wait_border="#854D0E",
    polar_armed_border="#39526B",
    polar_dot_idle="#52667A",
    polar_unit_active="#CBD5E1",
    polar_rr_active="#94A3B8",
    fw_group_title="#9EC5DF",
    fw_summary_bg="#152C3A",
    fw_summary_text="#BCE6ED",
    fw_summary_border="#50B1C5",
    fw_flash_bg="#237F9B",
    fw_flash_border="#5BBAD2",
    fw_flash_hover="#2C96B4",
    log_bg="#0B1520",
    log_text="#B6CBDC",
    log_border="#25374C",
    table_header_bg="#162231",
    table_grid="#25374C",
    check_pass="#34D399",
    check_fail="#F87171",
    check_warn="#FBBF24",
    check_skip="#9BAFC3",
)


LIGHT_THEME = ThemePalette(
    name="light",
    bg="#F1F5F9",
    surface="#FFFFFF",
    card="#FFFFFF",
    card_alt="#FFFFFF",
    input_bg="#F8FAFC",
    border="#CBD5E1",
    border_strong="#94A3B8",
    divider="#CBD5E1",
    text="#0F172A",
    text_strong="#020617",
    text_dim="#475569",
    text_muted="#94A3B8",
    primary="#0284C7",
    primary_hover="#0369A1",
    accent_light="#0284C7",
    green="#15803D",
    green_bg="#DCFCE7",
    green_border="#86EFAC",
    orange="#B45309",
    orange_bg="#FEF3C7",
    orange_border="#FCD34D",
    red="#DC2626",
    red_hover="#B91C1C",
    red_bg="#FEE2E2",
    red_border="#FCA5A5",
    blue="#2563EB",
    magenta="#A21CAF",
    purple="#6D28D9",
    purple_bg="#7C3AED",
    purple_hover="#6D28D9",
    purple_text="#FFFFFF",
    purple_border="#C4B5FD",
    polar="#E11D48",
    tab_bar_bg="#E2E8F0",
    tab_bg="#EDF2F7",
    tab_hover_bg="#FFFFFF",
    tab_border="#CBD5E1",
    tab_selected_bg="#0284C7",
    tab_selected_border="#0369A1",
    sec_bg="#F1F5F9",
    sec_hover="#E2E8F0",
    sec_border="#CBD5E1",
    sec_hover_border="#94A3B8",
    disabled_bg="#F1F5F9",
    disabled_text="#94A3B8",
    disabled_border="#E2E8F0",
    combo_popup_bg="#FFFFFF",
    combo_popup_text="#0F172A",
    combo_popup_border="#94A3B8",
    combo_popup_sel_bg="#0284C7",
    combo_popup_sel_text="#FFFFFF",
    statusbar_bg="#E2E8F0",
    statusbar_border="#CBD5E1",
    scroll_handle="#CBD5E1",
    scroll_handle_hover="#94A3B8",
    plot_bg="#FFFFFF",
    plot_border="#CBD5E1",
    plot_axis="#94A3B8",
    plot_tick="#475569",
    plot_title="#334155",
    plot_grid_alpha=0.18,
    plot_pen_width=1.8,
    pen_ppg_green="#16A34A",
    pen_ppg_red="#DC2626",
    pen_ppg_ir="#2563EB",
    pen_ut1="#D97706",
    pen_ut2="#A21CAF",
    pen_uc1="#DC2626",
    pen_uc2="#2563EB",
    pen_x="#DC2626",
    pen_y="#16A34A",
    pen_z="#2563EB",
    pill_info_text="#0369A1",
    pill_info_bg="#E0F2FE",
    pill_info_border="#7DD3FC",
    pill_sport_text="#15803D",
    pill_sport_bg="#DCFCE7",
    pill_sport_border="#86EFAC",
    step_bg="#F8FAFC",
    step_border="#E2E8F0",
    step_active_bg="#E0F2FE",
    step_active_border="#0284C7",
    step_done_bg="#F0FDF4",
    step_done_border="#86EFAC",
    step_num_bg="#E2E8F0",
    step_num_text="#475569",
    progress_track="#E2E8F0",
    polar_box_bg="#F8FAFC",
    polar_box_border="#CBD5E1",
    polar_box_alert_border="#FCA5A5",
    polar_alert_bg="#FEF2F2",
    polar_alert_text="#B91C1C",
    polar_sim_bg="#F0F9FF",
    polar_sim_border="#38BDF8",
    polar_ready_bg="#F0FDF4",
    polar_ready_border="#4ADE80",
    polar_wait_border="#F59E0B",
    polar_armed_border="#7DD3FC",
    polar_dot_idle="#94A3B8",
    polar_unit_active="#334155",
    polar_rr_active="#475569",
    fw_group_title="#0369A1",
    fw_summary_bg="#ECFEFF",
    fw_summary_text="#155E75",
    fw_summary_border="#0891B2",
    fw_flash_bg="#0284C7",
    fw_flash_border="#0369A1",
    fw_flash_hover="#0369A1",
    log_bg="#F8FAFC",
    log_text="#1E293B",
    log_border="#CBD5E1",
    table_header_bg="#F1F5F9",
    table_grid="#E2E8F0",
    check_pass="#15803D",
    check_fail="#DC2626",
    check_warn="#B45309",
    check_skip="#64748B",
)

THEMES: dict[str, ThemePalette] = {
    "dark": DARK_THEME,
    "light": LIGHT_THEME,
}


def get_theme(name: str = "dark") -> ThemePalette:
    return THEMES.get(name, DARK_THEME)


def combo_popup_qss(t: ThemePalette) -> str:
    arrow_file = "chevron_down_light.svg" if t.name == "light" else "chevron_down_dark.svg"
    arrow_url = (_ASSETS_DIR / arrow_file).as_posix()
    return (
        f"QComboBox::drop-down {{ subcontrol-origin: padding; subcontrol-position: top right; width: 22px; border: none; }}\n"
        f"QComboBox::down-arrow {{ image: url({arrow_url}); width: 10px; height: 6px; }}\n"
        f"QComboBox QAbstractItemView {{ background: {t.combo_popup_bg}; color: {t.combo_popup_text};\n"
        f"    border: 1px solid {t.combo_popup_border}; padding: 4px;\n"
        f"    selection-background-color: {t.combo_popup_sel_bg}; selection-color: {t.combo_popup_sel_text};\n"
        f"    outline: none; }}\n"
        f"QComboBox QAbstractItemView::item {{ min-height: 26px; padding: 4px 10px; }}\n"
        f"QComboBox QAbstractItemView::item:selected {{ background: {t.combo_popup_sel_bg}; color: {t.combo_popup_sel_text}; }}\n"
    )


def app_qss(t: ThemePalette) -> str:
    return f"""
QMainWindow, QWidget {{
    background-color: {t.bg};
    color: {t.text};
    font-size: 10pt;
}}
QFrame#card {{
    background-color: {t.card};
    border: 1px solid {t.border};
    border-radius: 10px;
}}
QLabel {{
    color: {t.text};
}}
QPushButton {{
    background-color: {t.primary};
    color: white;
    border: none;
    border-radius: 6px;
    padding: 6px 14px;
    font-size: 10pt;
    font-weight: 500;
}}
QPushButton:hover {{
    background-color: {t.primary_hover};
}}
QPushButton:disabled {{
    background-color: {t.disabled_bg};
    color: {t.disabled_text};
}}
QPushButton#btn_disconnect {{
    background-color: {t.red};
}}
QPushButton#btn_disconnect:hover {{
    background-color: {t.red_hover};
}}
QComboBox {{
    background-color: {t.surface};
    color: {t.text};
    border: 1px solid {t.border};
    border-radius: 6px;
    padding: 5px 10px;
    min-width: 110px;
}}
QComboBox:hover {{
    border-color: {t.border_strong};
}}
QComboBox::drop-down {{
    border: none;
}}
QLineEdit, QSpinBox, QDoubleSpinBox, QDateEdit {{
    background-color: {t.surface};
    color: {t.text};
    border: 1px solid {t.sec_border};
    border-radius: 6px;
    padding: 5px 10px;
}}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QDateEdit:focus {{
    border-color: {t.accent_light};
}}
QPlainTextEdit {{
    background-color: {t.log_bg};
    color: {t.log_text};
    border: 1px solid {t.log_border};
    border-radius: 6px;
}}
QStatusBar {{
    background-color: {t.statusbar_bg};
    color: {t.text_dim};
    font-size: 11px;
    border-top: 1px solid {t.statusbar_border};
}}
QProgressBar {{
    background-color: {t.card};
    border: none;
    border-radius: 4px;
    text-align: center;
    color: {t.text};
    font-size: 11px;
    min-height: 18px;
    max-height: 18px;
}}
QProgressBar::chunk {{
    background-color: {t.primary};
    border-radius: 4px;
}}
QPushButton#btn_panel_switch {{
    background-color: {t.card};
    color: {t.text_dim};
    border: 1px solid {t.border};
    border-radius: 6px;
    padding: 6px 20px;
    font-size: 10pt;
    font-weight: 500;
    min-width: 70px;
}}
QPushButton#btn_panel_switch:checked {{
    background-color: {t.primary};
    color: white;
    border: 1px solid {t.primary};
}}
QPushButton#btn_panel_switch:hover {{
    background-color: {t.primary_hover};
}}
QScrollBar:vertical {{
    background: {t.bg};
    width: 9px;
    margin: 2px;
    border: none;
}}
QScrollBar::handle:vertical {{
    background: {t.scroll_handle};
    border-radius: 4px;
    min-height: 28px;
}}
QScrollBar::handle:vertical:hover {{
    background: {t.scroll_handle_hover};
}}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical,
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical {{
    background: none;
    height: 0px;
}}
QScrollBar:horizontal {{
    background: {t.bg};
    height: 9px;
    margin: 2px;
    border: none;
}}
QScrollBar::handle:horizontal {{
    background: {t.scroll_handle};
    border-radius: 4px;
    min-width: 28px;
}}
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal,
QScrollBar::add-page:horizontal, QScrollBar::sub-page:horizontal {{
    background: none;
    width: 0px;
}}
""" + combo_popup_qss(t)


def workbench_qss(t: ThemePalette) -> str:
    return app_qss(t) + f"""
QTabWidget::pane {{ border: none; background: {t.bg}; }}
QTabWidget::tab-bar {{ left: 10px; }}
QTabBar {{ background: {t.tab_bar_bg}; }}
QTabBar::tab {{
    background: {t.tab_bg};
    color: {t.text_dim};
    border: 1px solid {t.tab_border};
    border-bottom: none;
    border-top-left-radius: 7px;
    border-top-right-radius: 7px;
    padding: 7px 22px;
    margin: 4px 3px 0 0;
    font-weight: 500;
}}
QTabBar::tab:hover {{ color: {t.text_strong}; background: {t.tab_hover_bg}; }}
QTabBar::tab:selected {{
    background: {t.tab_selected_bg};
    color: #FFFFFF;
    border-color: {t.tab_selected_border};
    font-weight: 600;
}}
QGroupBox {{ border: 1px solid {t.border}; border-radius: 10px; margin-top: 12px; padding: 18px; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 14px; }}
"""


def toolbar_qss(t: ThemePalette) -> str:
    rec_bg = "#E11D48"
    rec_hover = "#F43F5E" if t.name == "dark" else "#BE123C"
    rec_active_bg = "#9F1239"
    rec_active_border = "#FDA4AF" if t.name == "dark" else "#881337"
    return f"""
QFrame#toolbar {{
    background: {t.surface};
    border: 1px solid {t.border};
    border-radius: 10px;
}}
QFrame#toolbar QLabel {{ background: transparent; }}
QFrame#toolbarDivider {{
    background: {t.divider};
    border: none;
}}
QPushButton {{
    font-size: 9.5pt;
    font-weight: 500;
    padding: 0 9px;
    border-radius: 6px;
}}
QPushButton[secondary="true"] {{
    background: {t.sec_bg};
    color: {t.text};
    border: 1px solid {t.sec_border};
}}
QPushButton[secondary="true"]:hover {{
    background: {t.sec_hover};
    border-color: {t.sec_hover_border};
}}
QPushButton:disabled {{
    background: {t.disabled_bg};
    color: {t.disabled_text};
    border: 1px solid {t.disabled_border};
}}
QPushButton#btn_marker[recording="true"] {{
    background: {t.purple_bg};
    color: {t.purple_text};
    border: 1px solid {t.purple};
}}
QPushButton#btn_marker[recording="true"]:hover {{
    background: {t.purple_hover};
}}
QPushButton#btn_record {{
    background: {rec_bg};
    color: white;
    font-weight: 600;
}}
QPushButton#btn_record:hover {{ background: {rec_hover}; }}
QPushButton#btn_record[recording="true"] {{
    background: {rec_active_bg};
    border: 1px solid {rec_active_border};
}}
QComboBox {{
    font-size: 9.5pt;
    padding: 0 10px;
    background: {t.input_bg};
    color: {t.text};
    border: 1px solid {t.sec_border};
}}
QComboBox#captureLink {{ min-width: 88px; padding: 0 8px; }}
""" + combo_popup_qss(t)


def firmware_panel_qss(t: ThemePalette) -> str:
    return f"""
QWidget#firmwarePage {{ background: {t.bg}; color: {t.text}; }}
QGroupBox {{
    background: {t.surface};
    border: 1px solid {t.border};
    border-radius: 10px;
    margin-top: 12px;
    padding: 18px 16px 12px;
    font-weight: 600;
    color: {t.text};
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    left: 16px;
    padding: 0 6px;
    color: {t.fw_group_title};
    background: transparent;
}}
QGroupBox QLabel, QWidget#firmwareContent QLabel {{
    background: transparent;
    color: {t.text};
}}
QComboBox {{
    background: {t.input_bg if t.name == 'light' else t.sec_bg};
    border: 1px solid {t.sec_border};
    border-radius: 6px;
    padding: 6px 10px;
    color: {t.text};
}}
QComboBox:focus {{ border-color: {t.accent_light}; }}
QPushButton {{
    background: {t.sec_bg};
    border: 1px solid {t.sec_border};
    border-radius: 6px;
    padding: 7px 13px;
    color: {t.text};
}}
QPushButton:hover {{
    background: {t.sec_hover};
    border-color: {t.accent_light};
}}
QPushButton:disabled {{
    background: {t.disabled_bg};
    color: {t.disabled_text};
    border-color: {t.disabled_border};
}}
QToolButton {{
    color: {t.pill_info_text};
    padding: 8px 2px;
    border: none;
    text-align: left;
    background: transparent;
}}
QCheckBox {{
    color: {t.text};
    spacing: 8px;
    background: transparent;
}}
QTableWidget {{
    background: {t.card};
    color: {t.text};
    gridline-color: {t.table_grid};
    border: 1px solid {t.border};
    border-radius: 6px;
}}
QHeaderView::section {{
    background: {t.table_header_bg};
    color: {t.text_dim};
    border: none;
    border-bottom: 1px solid {t.border};
    border-right: 1px solid {t.table_grid};
    padding: 5px 8px;
    font-weight: 600;
}}
""" + combo_popup_qss(t)


def sidebar_qss(t: ThemePalette) -> str:
    seg_checked_bg = "#174359" if t.name == "dark" else "#E0F2FE"
    seg_checked_text = "#FFFFFF" if t.name == "dark" else "#0369A1"
    code_text = "#C4B5FD" if t.name == "dark" else "#6D28D9"
    code_bg = "#241A3D" if t.name == "dark" else "#EDE9FE"
    code_border = "#4C367A" if t.name == "dark" else "#C4B5FD"
    marker_pill_text = "#D8B4FE" if t.name == "dark" else "#6D28D9"
    marker_pill_bg = "#271B3E" if t.name == "dark" else "#EDE9FE"
    marker_pill_border = "#51377D" if t.name == "dark" else "#C4B5FD"
    clock_rec_text = "#FDA4AF" if t.name == "dark" else "#BE123C"
    return f"""
QFrame#sportHrSidebar {{
    background: transparent;
    border: none;
}}
QWidget#sidebarBody {{
    background: transparent;
}}
QFrame#sideCard {{
    background: {t.card_alt};
    border: 1px solid {t.border};
    border-radius: 10px;
}}
QFrame#sideCard QLabel, QWidget#transparentWrap {{
    background: transparent;
}}
QLabel#cardTitle {{
    color: {t.text_strong};
    font-size: 10pt;
    font-weight: 600;
}}
QLabel#fieldLabel {{
    color: {t.text_dim};
    font-size: 8.5pt;
}}
QLabel#statusPill {{
    color: {t.orange};
    background: {t.orange_bg};
    border: 1px solid {t.orange_border};
    border-radius: 9px;
    padding: 1px 8px;
    font-size: 8pt;
    font-weight: 600;
}}
QLabel#statusPill[registered="true"] {{
    color: {t.green};
    background: {t.green_bg};
    border: 1px solid {t.green_border};
}}
QLabel#progressPill {{
    color: {t.pill_info_text};
    background: {t.pill_info_bg};
    border: 1px solid {t.pill_info_border};
    border-radius: 9px;
    padding: 1px 8px;
    font-size: 8pt;
    font-weight: 600;
}}
QLabel#progressPill[complete="true"] {{
    color: {t.green};
    background: {t.green_bg};
    border: 1px solid {t.green_border};
}}
QLabel#subjNameBig {{
    color: {t.text_strong};
    font-size: 12.5pt;
    font-weight: 700;
}}
QLabel#initialsPill {{
    color: {t.pill_info_text};
    background: {t.pill_info_bg};
    border: 1px solid {t.pill_info_border};
    border-radius: 5px;
    padding: 1px 6px;
    font-size: 8.5pt;
    font-weight: 700;
}}
QLabel#codePill {{
    color: {code_text};
    background: {code_bg};
    border: 1px solid {code_border};
    border-radius: 5px;
    padding: 1px 6px;
    font-size: 8.5pt;
    font-weight: 600;
}}
QLabel#subjMetrics {{
    color: {t.text_dim};
    font-size: 9pt;
}}
QLabel#ageWarnPill {{
    color: {t.orange};
    background: {t.orange_bg};
    border: 1px solid {t.orange_border};
    border-radius: 4px;
    padding: 0px 4px;
    font-size: 7.5pt;
    font-weight: 600;
}}
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {{
    background: {t.input_bg};
    color: {t.text};
    border: 1px solid {t.sec_border};
    border-radius: 6px;
    padding: 2px 8px;
    font-size: 9.5pt;
    min-width: 0px;
}}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {{
    border-color: {t.accent_light};
}}
QComboBox#scenarioCombo {{
    font-weight: 600;
    padding: 3px 10px;
}}
QPushButton[seg="true"] {{
    background: {t.input_bg};
    color: {t.text_dim};
    border: 1px solid {t.sec_border};
    border-radius: 6px;
    padding: 0px;
    font-weight: 500;
}}
QPushButton[seg="true"]:checked {{
    background: {seg_checked_bg};
    color: {seg_checked_text};
    border: 1px solid {t.accent_light};
    font-weight: 600;
}}
QPushButton[ghost="true"] {{
    background: {t.sec_bg};
    color: {t.text};
    border: 1px solid {t.sec_border};
    border-radius: 6px;
    padding: 0 10px;
    font-size: 9pt;
}}
QPushButton[ghost="true"]:hover {{
    background: {t.sec_hover};
    border-color: {t.sec_hover_border};
}}
QPushButton[ghost="true"]:disabled {{
    background: {t.disabled_bg};
    color: {t.disabled_text};
    border-color: {t.disabled_border};
}}
QPushButton#btnConfirmSubject {{
    background: {t.primary};
    color: #FFFFFF;
    border: none;
    border-radius: 6px;
    font-size: 9.5pt;
    font-weight: 600;
}}
QPushButton#btnConfirmSubject:hover {{
    background: {t.primary_hover};
}}
QLabel#scenBadge {{
    color: {t.text_dim};
    background: {t.sec_bg};
    border: 1px solid {t.sec_border};
    border-radius: 8px;
    padding: 2px 8px;
    font-size: 8pt;
    font-weight: 600;
}}
QLabel#scenBadge[done="true"] {{
    color: {t.green};
    background: {t.green_bg};
    border: 1px solid {t.green_border};
}}
QLabel#filePreview {{
    color: {t.accent_light};
    font-size: 8.5pt;
    font-weight: 600;
}}
QLabel#markerPill {{
    color: {marker_pill_text};
    background: {marker_pill_bg};
    border: 1px solid {marker_pill_border};
    border-radius: 8px;
    padding: 1px 7px;
    font-size: 8pt;
    font-weight: 600;
}}
QLabel#clockPill {{
    color: {t.text_dim};
    background: {t.input_bg};
    border: 1px solid {t.border};
    border-radius: 8px;
    padding: 1px 7px;
    font-size: 8.5pt;
    font-weight: 600;
}}
QLabel#clockPill[recording="true"] {{
    color: {clock_rec_text};
    background: {t.red_bg};
    border: 1px solid {t.red_border};
}}
QLabel#protocolSummary {{
    color: {t.text};
    font-size: 9pt;
    font-weight: 600;
}}
QLabel#protocolPct {{
    color: {t.accent_light};
    font-size: 8.5pt;
    font-weight: 700;
}}
QLabel#protocolPct[complete="true"] {{
    color: {t.green};
}}
QProgressBar#protocolProgress {{
    background-color: {t.progress_track};
    border: 1px solid {t.border};
    border-radius: 4px;
    min-height: 8px;
    max-height: 8px;
}}
QProgressBar#protocolProgress::chunk {{
    background-color: {t.primary};
    border-radius: 3px;
}}
QProgressBar#protocolProgress[complete="true"]::chunk {{
    background-color: {t.green};
}}
QFrame#protocolStepRow {{
    background: {t.step_bg};
    border: 1px solid {t.step_border};
    border-radius: 7px;
}}
QFrame#protocolStepRow[state="active"] {{
    background: {t.step_active_bg};
    border: 1px solid {t.step_active_border};
    border-left: 3px solid {t.step_active_border};
}}
QFrame#protocolStepRow[state="done"] {{
    background: {t.step_done_bg};
    border: 1px solid {t.step_done_border};
}}
QLabel#stepBadge {{
    background: {t.step_num_bg};
    color: {t.step_num_text};
    border-radius: 9px;
    font-size: 8pt;
    font-weight: 700;
}}
QLabel#stepBadge[state="active"] {{
    background: {t.primary};
    color: #FFFFFF;
}}
QLabel#stepBadge[state="done"] {{
    background: {t.green};
    color: #FFFFFF;
}}
QLabel#stepName {{
    color: {t.text_dim};
    font-size: 9pt;
    font-weight: 500;
}}
QLabel#stepName[state="active"] {{
    color: {t.text_strong};
    font-weight: 700;
}}
QLabel#stepName[state="done"] {{
    color: {t.green};
    font-weight: 500;
}}
QLabel#stepMeta {{
    color: {t.text_dim};
    font-size: 8.5pt;
    font-weight: 600;
}}
QLabel#stepMeta[state="active"] {{
    color: {t.accent_light};
    font-weight: 700;
}}
QLabel#stepMeta[state="reached"] {{
    color: {t.green};
    font-weight: 700;
}}
QLabel#stepMeta[state="done"] {{
    color: {t.green};
    font-weight: 600;
}}
QPushButton#btnGuidedMarker {{
    background: {t.disabled_bg};
    color: {t.disabled_text};
    border: 1px solid {t.disabled_border};
    border-radius: 7px;
    font-size: 9.5pt;
    font-weight: 600;
    padding: 0 10px;
}}
QPushButton#btnGuidedMarker:enabled {{
    background: {t.purple_bg};
    color: {t.purple_text};
    border: 1px solid {t.purple};
}}
QPushButton#btnGuidedMarker:enabled:hover {{
    background: {t.purple_hover};
}}
""" + combo_popup_qss(t)
