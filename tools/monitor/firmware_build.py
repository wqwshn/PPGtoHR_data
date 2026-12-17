"""Validated build settings and argument lists for the desktop workbench."""
from __future__ import annotations

import json
import os
import shutil
from dataclasses import asdict, dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BUILD = ROOT / "build" / "desktop"
SETTINGS = ROOT / "config" / "firmware.json"
OPENOCD_CONFIG = ROOT / "tools" / "firmware" / "openocd-stlink.cfg"


@dataclass(frozen=True)
class FirmwareSettings:
    channel: int = 2
    ble_init: int = 0
    work_mode: int = 0
    swd_speed: int = 1000
    ble_rf_disabled: int = 0
    board_check: int = 0
    mimu_recovery: int = 1
    acquisition_debug: int = 0
    hotfilm_average: int = 0
    sport_hr: int = 0

    @property
    def profile(self) -> str:
        if self.board_check:
            return "board-check"
        if self.sport_hr == 2:
            return "sport-hr-wired"
        if self.sport_hr == 1:
            return "sport-hr"
        return "diagnostic" if self.acquisition_debug else "runtime"

    @property
    def build_dir(self) -> Path:
        return BUILD / self.profile

    def __post_init__(self):
        for name, allowed in {
            "channel": (0, 1, 2),
            "ble_init": (0, 1),
            "board_check": (0, 1),
            "mimu_recovery": (0, 1),
            "acquisition_debug": (0, 1),
            "hotfilm_average": (0, 1),
            "sport_hr": (0, 1, 2),
            "ble_rf_disabled": (0, 1, 2, 3, 4, 5, 6, 7, 8),
            "work_mode": (0, 1, 2),
            "swd_speed": (100, 400, 1000, 1800),
        }.items():
            value = getattr(self, name)
            if type(value) is not int or value not in allowed:
                raise ValueError(f"无效配置 {name}: {value}")
        if self.board_check and self.sport_hr:
            raise ValueError("运动心率专项与新板检查不可同时启用")
        if self.board_check and self.channel == 1:
            raise ValueError("新板检查仅支持 PPG2 或跳过 PPG")
        if self.sport_hr and self.channel != 2:
            raise ValueError("运动心率专项固定使用 PPG2 · IIC2")

    def summary(self) -> str:
        if self.board_check:
            ppg = "PPG2" if self.channel else "跳过 PPG"
            ble = "首次初始化（恢复出厂/项目配置）" if self.ble_init else "保留蓝牙配置"
            return (
                f"STM32L452CEU6 · 新板通信检查 · MIMU A/G / ADC / {ppg} · {ble} · "
                f"USB-TTL 115200 8N1 · 自动逐项检查并汇总 · SWD {self.swd_speed} kHz"
            )
        if self.sport_hr:
            wired = self.sport_hr == 2
            mode_tag = "运动心率专项（仅有线）" if wired else "运动心率专项（蓝牙无线）"
            ble_text = (
                "不使用蓝牙（PB13 保持硬件复位，仅有线接收）"
                if wired
                else "蓝牙正常运行（保留模块配置）"
            )
            return (
                f"STM32L452CEU6 · {mode_tag} · IIC2 · 仅绿光（800 sps/4×, 18-bit, LED3/4=0xFF） · "
                f"{ble_text} · 热膜原采集方式（2000 SPS 单次） · "
                f"MIMU 延时重试与后台恢复 · Raw 100 Hz · SWD {self.swd_speed} kHz"
            )
        channel = f"IIC{self.channel}" if self.channel else "不使用 PPG（双 IIC 关闭，PPG 填 0）"
        light_names = {
            0: "绿光 / 红光 / 红外",
            1: "红光 / 红外",
            2: "仅绿光（800 sps/4×, 18-bit, LED3/4=0xFF）",
        }
        light = light_names[self.work_mode] if self.channel else "光模式不生效"
        return (
            f"STM32L452CEU6 · {channel} · "
            f"蓝牙射频{('正常运行', '不使用（保持硬件复位，仅有线接收）', '自动三轮：连接30秒/复位30秒', '功率七段：+2.5/0/+2.5/-5/+2.5/-10/+2.5 dBm', '只读功率自检（不设置功率）', '只写功率七段（未读回验证）', '固定 -10 dBm（启动复位后只写一次）', '批量5帧/50ms，启动复位配置 +2.5 dBm（未读回）', '单帧100Hz，启动复位配置 +2.5 dBm（未读回）')[self.ble_rf_disabled]} · "
            f"蓝牙初始化{'开启' if self.ble_init else '关闭'} · "
            f"{light} · "
            f"热膜{'高速10点平均（4000 SPS，少点按实际平均）' if self.hotfilm_average else '原采集方式（2000 SPS 单次）'} · "
            f"MIMU {'延时重试与后台恢复' if self.mimu_recovery else '常规启动（单次检测）'} · "
            f"{'详细诊断开启' if self.acquisition_debug else '日常运行'} · Raw 100 Hz · SWD {self.swd_speed} kHz"
        )

    def cmake_args(self) -> list[str]:
        if self.board_check:
            settings = FirmwareSettings(
                channel=self.channel,
                ble_init=self.ble_init,
                swd_speed=self.swd_speed,
                mimu_recovery=0,
            )
        elif self.sport_hr:
            wired = self.sport_hr == 2
            settings = FirmwareSettings(
                channel=2,
                ble_init=0,
                work_mode=2,
                swd_speed=self.swd_speed,
                ble_rf_disabled=1 if wired else 0,
                mimu_recovery=1,
                acquisition_debug=0,
                hotfilm_average=0,
                sport_hr=2 if wired else 1,
            )
        else:
            settings = self
        return [
            "-S", str(ROOT), "-B", str(self.build_dir), "-G", "Ninja",
            "-DCMAKE_BUILD_TYPE=Debug", "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON",
            f"-DENABLE_BOARD_CHECK={self.board_check}",
            f"-DENABLE_MIMU_RECOVERY={settings.mimu_recovery}",
            f"-DENABLE_ACQUISITION_DEBUG={0 if (self.board_check or self.sport_hr) else self.acquisition_debug}",
            f"-DHOTFILM_FAST_AVERAGE={settings.hotfilm_average}",
            "-DPPG_SAMPLE_RATE=100", "-DENABLE_RAW_DATA_PACKET=1",
            f"-DPPG_DEFAULT_CHANNEL={settings.channel}",
            f"-DENABLE_BLE_CONFIG={0 if settings.ble_rf_disabled else settings.ble_init}",
            f"-DBLE_RF_DISABLED={int(settings.ble_rf_disabled == 1)}",
            f"-DBLE_RF_EXPERIMENT={int(settings.ble_rf_disabled == 2)}",
            f"-DBLE_POWER_EXPERIMENT={int(settings.ble_rf_disabled in (3, 4, 5))}",
            f"-DBLE_POWER_READ_ONLY={int(settings.ble_rf_disabled == 4)}",
            f"-DBLE_POWER_WRITE_ONLY={int(settings.ble_rf_disabled == 5)}",
            f"-DBLE_FIXED_MINUS10={int(settings.ble_rf_disabled == 6)}",
            f"-DBLE_BATCH5={int(settings.ble_rf_disabled == 7)}",
            f"-DBLE_SINGLE25={int(settings.ble_rf_disabled == 8)}",
            f"-DCURRENT_WORK_MODE={settings.work_mode}",
        ]

    def save(self, path: Path = SETTINGS):
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(".tmp")
        temporary.write_text(json.dumps(asdict(self), indent=2), encoding="utf-8")
        temporary.replace(path)

    @classmethod
    def load(cls, path: Path = SETTINGS):
        if not path.exists():
            return cls()
        return cls(**json.loads(path.read_text(encoding="utf-8")))


def tool_environment() -> dict[str, str]:
    env = dict(os.environ)
    runtime = ROOT
    if not (runtime / ".venv").exists():
        runtime = next((p for p in ROOT.parents if (p / ".venv" / "Scripts" / "python.exe").exists()), ROOT)
    bins = [runtime / ".venv" / "Scripts"]
    for pattern in ("xpack-arm-none-eabi-gcc-*/bin", "xpack-openocd-*/bin"):
        bins.extend(sorted((runtime / ".local-tools").glob(pattern), reverse=True))
    env["PATH"] = os.pathsep.join(str(p) for p in bins) + os.pathsep + env.get("PATH", "")
    env["PYTHONUTF8"] = "1"
    return env


def find_tools(env: dict[str, str]) -> dict[str, str]:
    tools = {}
    for name in ("cmake", "ninja", "arm-none-eabi-gcc", "openocd"):
        path = shutil.which(name, path=env["PATH"])
        if not path:
            raise FileNotFoundError(f"缺少 {name}，请查看 docs/统一工作台使用说明.md 的环境说明。")
        tools[name] = path
    return tools


def flash_args(settings: FirmwareSettings) -> list[str]:
    # Relative firmware path keeps OpenOCD's Tcl command independent of spaces in ROOT.
    return [
        "-f", str(OPENOCD_CONFIG),
        "-c", f"adapter speed {settings.swd_speed}",
        "-c", f"program {{{settings.build_dir.relative_to(ROOT).as_posix()}/L452CEU6.elf}} verify reset exit",
    ]
