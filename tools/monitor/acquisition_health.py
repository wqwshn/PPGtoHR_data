"""Shared observations for Raw acquisition. No serial I/O and no edits to samples."""
from __future__ import annotations

import csv
import json
import time
from collections import Counter, deque
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path

from protocol import HealthPacket, RawDataPacket, StatusPacket
from raw_quality import RawQualityStats


@dataclass(frozen=True)
class Check:
    level: str
    label: str
    detail: str = ""


FAULTS = {
    1: ("总线低电平", "检查 SCL、SDA 上拉及短路"),
    2: ("地址无应答", "检查 PPG 小板供电、排线与焊接"),
    3: ("寄存器无应答", "检查 IIC 信号与接触"),
    4: ("读地址无应答", "检查 IIC 信号与接触"),
    5: ("身份不符", "核对芯片型号和通信"),
    6: ("配置不符", "寄存器回读未通过"),
    7: ("无新样本", "FIFO 持续为空，正在尝试恢复"),
    8: ("数据异常", "检查 FIFO 溢出与通信质量"),
    9: ("写入无应答", "检查传感器通信及供电"),
}
MODES = ("三光路", "红光 / 红外", "仅绿光")
RESET_FLAGS = ("防火墙", "选项字节", "复位引脚", "上电 / 欠压", "软件", "独立看门狗", "窗口看门狗", "低功耗")
OK = Check("ok", "正常")
WAIT = Check("warn", "等待数据")
OFF = Check("off", "未启用")


def reset_reasons(flags: int) -> str:
    return "、".join(name for bit, name in enumerate(RESET_FLAGS, 24) if flags & (1 << bit)) or "未知"


class AcquisitionHealth:
    def __init__(self) -> None:
        self.frames: deque[RawDataPacket] = deque(maxlen=100)
        self.quality = RawQualityStats()
        self.status: StatusPacket | None = None
        self.info: HealthPacket | None = None
        self.started = time.monotonic()
        self.last_raw = self.last_status = self.last_info = None
        self.restarts = 0
        self.boot_messages = 0
        self.binding: bool | None = None
        self.invalid = self._baseline_invalid = 0
        self._baseline_received = self._baseline_missing = 0
        self.rates: dict[str, float] = {}
        self.delta: dict[str, int] = {}
        self.init_time = None
        self.init_message = ""
        self.boot_message = ""
        self.fault_delta: dict[str, int] = {}

    def observe_raw(self, packet: RawDataPacket) -> None:
        self.quality.observe(packet.sequence)
        if self.quality.latest_sequence_observation.accepted:
            self.last_raw = time.monotonic()
            self.frames.append(packet)

    def observe_info(self, info: HealthPacket) -> None:
        if self.info and self.info.uid != info.uid:
            self.__init__()
        if self.info:
            for field in ("ppg_errors", "adc_spi_errors", "imu_spi_errors", "adc_timeouts"):
                self.fault_delta[field] = max(0, getattr(info, field) - getattr(self.info, field))
        self.info = info
        self.last_info = time.monotonic()

    def observe_status(self, packet: StatusPacket) -> bool:
        previous = self.status
        self.rates.clear()
        self.delta.clear()
        restarted = False
        if previous:
            elapsed = (packet.mcu_time_ms - previous.mcu_time_ms) & 0xffffffff
            if elapsed > 0x7fffffff:
                self.restarts += 1
                self.frames.clear()
                self.quality.reset()
                self.last_raw = None
                restarted = True
            elif elapsed:
                for field in ("ppg_fifo_sample_total_counter", "adc_drdy_counter", "frame_counter",
                              "tx_busy_counter", "tx_error_counter", "adc_error_counter", "imu_error_counter"):
                    self.delta[field] = (getattr(packet, field) - getattr(previous, field)) & 0xffffffff
                self.delta["missing"] = self.quality.missing_count - self._baseline_missing
                self.delta["invalid"] = self.invalid - self._baseline_invalid
                for name, value in (("fifo", self.delta["ppg_fifo_sample_total_counter"]),
                                    ("drdy", self.delta["adc_drdy_counter"]),
                                    ("produced", self.delta["frame_counter"]),
                                    ("raw", self.quality.received_count - self._baseline_received)):
                    self.rates[name] = round(value * 1000 / elapsed, 1)
        self._baseline_received = self.quality.received_count
        self._baseline_missing = self.quality.missing_count
        self._baseline_invalid = self.invalid
        self.status = packet
        self.last_status = time.monotonic()
        self.init_time = None
        self.boot_message = ""
        return restarted

    def checks(self, sport: bool, wireless: bool, now: float | None = None) -> dict[str, Check]:
        now = time.monotonic() if now is None else now
        s = self.status
        checks = dict.fromkeys(("设备", "PPG", "热膜", "MIMU", "通信"), WAIT)
        fresh = self.last_raw is not None and now - self.last_raw < 1.5
        stale = self.last_status is not None and now - self.last_status > 3.5
        if not fresh and self.init_time is not None and now - self.init_time < 20:
            checks["设备"] = Check("warn", self.init_message)
            if self.boot_message:
                checks["PPG"] = Check("bad", "启动异常", self.boot_message)
            return checks
        if not fresh and now - self.started > 2:
            checks["通信"] = Check("bad", "无 Raw", "检查上电、标定进度、接收方式及串口")
        elif fresh and self.rates and not stale:
            loss = self.delta["missing"] + self.delta["invalid"]
            busy = self.delta["tx_busy_counter"] + self.delta["tx_error_counter"]
            if loss or busy or not 95 <= self.rates["raw"] <= 105:
                checks["通信"] = Check("warn", "链路波动", f"缺帧 {self.delta['missing']}，校验失败 {self.delta['invalid']}，发送忙或失败 {busy}")
            else:
                checks["通信"] = OK
        if stale or not s:
            if stale or now - self.started > 5:
                checks["设备"] = Check("bad" if stale else "warn", "状态中断" if stale else "未收到状态包", self.boot_message)
            if self.boot_message:
                checks["PPG"] = Check("bad", "启动异常", self.boot_message)
            return checks
        if s.protocol_version < 4:
            checks["设备"] = Check("warn", "旧版固件", "建议重新烧录，旧版缺少传感器诊断")
            return checks
        checks["设备"] = OK if self.last_info is not None and now - self.last_info < 3.5 else Check("warn", "等待身份")
        if wireless and self.binding is False and checks["通信"] == OK:
            checks["通信"] = Check("warn", "绑定未确认", "收到 Raw，但 HJ-380 未确认绑定，请核对设备 UID")
        if wireless and s.ble_reset:
            checks["通信"] = Check("bad", "接收方式不符", "板端蓝牙保持复位，请选择有线接收")
        if sport and (s.ppg_channel != 2 or s.work_mode != 2 or s.fast_average):
            checks["设备"] = Check("bad", "专项配置不符", "请使用 PPG2、仅绿光、热膜单次采集固件")
        if s.adc_state != 1:
            checks["热膜"] = Check("bad", {0: "等待初始化", 2: "身份异常", 3: "配置异常"}.get(s.adc_state, "状态未知"))
        elif self.fault_delta.get("adc_spi_errors"):
            checks["热膜"] = Check("bad", "SPI 异常")
        elif self.rates and (not self.rates["drdy"] or not self.rates["produced"]):
            checks["热膜"] = Check("bad", "转换停滞", "检查 ADC 及 DRDY")
        elif self.delta.get("adc_error_counter") or self.fault_delta.get("adc_timeouts"):
            checks["热膜"] = Check("warn", "采样降级")
        elif fresh and len(self.frames) == 100:
            frozen = [key for key in ("Ut1", "Ut2", "Uc1", "Uc2") if len({getattr(p, key) for p in self.frames}) == 1]
            checks["热膜"] = Check("warn", "读数不变", "、".join(frozen)) if frozen else OK
        if self.fault_delta.get("imu_spi_errors"):
            checks["MIMU"] = Check("bad", "SPI 异常")
        elif s.mimu_state not in (1, 3):
            checks["MIMU"] = Check("bad" if s.mimu_state == 4 else "warn", {0: "初始化", 2: "重试中", 4: "离线"}.get(s.mimu_state, "未知"))
        elif fresh and len(self.frames) == 100:
            frozen = [name for name, fields in (("加速度", ("acc_x", "acc_y", "acc_z")),
                                                ("角速度", ("gyro_x", "gyro_y", "gyro_z")))
                      if all(len({getattr(p, key) for p in self.frames}) == 1 for key in fields)]
            checks["MIMU"] = Check("warn", "读数不变", "、".join(frozen)) if frozen else OK
        if sport and any(p.ppg_red or p.ppg_ir for p in self.frames):
            checks["设备"] = Check("bad", "光路不符", "专项数据含红光或红外，请检查烧录版本")
        if s.ppg_channel == 0:
            checks["PPG"] = OFF
        elif s.ppg_fault:
            checks["PPG"] = Check("bad", *FAULTS.get(s.ppg_fault, ("未知错误", "请查看诊断日志")))
        elif self.rates and not self.rates["fifo"]:
            checks["PPG"] = Check("bad", "无新样本", "查看 FIFO 计数与传感器连接")
        elif fresh and len(self.frames) == 100 and self.rates:
            expected = {0: 100, 1: 250, 2: 200}.get(s.work_mode, 100)
            checks["PPG"] = self._optical_check(s.work_mode)
            if checks["PPG"] == OK and abs(self.rates["fifo"] - expected) > 0.1 * expected:
                checks["PPG"] = Check("warn", "采样率异常", f"预期约 {expected} sps")
            if self.fault_delta.get("ppg_errors") and checks["PPG"] == OK:
                checks["PPG"] = Check("warn", "近期有故障", f"新增 {self.fault_delta['ppg_errors']} 次")
        return checks

    def _optical_check(self, mode: int) -> Check:
        if mode == 2 and any(p.ppg_red or p.ppg_ir for p in self.frames):
            return Check("bad", "光路不符", "仅绿光模式收到了红光或红外数据")
        for name, attr in (("绿光", "ppg_green"), ("红光", "ppg_red"), ("红外", "ppg_ir")):
            if (mode == 2 and name != "绿光") or (mode == 1 and name == "绿光"):
                continue
            values = [getattr(p, attr) for p in self.frames]
            if max(values) == 0:
                return Check("bad", name + "全零", "检查芯片、光路和供电")
            if max(values) >= 262140:
                return Check("warn", name + "饱和", "检查佩戴与环境光")
            if max(values) == min(values):
                return Check("warn", name + "冻结", "连续 100 帧读数相同")
            if max(values) - min(values) < 4:
                return Check("warn", name + "波动小", "检查佩戴和遮光")
        return OK


class HealthLog:
    """Append small snapshots in the UI thread, outside the serial receive loop."""
    def __init__(self, path: Path, port: str, wireless: bool) -> None:
        self.csv = path.with_suffix(".health.csv")
        self.summary = path.with_suffix(".summary.json")
        self.session = dict(port=port, link="wireless" if wireless else "wired",
                            started=datetime.now().astimezone().isoformat(timespec="seconds"))
        self.transitions = Counter()
        self.previous = {}
        self.last_event = ""
        self.recording = False

    def update(self, health: AcquisitionHealth, checks: dict[str, Check], event: str = "") -> None:
        current = {key: value.label for key, value in checks.items()}
        changes = []
        for key, label in current.items():
            if self.previous.get(key) != label:
                changes.append(f"{key}={label}")
                self.transitions[f"{key} {label}"] += 1
        self.previous = current
        info = asdict(health.info) if health.info else {}
        status = asdict(health.status) if health.status else {}
        row = dict(time=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                   event=event, recording=self.recording, changes=" | ".join(changes),
                   raw_received=health.quality.received_count, missing=health.quality.missing_count,
                   invalid=health.invalid, restarts=health.restarts, boot_messages=health.boot_messages,
                   binding=health.binding, boot_message=health.boot_message,
                   **{k: current.get(k, "") for k in ("设备", "PPG", "热膜", "MIMU", "通信", "Polar")},
                   **{k: health.rates.get(k) for k in ("raw", "fifo", "drdy", "produced")},
                   **{k: info.get(k) for k in HealthPacket.__annotations__},
                   **{k: status.get(k) for k in StatusPacket.__annotations__})
        with self.csv.open("a", encoding="utf-8-sig", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(row))
            if not stream.tell():
                writer.writeheader()
            writer.writerow(row)
        if changes:
            self.last_event = f"{row['time']} " + row["changes"]
        summary = dict(**self.session, latest=row, transitions=dict(self.transitions), last_change=self.last_event,
                       reset_reasons=reset_reasons(health.info.reset_flags) if health.info else None,
                       details={name: asdict(check) for name, check in checks.items()})
        temp = self.summary.with_suffix(".tmp")
        temp.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
        temp.replace(self.summary)
