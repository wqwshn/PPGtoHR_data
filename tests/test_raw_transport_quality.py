import math
import re
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MONITOR_DIR = ROOT / "tools" / "monitor"
sys.path.insert(0, str(MONITOR_DIR))

import protocol
from raw_quality import RawQualityStats


MAIN_H = (ROOT / "Core" / "Inc" / "main.h").read_text(encoding="utf-8")
MAIN_C = (ROOT / "Core" / "Src" / "main.c").read_text(encoding="utf-8")


def test_documented_raw_and_status_lengths_match_the_parser():
    doc = ROOT / "docs" / "protocol" / "raw_data_quality_detection.md"
    assert f"| HEALTH v4 | {protocol.HEALTH_PACKET_LEN} |" in doc.read_text(encoding="utf-8")
    rows = re.findall(
        r"^\| (Raw|STATUS v\d+) \| (\d+) \|", doc.read_text(encoding="utf-8"), re.MULTILINE
    )
    assert [(name, int(length)) for name, length in rows] == [
        ("Raw", protocol.RAW_PACKET_LEN),
        *((f"STATUS v{version}", length) for version, length in protocol.STATUS_PACKET_LENGTHS.items()),
    ]


def _pack_ppg_q4(value: float) -> bytes:
    scaled = int(round(value * 16.0))
    return bytes([
        (scaled >> 16) & 0xFF,
        (scaled >> 8) & 0xFF,
        scaled & 0xFF,
    ])


def make_raw_packet(
    sequence: int,
    green: float = 0x1234 + 0.25,
    red: float = 0x5678 + 0.5,
    ir: float = 0x7ABC + 0.75,
) -> bytes:
    data = bytearray(protocol.RAW_PACKET_LEN)
    data[0] = protocol.RAW_HEADER_BYTE_0
    data[1] = protocol.RAW_HEADER_BYTE_1
    data[22:25] = _pack_ppg_q4(green)
    data[25:28] = _pack_ppg_q4(red)
    data[28:31] = _pack_ppg_q4(ir)
    data[31] = (sequence >> 8) & 0xFF
    data[32] = sequence & 0xFF
    xor_val = 0
    for idx in range(protocol.RAW_XOR_START, protocol.RAW_XOR_END + 1):
        xor_val ^= data[idx]
    data[protocol.RAW_XOR_POS] = xor_val
    data[34] = protocol.RAW_FOOTER_BYTE
    return bytes(data)


def make_status_packet(**values: int) -> bytes:
    version = values.get("protocol_version", protocol.RAW_DIAG_PROTOCOL_VERSION)
    data = bytearray(protocol.STATUS_PACKET_LENGTHS[version])
    data[0] = protocol.RAW_HEADER_BYTE_0
    data[1] = protocol.STATUS_HEADER_BYTE_1
    data[2] = version

    fields = [
        values.get("mcu_time_ms", 1234),
        values.get("sample_counter", 100),
        values.get("adc_drdy_counter", 400),
        values.get("frame_counter", 99),
        values.get("tx_start_counter", 98),
        values.get("tx_done_counter", 97),
        values.get("tx_busy_counter", 1),
        values.get("tx_error_counter", 2),
        values.get("adc_error_counter", 3),
        values.get("imu_error_counter", 4),
        values.get("ppg_fifo_empty_counter", 5),
        values.get("ppg_fifo_overflow_counter", 6),
        values.get("ppg_fifo_sample_total_counter", 250),
        values.get("ppg_fifo_nonempty_counter", 90),
        values.get("ppg_fifo_single_sample_counter", 10),
        values.get("ppg_fifo_multi_sample_counter", 80),
    ]
    if version == 4:
        data[67:71] = bytes((values.get("mimu_state", 1), values.get("flags", 10),
                             values.get("ppg_fault", 0), values.get("adc_state", 1)))
    if version == 3:
        fields.append(values.get("mimu_state", 1))
    pos = 3
    for value in fields:
        data[pos:pos + 4] = int(value).to_bytes(4, "big")
        pos += 4

    xor_val = 0
    for idx in range(protocol.STATUS_XOR_START, len(data) - 2):
        xor_val ^= data[idx]
    data[-2] = xor_val
    data[-1] = protocol.RAW_FOOTER_BYTE
    return bytes(data)


def test_raw_packet_parses_35_byte_sequence_and_q4_ppg_fields():
    assert protocol.RAW_PACKET_LEN == 35
    assert protocol.RAW_XOR_END == 32
    assert protocol.RAW_XOR_POS == 33
    assert protocol.PPG_AVG_FRAC_BITS == 4

    pkt = protocol.parse_raw_packet(make_raw_packet(0x1234))

    assert pkt is not None
    assert pkt.sequence == 0x1234
    assert pkt.ppg_green == 0x1234 + 0.25
    assert pkt.ppg_red == 0x5678 + 0.5
    assert pkt.ppg_ir == 0x7ABC + 0.75


def test_raw_quality_stats_count_sequence_gaps_and_loss_rate():
    stats = RawQualityStats()

    assert stats.observe(10) == 0
    assert stats.observe(11) == 0
    assert stats.observe(15) == 3

    assert stats.received_count == 3
    assert stats.expected_count == 6
    assert stats.missing_count == 3
    assert math.isclose(stats.loss_rate, 0.5)


def test_raw_quality_stats_handle_uint16_wraparound():
    stats = RawQualityStats()

    assert stats.observe(0xFFFE) == 0
    assert stats.observe(0x0000) == 1

    assert stats.received_count == 2
    assert stats.expected_count == 3
    assert stats.missing_count == 1


def test_raw_quality_stats_rejects_duplicate_sequence_for_timeline():
    stats = RawQualityStats()

    assert stats.observe(23049) == 0
    assert stats.observe(23049) == 0

    assert stats.received_count == 2
    assert stats.expected_count == 1
    assert stats.missing_count == 0
    assert stats.duplicate_count == 1
    assert stats.latest_sequence_observation.accepted is False
    assert stats.latest_sequence_observation.reason == "duplicate"


def test_raw_quality_stats_rejects_small_backward_sequence_as_out_of_order():
    stats = RawQualityStats()

    assert stats.observe(25018) == 0
    assert stats.observe(25016) == 0

    assert stats.received_count == 2
    assert stats.expected_count == 1
    assert stats.missing_count == 0
    assert stats.last_sequence == 25018
    assert stats.out_of_order_count == 1
    assert stats.latest_sequence_observation.accepted is False
    assert stats.latest_sequence_observation.reason == "out_of_order"


def test_status_packet_parses_diagnostic_counters():
    assert protocol.STATUS_HEADER_BYTE_1 == 0xDD
    assert protocol.RAW_DIAG_PROTOCOL_VERSION == 4
    assert protocol.STATUS_PACKET_LEN == 73
    assert protocol.STATUS_XOR_POS == 71

    pkt = protocol.parse_status_packet(make_status_packet(tx_busy_counter=7))

    assert pkt is not None
    assert pkt.protocol_version == protocol.RAW_DIAG_PROTOCOL_VERSION
    assert pkt.mcu_time_ms == 1234
    assert pkt.sample_counter == 100
    assert pkt.adc_drdy_counter == 400
    assert pkt.frame_counter == 99
    assert pkt.tx_start_counter == 98
    assert pkt.tx_done_counter == 97
    assert pkt.tx_busy_counter == 7
    assert pkt.tx_error_counter == 2
    assert pkt.adc_error_counter == 3
    assert pkt.imu_error_counter == 4
    assert pkt.ppg_fifo_empty_counter == 5
    assert pkt.ppg_fifo_overflow_counter == 6
    assert pkt.ppg_fifo_sample_total_counter == 250
    assert pkt.ppg_fifo_nonempty_counter == 90
    assert pkt.ppg_fifo_single_sample_counter == 10
    assert pkt.ppg_fifo_multi_sample_counter == 80


def test_status_packet_rejects_corrupted_xor():
    data = bytearray(make_status_packet())
    data[10] ^= 0x01

    assert protocol.parse_status_packet(bytes(data)) is None


def test_raw_quality_stats_store_status_snapshot_and_pc_gap():
    stats = RawQualityStats()
    stats.observe(10)
    stats.observe(12)
    first = protocol.parse_status_packet(
        make_status_packet(tx_done_counter=2, tx_start_counter=2)
    )
    assert first is not None
    stats.observe_status(first)

    status = protocol.parse_status_packet(
        make_status_packet(tx_done_counter=6, tx_start_counter=7)
    )
    assert status is not None
    snapshot = stats.observe_status(status)

    assert stats.latest_status is status
    assert snapshot.pc_missing_after_tx_done == 4
    assert snapshot.tx_inflight == 1


def test_raw_quality_stats_baseline_status_counters_at_first_snapshot():
    stats = RawQualityStats()
    stats.observe(10)
    stats.observe(11)
    first = protocol.parse_status_packet(
        make_status_packet(tx_done_counter=3861, tx_start_counter=3861)
    )
    assert first is not None

    first_snapshot = stats.observe_status(first)

    assert first_snapshot.pc_missing_after_tx_done == 0
    assert first_snapshot.tx_inflight == 0

    for seq in range(12, 111):
        stats.observe(seq)
    second = protocol.parse_status_packet(
        make_status_packet(tx_done_counter=3960, tx_start_counter=3960)
    )
    assert second is not None

    second_snapshot = stats.observe_status(second)

    assert second_snapshot.pc_missing_after_tx_done == 0


def test_raw_quality_stats_reports_pc_gap_from_status_baseline_delta():
    stats = RawQualityStats()
    stats.observe(10)
    first = protocol.parse_status_packet(
        make_status_packet(tx_done_counter=1000, tx_start_counter=1000)
    )
    assert first is not None
    stats.observe_status(first)

    for seq in range(11, 81):
        stats.observe(seq)
    second = protocol.parse_status_packet(
        make_status_packet(tx_done_counter=1100, tx_start_counter=1100)
    )
    assert second is not None

    snapshot = stats.observe_status(second)

    assert snapshot.pc_missing_after_tx_done == 30


def test_raw_quality_stats_include_parser_stats_in_status_snapshot():
    stats = RawQualityStats()
    stats.observe_parser_stats(raw_total=120, raw_invalid=3)
    status = protocol.parse_status_packet(
        make_status_packet(tx_done_counter=1000, tx_start_counter=1000)
    )
    assert status is not None

    first_snapshot = stats.observe_status(status)

    assert first_snapshot.pc_raw_total_candidates == 120
    assert first_snapshot.pc_raw_invalid_candidates == 3
    assert first_snapshot.pc_raw_invalid_delta == 3

    stats.observe_parser_stats(raw_total=250, raw_invalid=8)
    second = protocol.parse_status_packet(
        make_status_packet(tx_done_counter=1100, tx_start_counter=1100)
    )
    assert second is not None

    second_snapshot = stats.observe_status(second)

    assert second_snapshot.pc_raw_total_candidates == 250
    assert second_snapshot.pc_raw_invalid_candidates == 8
    assert second_snapshot.pc_raw_invalid_delta == 5


def test_firmware_raw_packet_declares_sequence_extended_layout():
    assert "#define PACKET_LEN 35" in MAIN_H
    assert "#define XOR_CHECK_LEN 31" in MAIN_H
    assert "#define RAW_SEQUENCE_START_INDEX  31" in MAIN_H
    assert "allData[RAW_SEQUENCE_START_INDEX]" in MAIN_C
    assert "allData[RAW_SEQUENCE_START_INDEX + 1]" in MAIN_C
    assert "raw_packet_seq++" in MAIN_C


def test_firmware_declares_phase_a_status_diagnostics():
    assert "#define STATUS_HEADER_BYTE_1 0xDD" in MAIN_H
    assert "#define STATUS_PACKET_LEN 73" in MAIN_H
    assert "#define RAW_DIAG_PROTOCOL_VERSION 4" in MAIN_H
    assert "BuildStatusFrame" in MAIN_C
    assert "HAL_UART_TxCpltCallback" in MAIN_C
    assert "raw_diag_tx_busy_counter++" in MAIN_C
    assert "raw_diag_ppg_fifo_empty_counter++" in MAIN_C
    assert "raw_diag_ppg_fifo_sample_total_counter += sample_count" in MAIN_C
    assert "raw_diag_ppg_fifo_multi_sample_counter++" in MAIN_C


def test_firmware_packs_ppg_average_with_q4_fractional_precision():
    assert "#define PPG_AVG_FRAC_BITS 4U" in MAIN_C
    assert "last_green_avg_q4" in MAIN_C
    assert "sum_green << PPG_AVG_FRAC_BITS" in MAIN_C
    assert "last_green_avg = sum_green / sample_count" not in MAIN_C


def test_firmware_schedules_status_after_raw_dma_completion():
    assert "TryTransmitStatusFrame();" not in MAIN_C
    tx_callback = MAIN_C.split("void HAL_UART_TxCpltCallback", 1)[1]
    assert "raw_diag_status_pending" in tx_callback
    assert "BuildStatusFrame();" in tx_callback
    assert "HAL_UART_Transmit_DMA(&huart2, statusData, STATUS_PACKET_LEN)" in tx_callback


def test_firmware_preserves_optional_ble_init_with_config_commands():
    assert "#ifndef ENABLE_BLE_CONFIG" in MAIN_H
    assert "#define ENABLE_BLE_CONFIG       0" in MAIN_H
    assert "static void BLE_Init(void);" in MAIN_C
    assert "#if (ENABLE_BLE_CONFIG && !BLE_RF_DISABLED)" in MAIN_C
    assert "BLE_Init();" in MAIN_C
    assert "#if 0\nstatic void BLE_Init(void)" not in MAIN_C
    assert "#endif /* ENABLE_BLE_CONFIG */" in MAIN_C
    expected_commands = [
        "<ST_FACTORY>",
        "<ST_CLEAR_SECRET>",
        "<ST_WAKE=FOREVER>",
        "<ST_TX_POWER=+2.5>",
        "<ST_NAME=HJ-131-LYX>",
        "<ST_OWN_MAC=",
        "<ST_BAUD=115200>",
        "<ST_CON_MIN_GAP=75>",
    ]
    for command in expected_commands:
        assert command in MAIN_C
    for command in [
        "<ST_SECRET=123456>",
        "<ST_CON_MAX_GAP=75>",
        "<ST_CON_TIMEOUT=8000>",
    ]:
        assert command not in MAIN_C


def test_firmware_resets_hj131_before_ble_config():
    ble_init = MAIN_C.split("static void BLE_Init(void)\n{", 1)[1].split(
        "static void BLE_ResetModule", 1
    )[0]
    ble_reset = MAIN_C.split("static void BLE_ResetModule(void)\n{", 1)[1].split(
        "static void BLE_SendConfigCommand", 1
    )[0]

    reset_assert = "HAL_GPIO_WritePin(BLE_RST_GPIO_Port, BLE_RST_Pin, GPIO_PIN_SET);"
    reset_release = "HAL_GPIO_WritePin(BLE_RST_GPIO_Port, BLE_RST_Pin, GPIO_PIN_RESET);"
    first_command = "BLE_SendConfigCommand(CMD_FACTORY"

    assert "BLE_ResetModule();" in ble_init
    assert ble_init.index("BLE_ResetModule();") < ble_init.index(first_command)
    assert reset_assert in ble_reset
    assert reset_release in ble_reset
    assert ble_reset.index(reset_assert) < ble_reset.index(reset_release)
    assert "HAL_Delay(100);" in ble_reset
    assert "HAL_Delay(300);" in ble_reset


def test_firmware_handles_factory_default_19200_before_runtime_config():
    ble_init = MAIN_C.split("static void BLE_Init(void)\n{", 1)[1].split(
        "static void BLE_ResetModule", 1
    )[0]

    ordered_commands = [
        "BLE_ResetModule();",
        "BLE_SendConfigCommand(CMD_FACTORY",
        "BLE_SetUartBaud(19200);",
        "BLE_ResetModule();",
        "BLE_SendConfigCommand(CMD_FACTORY",
        "BLE_ResetModule();",
        "BLE_SendConfigCommand(CMD_CLEAR_SECRET",
        "BLE_SendConfigCommand(CMD_WAKE",
        "BLE_SendConfigCommand(CMD_TX_POWER",
        "BLE_SendConfigCommand(CMD_NAME",
        "BLE_SendConfigCommand(CMD_MIN_GAP",
        "BLE_SendConfigCommand(CMD_BAUD",
        "BLE_SetUartBaud(115200);",
    ]
    search_start = 0
    positions = []
    for command in ordered_commands:
        position = ble_init.index(command, search_start)
        positions.append(position)
        search_start = position + len(command)

    assert positions == sorted(positions)
    assert "static void BLE_SetUartBaud(uint32_t baud_rate);" in MAIN_C
    assert "huart2.Init.BaudRate = baud_rate;" in MAIN_C
    assert "<ST_SECRET=" not in ble_init


def test_firmware_ble_debug_readback_is_removed():
    assert "BLE_SendCommandAndEcho" not in MAIN_C
    assert "BLE_ReadResponse" not in MAIN_C
    assert "BLE_PrintResponse" not in MAIN_C
    assert "BLE_DIAG_BEGIN" not in MAIN_C
    assert "RD_CON_TIMEOUT" not in MAIN_C
