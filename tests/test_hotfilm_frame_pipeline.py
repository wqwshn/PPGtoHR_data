import pytest
from test_acquisition_debug import compile_acquisition


@pytest.fixture(scope="module")
def pipeline(tmp_path_factory):
    return compile_acquisition(tmp_path_factory.mktemp("hotfilm-pipeline"), debug=0, fast=1)


def test_average_pipeline_keeps_ppg_imu_raw_layout_and_sample_sequence(pipeline):
    result = pipeline(["Test_Inject", 123, 1, 10], ["Test_Pump"], ["Test_Packet", 4],
                      ["Test_Queued"], ["Test_Pump"], ["Test_SentLength"],
                      ["Test_SentByte", 2], ["Test_SentByte", 10], ["Test_SentByte", 11],
                      ["Test_SentByte", 16], ["Test_SentByte", 17],
                      ["Test_SentByte", 23], ["Test_SentByte", 26], ["Test_SentByte", 29],
                      ["Test_SentByte", 31], ["Test_SentByte", 32], ["Test_ImuReads"])
    assert result["results"][3] == 1
    assert result["results"][5:] == [35, 10, 0x11, 0x22, 0x33, 0x44, 2, 4, 6, 0, 123, 2]


def test_dma_buffer_stays_unchanged_while_next_average_frame_is_built(pipeline):
    result = pipeline(["Test_Inject", 10, 1, 20], ["Test_Pump"], ["Test_Packet", 4], ["Test_Pump"],
                      ["Test_Inject", 11, 1, 40], ["Test_Pump"], ["Test_Packet", 4],
                      ["Test_Queued"], ["Test_SentByte", 2], ["Test_SentByte", 32],
                      ["Test_Pump"], ["Test_Queued"], ["Test_DMAComplete"], ["Test_Pump"],
                      ["Test_SentByte", 2], ["Test_SentByte", 32], ["Test_Queued"])
    assert result["results"][7:10] == [1, 20, 10]
    assert result["results"][11] == 1
    assert result["results"][-3:] == [40, 11, 0]


def test_initial_adc_failure_still_services_ppg_and_imu_then_starts_raw_on_recovery(pipeline):
    result = pipeline(["Test_Inject", 0, 0, 0], ["Test_Pump"], ["Test_Packet", 4],
                      ["Test_Queued"], ["Test_ImuReads"],
                      ["Test_Inject", 1, 1, 10], ["Test_Pump"], ["Test_Packet", 4],
                      ["Test_Pump"], ["Test_SentLength"], ["Test_SentByte", 32], ["Test_ImuReads"])
    assert result["results"][3:5] == [0, 2]
    assert result["results"][-3:] == [35, 1, 4]
