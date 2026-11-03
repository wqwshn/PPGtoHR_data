"""Run the production ADC scheduler with mocked channel I/O, without a board."""
import json
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def adc_sim(tmp_path_factory):
    clang, node = shutil.which("clang"), shutil.which("node")
    if not clang or not node:
        pytest.skip("Clang wasm32 and Node are required")
    folder = tmp_path_factory.mktemp("hotfilm-average")
    (folder / "main.h").write_text("#define HOTFILM_FAST_AVERAGE 1\n", encoding="utf-8")
    harness = folder / "harness.c"
    harness.write_text(r'''
#include "hotfilm_average.h"
static int32_t value;
static unsigned result=1, mux, window, starts, reads, start_ok=1;
static HF_ADC_Frame frame;
uint8_t HF_ADC_StartChannel(uint8_t m, uint16_t w) {mux=m;window=w;starts++;return start_ok;}
void HF_ADC_StopChannel(void) {}
uint8_t HF_ADC_ReadSample(int32_t *v) {*v=value;reads++;return result;}
void Reset(void) {HF_ADC_Init(); result=start_ok=1; starts=reads=0;}
void Samples(unsigned n, int32_t v) {value=v;for(unsigned i=0;i<n;i++)HF_ADC_DataReady();}
void Result(unsigned r) {result=r;}
void StartOK(unsigned r) {start_ok=r;}
unsigned Take(void) {return HF_ADC_TakeFrame(&frame);}
unsigned Initialized(void) {return frame.ut_initialized;}
unsigned Sequence(void) {return frame.sequence;}
int Field(unsigned channel) {
    const unsigned offsets[]={2,0,6,4}; unsigned p=offsets[channel];
    return (int16_t)((frame.adc[p]<<8)|frame.adc[p+1]);
}
unsigned Mux(void) {return mux;}
unsigned Window(void) {return window;}
unsigned Starts(void) {return starts;}
''', encoding="utf-8")
    wasm = folder / "scheduler.wasm"
    compiled = subprocess.run([
        clang, "--target=wasm32", "-nostdlib", "-O2", f"-I{folder}",
        f"-I{ROOT / 'Core/Inc'}", str(ROOT / "Core/Src/hotfilm_average.c"), str(harness),
        "-Wl,--no-entry", "-Wl,--export-all", "-o", str(wasm),
    ], capture_output=True, text=True)
    assert compiled.returncode == 0, compiled.stderr
    runner = folder / "run.cjs"
    runner.write_text(r'''
const fs=require('fs');
(async()=>{
 const {instance}=await WebAssembly.instantiate(fs.readFileSync(process.argv[2]));
 const out=JSON.parse(process.argv[3]).map(([name,...args])=>instance.exports[name](...args));
 process.stdout.write(JSON.stringify(out));
})().catch(e=>{console.error(e);process.exit(1)});
''', encoding="utf-8")

    def run(*calls):
        result = subprocess.run([node, str(runner), str(wasm), json.dumps(calls)],
                                capture_output=True, text=True, check=True, timeout=10)
        return json.loads(result.stdout)
    return run


def test_normal_average_keeps_raw_channel_mapping_and_uc_decimation(adc_sim):
    results = adc_sim(["Reset"], ["HF_ADC_Tick", 0], ["Mux"], ["Window"],
                      ["Samples", 9, 2560], ["Samples", 1, 5120],
                      ["Mux"], ["Samples", 10, 5120], ["Mux"], ["Window"],
                      ["Samples", 1, 7680], ["Take"], ["Initialized"],
                      ["Field", 0], ["Field", 1], ["Field", 2], ["HF_ADC_ErrorCount"])
    assert results[2:4] == [0x0C, 3500]
    assert results[6] == 0x2C
    assert results[8:10] == [0x1C, 1200]
    assert results[-6:] == [1, 1, 11, 20, 30, 0]


@pytest.mark.parametrize("n", [1, 3, 8, 9])
def test_partial_average_uses_actual_count_and_preserves_other_ut(adc_sim, n):
    results = adc_sim(["Reset"], ["HF_ADC_Tick", 1], ["Samples", n, 25600],
                      ["HF_ADC_WindowExpired"], ["Samples", 10, 51200],
                      ["Samples", 1, 0], ["Take"], ["Initialized"],
                      ["Field", 0], ["Field", 1], ["HF_ADC_ErrorCount"])
    assert results[-5:] == [1, 1, 100, 200, 1]


def test_zero_points_hold_previous_without_mixing_previous_into_next_average(adc_sim):
    results = adc_sim(["Reset"], ["HF_ADC_Tick", 0], ["Samples", 10, 25600],
                      ["Samples", 10, 51200], ["Samples", 1, 0], ["Take"],
                      ["HF_ADC_Tick", 1], ["HF_ADC_WindowExpired"],
                      ["Samples", 3, 76800], ["HF_ADC_WindowExpired"],
                      ["Take"], ["Field", 0], ["Field", 1], ["Initialized"], ["HF_ADC_ErrorCount"])
    assert results[-5:] == [1, 100, 300, 1, 1]


def test_no_first_ut_is_never_reported_as_initialized_and_recovers(adc_sim):
    results = adc_sim(["Reset"], ["HF_ADC_Tick", 0], ["HF_ADC_WindowExpired"],
                      ["Samples", 10, 512], ["HF_ADC_WindowExpired"],
                      ["Take"], ["Initialized"], ["HF_ADC_Tick", 1],
                      ["Samples", 1, 256], ["HF_ADC_WindowExpired"],
                      ["HF_ADC_WindowExpired"], ["Take"], ["Initialized"], ["Field", 0])
    assert results[5:7] == [1, 0]
    assert results[-3:] == [1, 1, 1]


def test_spi_failure_excludes_failed_value_and_does_not_block_other_channels(adc_sim):
    results = adc_sim(["Reset"], ["HF_ADC_Tick", 0], ["Samples", 3, 25600],
                      ["Result", 0], ["Samples", 1, 999999], ["Mux"],
                      ["Result", 1], ["Samples", 10, 51200], ["Samples", 1, 0],
                      ["Take"], ["Field", 0], ["Field", 1], ["HF_ADC_ErrorCount"])
    assert results[5] == 0x2C
    assert results[-4:] == [1, 100, 200, 1]


@pytest.mark.parametrize("value, packed", [(-8388608, -32768), (8388607, 32767), (-25600, -100)])
def test_signed_24bit_full_scale_accumulation_does_not_overflow(adc_sim, value, packed):
    results = adc_sim(["Reset"], ["HF_ADC_Tick", 0], ["Samples", 10, value],
                      ["Samples", 10, value], ["Samples", 1, 0], ["Take"], ["Field", 0], ["Field", 1])
    assert results[-2:] == [packed, packed]


def test_stale_drdy_is_ignored_and_unfinished_round_is_bounded_by_next_tick(adc_sim):
    results = adc_sim(["Reset"], ["HF_ADC_Tick", 8], ["Result", 2], ["Samples", 1, 99999],
                      ["Result", 1], ["Samples", 3, 25600], ["HF_ADC_Tick", 9],
                      ["Take"], ["Sequence"], ["Field", 0], ["Initialized"], ["HF_ADC_ErrorCount"])
    assert results[-5:] == [1, 8, 100, 0, 1]


def test_dead_spi_start_finishes_all_windows_and_later_round_recovers(adc_sim):
    results = adc_sim(["Reset"], ["StartOK", 0], ["HF_ADC_Tick", 0],
                      ["Take"], ["Initialized"], ["HF_ADC_ErrorCount"], ["Starts"],
                      ["StartOK", 1], ["HF_ADC_Tick", 1], ["Samples", 10, 256],
                      ["Samples", 10, 512], ["Take"], ["Initialized"])
    assert results[3:7] == [1, 0, 1, 3]
    assert results[-2:] == [1, 1]


def test_uc_updates_stay_at_ten_hz_across_raw_sequence_wrap(adc_sim):
    calls = [["Reset"]]
    for tick in range(20):
        calls += [["HF_ADC_Tick", (65530 + tick) & 0xFFFF],
                  ["Samples", 10, 256], ["Samples", 10, 512], ["Mux"]]
        if tick % 10 in (0, 5):
            calls += [["Samples", 1, 768]]
        calls += [["Take"], ["Starts"]]
    results = adc_sim(*calls)
    # 40 Ut窗口 + 4 Uc窗口，不能因16位序号回绕额外/漏采Uc。
    assert results[-1] == 44
