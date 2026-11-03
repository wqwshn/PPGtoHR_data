#include "main.h"
#include "hotfilm_average.h"

#if HOTFILM_FAST_AVERAGE

/* 每路 Ut 最多 3.5ms，插入 Uc 最多 1.2ms；最坏窗口合计 8.2ms。
 * 等待不会阻塞 CPU；异常窗口同样给另一通道和 PPG/MIMU 留出时间。 */
static const uint8_t muxes[] = {0x0C, 0x2C, 0x1C, 0x3C};
static const uint8_t offsets[] = {2, 0, 6, 4};
static int32_t previous[4];
static uint8_t initialized;
static uint8_t channels[3], stages, stage, active, count, degraded;
static uint8_t uc_phase;
static int32_t sum;
static uint16_t sequence;
static volatile uint8_t ready;
static HF_ADC_Frame completed;
static uint32_t errors;

void HF_ADC_Init(void)
{
    for (uint8_t i = 0; i < 4; ++i) previous[i] = 0;
    initialized = active = ready = 0;
    uc_phase = 0;
    errors = 0;
}

static void SaveChannel(void)
{
    uint8_t channel = channels[stage];
    if (count != 0) {
        /* 10 个有符号 24 位结果的和可容纳于 int32_t。先平均再截取高16位。 */
        previous[channel] = (sum + (sum >= 0 ? count / 2 : -(int32_t)(count / 2))) / count;
        initialized |= (uint8_t)(1U << channel);
    }
    if (count != (channel < 2 ? 10U : 1U)) degraded = 1;
}

static void Publish(void)
{
    active = 0;
    if (degraded || ready) errors++;  /* 每轮至多一次；包括主循环未取走上一轮。 */
    for (uint8_t channel = 0; channel < 4; ++channel) {
        uint32_t value = (uint32_t)previous[channel];
        completed.adc[offsets[channel]] = (uint8_t)(value >> 16);
        completed.adc[offsets[channel] + 1] = (uint8_t)(value >> 8);
    }
    completed.sequence = sequence;
    completed.ut_initialized = (initialized & 3U) == 3U;
    ready = 1;
}

static void StartStage(void);

static void FinishStage(void)
{
    HF_ADC_StopChannel();
    SaveChannel();
    if (++stage == stages) Publish();
    else StartStage();
}

static void StartStage(void)
{
    count = 0;
    sum = 0;
    uint8_t channel = channels[stage];
    if (!HF_ADC_StartChannel(muxes[channel], channel < 2 ? 3500U : 1200U)) {
        degraded = 1;
        FinishStage();  /* 递归最多3层；不在中断里重试或等待转换。 */
    }
}

void HF_ADC_Tick(uint16_t next_sequence)
{
    if (active) {
        /* 上一轮超期：仅保存已有新点，未访问的通道保持最近值。 */
        HF_ADC_StopChannel();
        SaveChannel();
        degraded = 1;
        Publish();
    }
    sequence = next_sequence;
    channels[0] = 0;
    channels[1] = 1;
    stages = 2;
    if (uc_phase == 0) channels[stages++] = 2;
    else if (uc_phase == 5) channels[stages++] = 3;
    uc_phase = (uint8_t)((uc_phase + 1U) % 10U);
    stage = degraded = 0;
    active = 1;
    StartStage();
}

void HF_ADC_DataReady(void)
{
    if (!active) return;
    int32_t value;
    uint8_t result = HF_ADC_ReadSample(&value);
    if (result == 2) return; /* 重同步后的旧通道尾部DRDY。 */
    if (!result) {
        degraded = 1;
        FinishStage();
        return;
    }
    sum += value;
    count++;
    if (count == (channels[stage] < 2 ? 10U : 1U)) FinishStage();
}

void HF_ADC_WindowExpired(void)
{
    if (active) FinishStage();
}

uint8_t HF_ADC_TakeFrame(HF_ADC_Frame *frame)
{
    if (!ready) return 0;
    *frame = completed;
    ready = 0;
    return 1;
}

uint32_t HF_ADC_ErrorCount(void)
{
    return errors;
}
#endif
