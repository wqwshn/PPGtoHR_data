#ifndef HOTFILM_AVERAGE_H
#define HOTFILM_AVERAGE_H

#include <stdint.h>

/* 平台接口只执行短 SPI 事务；转换等待由 DRDY 和单次窗口定时器完成。 */
uint8_t HF_ADC_StartChannel(uint8_t mux, uint16_t window_us);
/* 返回1=新结果，0=读取失败，2=重同步后应忽略的旧DRDY。 */
uint8_t HF_ADC_ReadSample(int32_t *value);
void HF_ADC_StopChannel(void);
void HF_ADC_InitIO(void);

typedef struct {
    uint8_t adc[8];             /* 原 Raw 帧 bytes[2..9] */
    uint16_t sequence;
    uint8_t ut_initialized;     /* 两路 Ut 均至少取得过一个有效值 */
} HF_ADC_Frame;

void HF_ADC_Init(void);
void HF_ADC_Tick(uint16_t sequence);
void HF_ADC_DataReady(void);
void HF_ADC_WindowExpired(void);
/* 调用方短暂屏蔽中断以取得一致快照。 */
uint8_t HF_ADC_TakeFrame(HF_ADC_Frame *frame);
uint32_t HF_ADC_ErrorCount(void);

#endif
