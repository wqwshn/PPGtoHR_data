/**
 ******************************************************************************
 * @file    sample_rate_config.h
 * @brief   PPG 采样率编译时配置
 ******************************************************************************
 * @attention
 * 通过修改 PPG_SAMPLE_RATE 宏选择目标采样率 (50/100/125 Hz).
 * 修改后重新编译烧录即可生效.
 *
 * 各模式 MAX30101 内部采样策略:
 *   50Hz  -> 内部 800sps / 16x 平均 = 50sps 有效输出
 *   100Hz -> 内部 200sps / 2x 平均 = 100sps 有效输出
 *   125Hz -> 内部 1000sps / 4x 平均 = 250sps 有效输出 (MCU 125Hz 读取)
 *
 * 约束: 三光路 100Hz 当前部署 411us (18-bit), 内部速率 200sps；时隙按完整 channel-channel timing 计算。
 ******************************************************************************
 */

#ifndef __SAMPLE_RATE_CONFIG_H
#define __SAMPLE_RATE_CONFIG_H

/* ============================================================
 * 采样率选择
 * 注意: 此值已在 main.h 中统一定义, 请在 main.h 中修改
 * 此处仅作兜底默认值, main.h 中有定义时自动跳过
 * 可选值: 50, 100, 125
 * ============================================================ */
#ifndef PPG_SAMPLE_RATE
#define PPG_SAMPLE_RATE    100
#endif

/* ============================================================
 * 编译期参数校验
 * ============================================================ */
#if (PPG_SAMPLE_RATE != 50) && (PPG_SAMPLE_RATE != 100) && (PPG_SAMPLE_RATE != 125)
#error "PPG_SAMPLE_RATE must be 50, 100, or 125"
#endif

/* ============================================================
 * TIM16 定时器参数 (APB2 时钟 80MHz)
 * 频率 = 80MHz / (PSC+1) / (ARR+1)
 * ============================================================ */
#if (PPG_SAMPLE_RATE == 50)
#define TIM16_PSC_VAL      799     /* 80MHz / 800 = 100kHz */
#define TIM16_ARR_VAL      1999    /* 100kHz / 2000 = 50Hz */

#elif (PPG_SAMPLE_RATE == 100)
#define TIM16_PSC_VAL      799     /* 80MHz / 800 = 100kHz */
#define TIM16_ARR_VAL      999     /* 100kHz / 1000 = 100Hz */

#elif (PPG_SAMPLE_RATE == 125)
#define TIM16_PSC_VAL      799     /* 80MHz / 800 = 100kHz */
#define TIM16_ARR_VAL      799     /* 100kHz / 800 = 125Hz */

#endif

/* ============================================================
 * MAX30101 SPO2_CONFIG_REG (0x0A) 寄存器值
 * 布局: [7:5]=ADC_RGE(3bit) [4:2]=SR(3bit) [1:0]=LED_PW(2bit)
 * ============================================================ */
#if (PPG_SAMPLE_RATE == 50)
/* ADC=16384nA(011) | SR=800sps(100) | PW=411us(11) = 0x73 */
#define MAX30101_SPO2_CONFIG_VAL    0x73

#elif (PPG_SAMPLE_RATE == 100)
/* ADC=16384nA(11) | SR=200sps(010) | PW=411us(11) = 0x6B
 * 3 x 1107us 完整时隙 < 5000us；2x平均得到100sps。
 * 与2026-10-21实板读回一致，避免依赖芯片将0x6F自动下调。 */
#define MAX30101_SPO2_CONFIG_VAL    0x6B

#elif (PPG_SAMPLE_RATE == 125)
/* ADC=16384nA(011) | SR=1000sps(101) | PW=411us(11) = 0x77 */
#define MAX30101_SPO2_CONFIG_VAL    0x77

#endif

/* ============================================================
 * MAX30101 FIFO_CONFIG_REG (0x08) 寄存器值
 * 布局: [7:5]=SMP_AVE(3bit) [4]=ROLLOVER_EN [3:0]=A_FULL
 * ============================================================ */
#if (PPG_SAMPLE_RATE == 50)
/* SMP_AVE=16x(100) | ROLLOVER(1) | A_FULL=15(1111) = 0x9F */
#define MAX30101_FIFO_CONFIG_VAL    0x9F

#elif (PPG_SAMPLE_RATE == 100)
/* SMP_AVE=2x(001) | ROLLOVER(1) | A_FULL=15(1111) = 0x3F */
#define MAX30101_FIFO_CONFIG_VAL    0x3F

#elif (PPG_SAMPLE_RATE == 125)
/* SMP_AVE=4x(010) | ROLLOVER(1) | A_FULL=15(1111) = 0x5F */
#define MAX30101_FIFO_CONFIG_VAL    0x5F

#endif

/* ============================================================
 * 采样率信息字符串 (调试输出用)
 * ============================================================ */
#if (PPG_SAMPLE_RATE == 50)
#define PPG_RATE_STR    "50Hz (800/16x, Multi-LED G+R+IR)"

#elif (PPG_SAMPLE_RATE == 100)
#define PPG_RATE_STR    "100Hz (200/2x, Multi-LED G+R+IR, 18-bit)"

#elif (PPG_SAMPLE_RATE == 125)
#define PPG_RATE_STR    "125Hz (1000/4x)"

#endif

/* ============================================================
 * 多光路时隙配置 (Multi-LED Mode, G+R+IR 三通道)
 * SLOT1=GREEN(011), SLOT2=RED(001), SLOT3=IR(010), SLOT4=Disabled
 * CTRL1: [6:4]SLOT2=001 | [2:0]SLOT1=011 = 0x13
 * CTRL2: [6:4]SLOT4=000 | [2:0]SLOT3=010 = 0x02
 *
 * 时隙约束须含转换间隔，不能只累加LED发光时间。
 *   50Hz:  历史分支，本轮未进行有效输出速率验收。
 *   100Hz: 3 x 1107us = 3321us < 5000us (1/200sps)。
 *   125Hz: 3 x 411us = 1233us > 1000us (1/1000sps) 不满足, 需降 PW 待验证
 * ============================================================ */
#if (PPG_SAMPLE_RATE == 50)
/* PW=411us(18-bit), ADC=16384nA, SR=800sps, SMP_AVE=16x */
#define MAX30101_MULTI_LED_CTRL1_VAL   0x13U
#define MAX30101_MULTI_LED_CTRL2_VAL   0x02U
#define MAX30101_PPG_CHANNELS          3U
#define MAX30101_FIFO_SAMPLE_BYTES     (MAX30101_PPG_CHANNELS * 3U) /* 9 */
#define MAX30101_PPG_RIGHT_SHIFT       0U   /* 18-bit: shift=3-code(3)=0 */
#define MAX30101_PPG_VALID_MASK        0x03FFFFU

#elif (PPG_SAMPLE_RATE == 100)
/* PW=411us(18-bit), ADC=16384nA, SR=200sps, SMP_AVE=2x */
#define MAX30101_MULTI_LED_CTRL1_VAL   0x13U
#define MAX30101_MULTI_LED_CTRL2_VAL   0x02U
#define MAX30101_PPG_CHANNELS          3U
#define MAX30101_FIFO_SAMPLE_BYTES     (MAX30101_PPG_CHANNELS * 3U) /* 9 */
#define MAX30101_PPG_RIGHT_SHIFT       0U   /* 18-bit: shift=3-code(3)=0 */
#define MAX30101_PPG_VALID_MASK        0x03FFFFU

#else
/* 125Hz 待适配 (需 PW=215us + SPO2_CONFIG=0x75) */
#error "Multi-LED triple-wavelength mode currently supports 50Hz and 100Hz only"
#endif

/* ============================================================
 * 仅绿光运动心率模式配置 (MODE_GREEN_ONLY, 100Hz MCU 汇总)
 * - 仅启用 SLOT1=Green(011), SLOT2/3/4 禁用; FIFO 每样本仅 3 字节
 * - SPO2_CONFIG = 0x73: ADC=16384nA(11) | SR=800sps(100) | PW=411us/18-bit(11)
 *   单路周期 1250us > 1107us 完整通道间隔，不触发芯片自动降速
 * - FIFO_CONFIG = 0x5F: SMP_AVE=4x(010) | ROLLOVER(1) | A_FULL=15(1111)
 *   FIFO 有效输出 200sps，MCU 100Hz 轮询取 Q4 均值实现 ~8x 过采样
 * - MAX30101 绿光由 LED3_PA(0x0E) + LED4_PA(0x0F) 并联驱动，全开 0xFF 追求最高 SNR
 * ============================================================ */
#define MAX30101_GREEN_ONLY_SPO2_CONFIG_VAL    0x73U
#define MAX30101_GREEN_ONLY_FIFO_CONFIG_VAL    0x5FU
#define MAX30101_GREEN_ONLY_CTRL1_VAL          0x03U
#define MAX30101_GREEN_ONLY_CTRL2_VAL          0x00U
#define MAX30101_GREEN_ONLY_LED1_PA_VAL        0x00U
#define MAX30101_GREEN_ONLY_LED2_PA_VAL        0x00U
#define MAX30101_GREEN_ONLY_LED3_PA_VAL        0xFFU
#define MAX30101_GREEN_ONLY_LED4_PA_VAL        0xFFU
#define MAX30101_GREEN_ONLY_FIFO_SAMPLE_BYTES  3U
#define MAX30101_GREEN_ONLY_PPG_RIGHT_SHIFT    0U
#define MAX30101_GREEN_ONLY_PPG_VALID_MASK     0x03FFFFU

#endif /* __SAMPLE_RATE_CONFIG_H */
