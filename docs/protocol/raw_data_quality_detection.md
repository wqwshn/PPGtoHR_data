# 原始数据模式数据质量检测体系说明

现场操作请看[采集运行监测与故障诊断](采集运行监测与故障诊断.md)。

本文档阐述单片机原始数据模式下，系统如何对发送数据的质量进行多层级的链路诊断。

## 1. 体系总览

质量检测覆盖从 MCU 采样触发到 PC 端文件保存的全路径，分为三个层面：

- **MCU 固件侧**：16 路诊断计数器 + STATUS 状态帧
- **UART/DMA 物理层**：发送状态监控 + 调度策略
- **PC 上位机侧**：帧校验、序号缺口、STATUS 对照和录制文件。

比较同一时间段内各阶段的计数增量，按计数器的口径定位优先排查的环节。ADC DRDY 次数随采集方式变化，DMA 完成与 PC 收包也可能跨越 STATUS 窗口边界。

| 帧 | 长度（字节） | 用途 |
|---|---:|---|
| Raw | 35 | 当前传感器采集，标称 100 Hz |
| STATUS v1 | 69 | 上位机兼容旧版 |
| STATUS v2 | 69 | 上位机兼容旧版 |
| STATUS v3 | 73 | 历史状态帧，含 MIMU 状态 |
| STATUS v4 | 73 | 当前状态帧，约 1 Hz，末四个数据字节含模块与配置状态 |
| HEALTH v4 | 53 | 设备 UID、版本、复位与故障计数，约 1 Hz |

```
TIM16 采样 → ADC DRDY → 主循环组帧 → DMA 启动 → DMA 完成 → UART/BLE → PC 接收
  ↑            ↑           ↑           ↑           ↑              ↑
sample     adc_drdy    frame      tx_start    tx_done       PC valid frame
counter     counter    counter    counter     counter
```

## 2. MCU 固件侧：16 路诊断计数器

定义于 `Core/Src/main.c`，16 个 `volatile uint32_t` 计数器：

| 计数器 | 递增位置 | 语义 |
|---|---|---|
| `sample_counter` | `HAL_TIM_PeriodElapsedCallback()` | MCU 触发 AD 采样的总次数 (TIM16 周期，100Hz) |
| `adc_drdy_counter` | `HAL_GPIO_EXTI_Callback()` DRDY | ADC 完成单次转换的回调次数 |
| `frame_counter` | 主循环组帧后 | Raw DATA 帧实际组帧并尝试发送的次数 |
| `tx_start_counter` | DMA 启动成功 (HAL_OK) | `HAL_UART_Transmit_DMA()` 返回 HAL_OK |
| `tx_done_counter` | `HAL_UART_TxCpltCallback()` | Raw DATA 帧 DMA 发送完成回调 |
| `tx_busy_counter` | DMA 启动失败 (HAL_BUSY) | DMA 通道被占用时新帧尝试发送 |
| `tx_error_counter` | DMA 返回 HAL_ERROR + UART ErrorCallback | 发送错误累计 |
| `adc_error_counter` | 默认ADC状态机异常 / 高速平均轮次质量 | 默认模式：未知状态；平均模式：该轮少点平均、无新点保持、Uc失败或未及时处理结果，任一发生累计一次 |
| `imu_error_counter` | (预留) | IMU 读取异常 |
| `ppg_fifo_empty_counter` | 主循环 PPG FIFO 读取 | 本轮没有可用样本，包括空读、通信失败和等待恢复 |
| `ppg_fifo_overflow_counter` | 主循环 PPG FIFO 读取 | FIFO 可用样本数 >= 31，逼近溢出 |
| `ppg_fifo_sample_total_counter` | 主循环 PPG FIFO 读取 | 非空周期累计读取到的 FIFO 样本数 |
| `ppg_fifo_nonempty_counter` | 主循环 PPG FIFO 读取 | FIFO 非空读取周期次数 |
| `ppg_fifo_single_sample_counter` | 主循环 PPG FIFO 读取 | 非空但只读取 1 个样本的周期次数 |
| `ppg_fifo_multi_sample_counter` | 主循环 PPG FIFO 读取 | 读取 2 个及以上样本并参与均值的周期次数 |

### 2.1 计数器递增细节

**采样触发级**（`HAL_TIM_PeriodElapsedCallback`）：

```c
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim == &htim16) {
        raw_diag_sample_counter++;
        if ((raw_diag_sample_counter % PPG_SAMPLE_RATE) == 0) {
            raw_diag_status_pending = 1;  // 每秒标记一次 STATUS 待发
        }
        // 触发 ADC 转换 ...
    }
}
```

**ADC DRDY 级**：每次ADC数据就绪中断递增`adc_drdy_counter`。默认模式由状态机default分支递增`adc_error_counter`；高速平均模式按存在降级/失败/处理超期的轮次累计一次。DRDY次数不等于上传帧数，也不保证每次都是被平均使用的新结果（停止连续转换后可能还有尾部事件）。

高速平均模式使用Raw35和STATUS v4的布局。上位机状态CSV追加`AdcErrorDelta`，为两次收到的状态之间ADC累计计数的差值；首次状态只建立基线。`ValidFlag=1`仍仅表示真实收到的Raw行，不保证Ut新鲜或采满10点，无法逐帧识别少点平均和无新点保持。录制解释见[固件手册](../固件烧录与版本使用手册.md)。

**PPG FIFO 级**：

```c
/* 先按指针差尝试读取，sample_count 只计完整成功的样本。 */
if (sample_count == 0) {
    ppg_fifo_empty_counter++;
} else {
    ppg_fifo_sample_total_counter += sample_count;
    ppg_fifo_nonempty_counter++;
    if (sample_count == 1) ppg_fifo_single_sample_counter++;
    else                   ppg_fifo_multi_sample_counter++;
    if (sample_count >= 31) ppg_fifo_overflow_counter++;
}
```

FIFO 空读时复用上一有效均值。持续无样本达到一秒会触发分步恢复，上位机同步检查状态与信号变化。

**组帧与发送级**：

```c
raw_diag_frame_counter++;
HAL_StatusTypeDef tx_status = HAL_UART_Transmit_DMA(&huart2, allData, PACKET_LEN);
if (tx_status == HAL_OK)       → tx_start_counter++
else if (tx_status == HAL_BUSY) → tx_busy_counter++
else                           → tx_error_counter++
raw_packet_seq++;
```

**DMA 完成与错误回调**：`HAL_UART_TxCpltCallback` 中按 `raw_diag_dma_tx_kind` 区分帧类型，仅对 DATA 帧递增 `tx_done_counter`。`HAL_UART_ErrorCallback` 中递增 `tx_error_counter`。

## 3. STATUS 状态帧

### 3.1 帧格式

STATUS 帧头为 `0xAA 0xDD`。下表为 v4，协议定义见 [固件](../../Core/Inc/main.h)及[上位机解析](../../tools/monitor/protocol.py)。

| 偏移 | 字段 | 类型 |
|---|---|---|
| 0-1 | Header | 0xAA, 0xDD |
| 2 | protocol_version | uint8（4） |
| 3-6 | mcu_time_ms | uint32 BE |
| 7-10 | sample_counter | uint32 BE |
| 11-14 | adc_drdy_counter | uint32 BE |
| 15-18 | frame_counter | uint32 BE |
| 19-22 | tx_start_counter | uint32 BE |
| 23-26 | tx_done_counter | uint32 BE |
| 27-30 | tx_busy_counter | uint32 BE |
| 31-34 | tx_error_counter | uint32 BE |
| 35-38 | adc_error_counter | uint32 BE |
| 39-42 | imu_error_counter | uint32 BE |
| 43-46 | ppg_fifo_empty_counter | uint32 BE |
| 47-50 | ppg_fifo_overflow_counter | uint32 BE |
| 51-54 | ppg_fifo_sample_total_counter | uint32 BE |
| 55-58 | ppg_fifo_nonempty_counter | uint32 BE |
| 59-62 | ppg_fifo_single_sample_counter | uint32 BE |
| 63-66 | ppg_fifo_multi_sample_counter | uint32 BE |
| 67 | mimu_state | 0 初始化、1 正常启动、2 重试、3 后台恢复、4 离线 |
| 68 | 采集配置 | 位 1:0 为 PPG 通道 0/1/2，位 3:2 为工作模式 0 三光路、1 血氧、2 绿光，位 4 表示保持蓝牙复位，位 5 表示热膜高速平均 |
| 69 | ppg_fault | 当前 PPG 故障码 |
| 70 | adc_state | 0 等待、1 身份与配置通过、2 身份失败、3 配置不符 |
| 71 | XOR | bytes[2..70] 异或 |
| 72 | 0xCC | 帧尾 |

旧版 v3 的 67–70 是单个大端 uint32 MIMU 状态。旧版 v1/v2 无 `mimu_state`。字节 67 是 bytes[2..66] 的 XOR，字节 68 是帧尾。

### 3.2 HEALTH v4 设备诊断帧

| 偏移 | 内容 | 含义 |
|---|---|---|
| 0–2 | AA DE 04 | 帧头与版本 |
| 3–14 | uid | UIDw0、UIDw1、UIDw2，各 uint32 BE，拼成 24 位十六进制字符串 |
| 15–18 | reset_flags | 启动时 RCC CSR 原值，位 24–31 依次为防火墙、选项字节、引脚、上电或欠压、软件、独立看门狗、窗口看门狗、低功耗复位 |
| 19–22 | ppg_errors | 记录的故障次数，含启动检查、重试和运行期异常 |
| 23–26 | ppg_recoveries | 故障后首次获得有效样本的次数 |
| 27–30 | ppg_lost | 发现溢出时累加的硬件 OVF_COUNTER 读数，受计数饱和和清 FIFO 影响，不能当作精确总丢样数 |
| 31–34 | ppg_empty_run | 当前连续无新样本周期，重配完成或成功读取后清零 |
| 35–38 | adc_timeouts | ADC 启动等待轮次及运行中无 Raw 时的 STATUS 补发次数 |
| 39–40 | last_fault、last_reg | 最近一次 PPG 故障码和寄存器地址，各 uint8，恢复后仍保留 |
| 41–42 | firmware | 采集固件主、次版本号，各 uint8 |
| 43–46 | adc_spi_errors | ADC 常规寄存器与转换读写 HAL 失败累计，高速路径另看降级计数 |
| 47–50 | imu_spi_errors | 加速度及陀螺仪突发读取 HAL 失败累计，含标定阶段 |
| 51–52 | XOR、CC | bytes[2..50] 异或与帧尾 |

四字节计数器均为 uint32 BE。PPG 故障码 0 表示无当前故障，1 为总线低，2 为写地址 NACK，3 为寄存器地址 NACK，4 为读地址 NACK，5 为身份不符，6 为配置不符，7 为连续无样本，8 为非法指针、数据或溢出，9 为恢复时写数据 NACK。结合 last_reg 区分 0xFF 身份、0x04 指针组、0x05 溢出、0x07 数据和配置寄存器。单个状态字段不能单独证明传感器有效。

### 3.3 STATUS 与 HEALTH 发送调度

STATUS 帧由 `HAL_UART_TxCpltCallback` 调度：

1. Raw DATA 帧 DMA 完成后，回调检查 `raw_diag_status_pending`
2. 若有待发 STATUS，在 DATA 完成后顺带启动 STATUS DMA
3. 半秒位置标记 HEALTH。每个 Raw 完成回调最多启动一个诊断 DMA，STATUS 优先，类型 1 为 Raw，2 为诊断。
4. 上电先发 HEALTH 供识别。ADC 身份失败时在启动等待循环报告状态。正常主循环超过 100 ms 未观察到可输出的 ADC 轮次时，可在 UART 空闲时补发诊断，仍以各自的待发标志限频。

115200 波特、8N1 按每字节 10 位估算。正常单帧模式下 Raw + STATUS 占 9.38 ms，Raw + HEALTH 占 7.64 ms，分散在不同的 10 ms 周期内。稳定采集每秒约 3626 字节，不含启动文本、蓝牙封装与额外实验帧。计算未计入中断抖动，需结合实板计数验收。

此设计消除了早期版本中 STATUS 主动抢占 DMA 导致的约 1Hz 系统性 `tx_busy` 缺口。

## 4. Raw DATA 帧内嵌质量信息

每个 35 字节 Raw DATA 帧 (`0xAA 0xBB`) 包含：

| 字段 | 说明 |
|---|---|
| `raw_packet_seq` (bytes[31..32], uint16 BE) | 固件侧采样序号，0-65535 后回绕 |
| XOR 校验 (byte[33]) | bytes[2..32] 异或 |
| 帧尾 0xCC (byte[34]) | 帧尾标识 |

## 5. 计数器守恒诊断法

对齐同一时间段的计数增量，按下表逐段排查：

| 计数差值 | 可能原因 | 优先排查方向 |
|---|---|---|
| `sample_counter` > `frame_counter` | 采样了但未组帧 | 主循环阻塞、状态机卡死 |
| `frame_counter` > `tx_start_counter + tx_busy_counter + tx_error_counter` | 组帧了但发送启动路径不完整 | 计数器覆盖完整性 |
| `tx_busy_counter` 持续增长 | DMA 发送启动被阻塞 | 双缓冲或小环形队列 |
| `tx_error_counter` 增长 | UART/DMA 错误 | UART ErrorCallback、DMA IRQ |
| `tx_start_counter` 与 `tx_done_counter` 不追平 | DMA 完成回调异常 | HAL_UART_TxCpltCallback 和 DMA 中断 |
| `tx_done_counter` > PC received | MCU 发完但 PC 未收到 | UART/BLE 透传链路或 PC 解析 |
| gap 为 1-3 样本 | 短暂拥塞 | 可先靠缓冲优化，后续短缺失插值 |
| gap 成片出现 | 吞吐不足或阻塞 | 优先解决链路瓶颈 |

### 5.1 PC 侧支持判断的额外指标

| 指标 | 计算方式 | 用途 |
|---|---|---|
| `PcMissingAfterTxDone` | `tx_done_delta - pc_received_delta` (基线化) | MCU DMA 完成后到 PC 解析成功之间的缺失量 |
| `PcRawInvalidDelta` | 相邻 STATUS 间新增无效候选帧 | 判断 PC 是否识别到校验失败的 Raw 候选帧 |
| `tx_inflight` | `tx_start_counter - tx_done_counter` | 有多少启动的发送尚未完成 |

判断逻辑：

- gap 出现时 `PcRawInvalidDelta` 同步增加，说明 PC 在该区间识别到了校验失败的候选帧，可进一步核对接收日志与解析。
- `PcRawInvalidDelta` 为 0 只说明没有记录到无效候选帧。帧可能未到达，也可能因帧头损坏等原因未被识别。结合发送计数、接收日志和有线对照定位。

## 6. 上位机侧质量检测

### 6.1 帧级校验（`parse_raw_packet`）

每帧必须通过四级校验：

1. 长度 = 35 字节
2. 帧头 = 0xAA 0xBB
3. 帧尾 = 0xCC
4. XOR 校验 (bytes[2..32])

任一失败则帧被丢弃并计入 `_raw_invalid`。

### 6.2 序号缺口统计（`RawQualityStats.observe`）

支持 uint16 回绕 (模 65536)，计算：

- `missing_before = (sequence - last_sequence) % 65536 - 1`
- `loss_rate = missing_count / expected_count`

### 6.3 录制文件

当前主 CSV 已包含连续的设备样本轴和缺帧占位，链路计数保存在 `_status.csv`。文件名和各列语义见[录制文件格式](../acquisition/原始数据录制文件结构说明.md)。下文历史案例使用当时分开导出的文件。

### 6.4 `NaN` 语义

主 CSV 中缺帧占位行的 `NaN` 表示该样本索引没有收到有效传感器样本。处理时：

- 使用主 CSV 的 100 Hz 设备样本轴定位缺口。
- 滤波、FFT 和模型输入按有效连续区间处理；排除 `ValidFlag=0` 行时保留原样本索引。
- 覆盖 BLE gap 的心率窗口应标记为低可信或在 gap 两侧切分

## 7. 实际诊断案例

来自 2026-04-30 的两次 15 分钟采集反馈分析：

### 7.1 第一次采集

| 指标 | 值 | 诊断 |
|---|---|---|
| `tx_busy_counter` 增量 | ~900 | STATUS 帧主动抢占 UART DMA |
| 1 样本 gap 数量 | 883 | 对应 ~1Hz 的系统性 busy 缺口 |
| `Loss` | 3.56% | |

**修复**：将 STATUS 调度移到 Raw DATA 的 DMA 完成路径。

### 7.2 第二次采集 (修复后)

| 指标 | 值 | 诊断 |
|---|---|---|
| `tx_busy_counter` | 0 | 系统性 busy 已消除 |
| `Loss` | 2.36% (下降约 1 个百分点) | |
| 成片 gap (30-50 样本) | 周期性约 14.7s | 与 HJ-380 BLE DONGLE 蓝灯熄灭吻合 |
| MCU 侧所有计数连续 | 采样/组帧/DMA 无异常 | 剩余丢失在 UART/BLE 透传链路 |

**结论**：剩余缺失优先定位为 HJ-131IMH + HJ-380 BLE 透传链路的周期性短时空窗，非 MCU 固件问题。

### 7.3 2026-05-12 根因确认

后续实测确认，14-15s 周期性断联与 HJ-131IMH 蓝牙从机连接密码认证有关。手册说明：若模块设置了连接密码，主机连接后默认 15s 内必须通过 APP->BLE 通道发送密码，失败或超时会断开连接。通过 `<ST_FACTORY>` 恢复出厂设置并 `<ST_CLEAR_SECRET>` 清空密码后，周期性断联问题消失。

首次 BLE 配置及日常采集的操作见[固件烧录与版本使用手册](../固件烧录与版本使用手册.md)。

## 8. 相关文件索引

| 文件 | 内容 |
|---|---|
| `Core/Inc/main.h` | STATUS 帧常量、协议开关、数据包偏移定义 |
| `Core/Src/main.c` | 诊断计数器声明、递增逻辑、BuildStatusFrame、DMA 回调 |
| `tools/monitor/protocol.py` | StatusPacket 解析、parse_status_packet() |
| `tools/monitor/raw_quality.py` | RawQualityStats 序号缺口统计、STATUS 对照分析 |
| [链路诊断实施计划](../development/plans/2026-04-30-raw-link-diagnostics-phase-a.md) | STATUS 第一阶段历史方案 |
| [录制文件格式](../acquisition/原始数据录制文件结构说明.md) | 当前文件组成、字段语义及缺帧标记 |
