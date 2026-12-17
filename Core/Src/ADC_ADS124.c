#include "ADC_ADS124.h"
#include "hotfilm_average.h"
#include "tim.h"

extern uint8_t DIN[4];
extern uint8_t DOUT[4];
extern volatile uint8_t ADC_1to4Voltage_flag;

static volatile uint32_t spi_errors;

uint32_t ADC_SpiErrors(void)
{
    return spi_errors;
}

// 读取adc寄存器的值 (阻塞式, 仅3字节, 避免DMA栈缓冲区生命周期问题)
void ADC_RREG(uint8_t Address_Reg, uint8_t *rxData){
	uint8_t spiTxData[3] = {0};
	spiTxData[0] = 0x20 | Address_Reg;
	if (HAL_SPI_TransmitReceive(&hspi1, spiTxData, rxData, 3, 0xffff) != HAL_OK) spi_errors++;
}


// 写入adc寄存器的值 (阻塞式)
void ADC_WREG(uint8_t Address_Reg, uint8_t txData){
	uint8_t spiTxData[3] = {0};
	spiTxData[0] = 0x40 | Address_Reg;
	spiTxData[2] = txData;
	uint8_t spiRxData[3] = {0};
	if (HAL_SPI_TransmitReceive(&hspi1, spiTxData, spiRxData, 3, 0xffff) != HAL_OK) spi_errors++;
}


// RDATA  读取电压转换值
void ADC_RDATA(uint8_t *pRxData){
	uint8_t pRxBuf[4] = {0};  //用于接收4个字节的数据，其中第1个字节没用，后3个字节去前2个字节用于传输
	if (HAL_SPI_TransmitReceive(&hspi1, DIN, pRxBuf, 4, 0xffff) != HAL_OK) spi_errors++;
	*pRxData = pRxBuf[1];
	pRxData++;
	*pRxData = pRxBuf[2];
}


//读取AIN0~AIN3的电压 正端用AIN0~3，负端用AINCOM，这样可以保证电压在-2.5V~+2.5V
void ADC_1to4Voltage(void){
	switch(ADC_1to4Voltage_flag){
			case 0:
				ADC_1to4Voltage_flag = 1;
				HAL_GPIO_WritePin(GPIOA, SPI1_NSS_Pin, GPIO_PIN_RESET);
				ADC_WREG(ADC_MUX_REG, 0X0C);
				HAL_GPIO_WritePin(GPIOA, START_CONV_Pin, GPIO_PIN_SET);   // START/SYNC拉高，开始转换
				break;
			case 1:
				ADC_1to4Voltage_flag = 2;
				HAL_GPIO_WritePin(GPIOA, SPI1_NSS_Pin, GPIO_PIN_RESET);
				ADC_WREG(ADC_MUX_REG, 0X1C);
				HAL_GPIO_WritePin(GPIOA, START_CONV_Pin, GPIO_PIN_SET);   // START/SYNC拉高，开始转换
				break; 
			case 2:
				ADC_1to4Voltage_flag = 3;
				HAL_GPIO_WritePin(GPIOA, SPI1_NSS_Pin, GPIO_PIN_RESET);
				ADC_WREG(ADC_MUX_REG, 0X2C);
				HAL_GPIO_WritePin(GPIOA, START_CONV_Pin, GPIO_PIN_SET);   // START/SYNC拉高，开始转换
				break; 
			case 3:
				ADC_1to4Voltage_flag = 0;
				HAL_GPIO_WritePin(GPIOA, SPI1_NSS_Pin, GPIO_PIN_RESET);
				ADC_WREG(ADC_MUX_REG, 0X3C);
				HAL_GPIO_WritePin(GPIOA, START_CONV_Pin, GPIO_PIN_SET);   // START/SYNC拉高，开始转换
				break; 
			default: 
				 ADC_1to4Voltage_flag = 4;
	}
}


// ADC ADS124S06初始化
void ADC_Init(void){  
	//将DRDY设置为下降沿触发中断，在中断内用direct read法读取电压值
	//下降沿触发中断已经在MX_GPIO_Init()设置好了，中断回调函数为HAL_GPIO_EXTI_Callback()
	
	//SPI1_NSS_Pin设为0，选通ADC
	HAL_GPIO_WritePin(GPIOA, SPI1_NSS_Pin, GPIO_PIN_RESET);
	HAL_Delay(1);
	
	// 上电之后reset一下
	HAL_GPIO_WritePin(GPIOA, AD_RESET_Pin, GPIO_PIN_RESET);
	HAL_Delay(1);
	HAL_GPIO_WritePin(GPIOA, AD_RESET_Pin, GPIO_PIN_SET);
	HAL_Delay(10);  // 等待 ADS124S06 复位完成 (约 1ms @ FCLK=4.096MHz)

	// 检查STATUS RDY是否为0, 为0表示adc ready, 最多重试10次
	uint8_t RxData_ADC[3] = {0};
	uint8_t retry = 0;
	ADC_RREG(ADC_STATUS_REG, RxData_ADC);

	while((RxData_ADC[2] & 0x40) != 0 && retry < 10){
		HAL_GPIO_WritePin(GPIOA, AD_RESET_Pin, GPIO_PIN_RESET);
		HAL_Delay(5);
		HAL_GPIO_WritePin(GPIOA, AD_RESET_Pin, GPIO_PIN_SET);
		HAL_Delay(10);  // 复位后等待 ADC 就绪
		ADC_RREG(ADC_STATUS_REG, RxData_ADC);
		retry++;
	}
	
	//给STATUS FL_POR置0，Indicates Register  has  been  cleared  and  no  POR  event  has  occurred
	HAL_Delay(1);
	ADC_WREG(ADC_STATUS_REG, 0X00);
	
	//MUXP设为AIN5(5号连地), MUXN设为AINCOM（剪断了，现在飞线接2.5v）
	HAL_Delay(1);     
	ADC_WREG(ADC_MUX_REG, 0X3C);
	
	//设置PGA 关闭掉
	HAL_Delay(1);
	ADC_WREG(ADC_GSET_REG, 0x00);  
	
	// sinc3：原方式为2000SPS单次转换；高速平均方式为4000SPS连续转换。
	HAL_Delay(1);
	ADC_WREG(ADC_RATE_REG, HOTFILM_ADC_RATE_VALUE);
	
	//设置参考电压，内部2.5V，常开
	HAL_Delay(1);
	ADC_WREG(ADC_RCON_REG, 0x3A);
	
	//设置偏置电压，不连
	HAL_Delay(1);
	ADC_WREG(ADC_BIAS_REG, 0x00);
	
	//设置system control ，关掉测试项
	HAL_Delay(1);
	ADC_WREG(ADC_SCON_REG, 0x10);
	HAL_Delay(1);

	//CS拉高
	HAL_GPIO_WritePin(GPIOA, SPI1_NSS_Pin, GPIO_PIN_SET);
	HAL_Delay(1);

}



//检查adc是否正常连接
uint8_t ADC_check(void){
	uint8_t rxDataaa[3] = {0};
	HAL_GPIO_WritePin(GPIOA, SPI1_NSS_Pin, GPIO_PIN_RESET);   // ADC CS选中
	
	ADC_RREG(ADC_ID_REG, rxDataaa);    //读取ADC_ID_REG寄存器的值，ads124s06的值是0x01 
	HAL_Delay(1);
	
	if((rxDataaa[2] & 0x01) == 1)
		return 1;
	else
		return 0;
}

#if HOTFILM_FAST_AVERAGE
static uint32_t hf_window_start;

void HF_ADC_InitIO(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    SET_BIT(SPI1->CR2, SPI_CR2_FRXTH);
    SET_BIT(TIM15->CR1, TIM_CR1_OPM);
    HF_ADC_StopChannel();
}

/* SysTick优先级低于ADC中断，不能依靠HAL毫秒超时退出故障ISR。
 * 用CPU周期限制整次事务为100us；仅新模式使用此8位SPI短事务。 */
static uint8_t HF_SPI_Exchange(const uint8_t *tx, uint8_t *rx, uint8_t length)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t budget = (SystemCoreClock / 1000000U) * 100U;
    __HAL_SPI_ENABLE(&hspi1);
    for (uint8_t i = 0; i < length; ++i) {
        while (!(SPI1->SR & SPI_SR_TXE)) {
            if ((uint32_t)(DWT->CYCCNT - start) >= budget) goto failed;
        }
        *(__IO uint8_t *)&SPI1->DR = tx[i];
        while (!(SPI1->SR & SPI_SR_RXNE)) {
            if ((uint32_t)(DWT->CYCCNT - start) >= budget) goto failed;
        }
        rx[i] = *(__IO uint8_t *)&SPI1->DR;
    }
    while (SPI1->SR & SPI_SR_BSY) {
        if ((uint32_t)(DWT->CYCCNT - start) >= budget) goto failed;
    }
    return 1;
failed:
    __HAL_SPI_DISABLE(&hspi1);
    /* 最多清空4字节RX FIFO，不引入另一个无界等待。 */
    for (uint8_t i = 0; i < 4 && (SPI1->SR & SPI_SR_RXNE); ++i) {
        (void)*(__IO uint8_t *)&SPI1->DR;
    }
    __HAL_SPI_CLEAR_OVRFLAG(&hspi1);
    return 0;
}

void HF_ADC_StopChannel(void)
{
    HAL_TIM_Base_Stop_IT(&htim15);
    __HAL_TIM_CLEAR_FLAG(&htim15, TIM_FLAG_UPDATE);
    HAL_GPIO_WritePin(START_CONV_GPIO_Port, START_CONV_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port, SPI1_NSS_Pin, GPIO_PIN_SET);
}

uint8_t HF_ADC_StartChannel(uint8_t mux, uint16_t window_us)
{
    uint8_t tx[] = {(uint8_t)(0x40U | ADC_MUX_REG), 0, mux}, rx[3];
    HF_ADC_StopChannel();
    HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port, SPI1_NSS_Pin, GPIO_PIN_RESET);
    uint8_t ok = HF_SPI_Exchange(tx, rx, sizeof(tx));
    HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port, SPI1_NSS_Pin, GPIO_PIN_SET);
    if (!ok) return 0;
    /* 低->高重新同步滤波器；丢弃旧通道的待处理中断。 */
    __HAL_GPIO_EXTI_CLEAR_IT(DRDY_Pin);
    hf_window_start = DWT->CYCCNT;
    HAL_GPIO_WritePin(START_CONV_GPIO_Port, START_CONV_Pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COUNTER(&htim15, 0);
    __HAL_TIM_SET_AUTORELOAD(&htim15, window_us - 1U);
    __HAL_TIM_CLEAR_FLAG(&htim15, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&htim15) != HAL_OK) {
        HF_ADC_StopChannel();
        return 0;
    }
    return 1;
}

uint8_t HF_ADC_ReadSample(int32_t *value)
{
    /* STOP允许当前转换结束；重启后过早到达的旧DRDY不能算新通道结果。
     * sinc3/4000SPS首点约961us，850us门限保留时钟误差余量。 */
    if ((uint32_t)(DWT->CYCCNT - hf_window_start) < (SystemCoreClock / 1000000U) * 850U)
        return 2;
    const uint8_t tx[] = {0x12, 0, 0, 0};
    uint8_t rx[4];
    HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port, SPI1_NSS_Pin, GPIO_PIN_RESET);
    uint8_t ok = HF_SPI_Exchange(tx, rx, sizeof(tx));
    HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port, SPI1_NSS_Pin, GPIO_PIN_SET);
    if (!ok) return 0;
    uint32_t code = ((uint32_t)rx[1] << 16) | ((uint32_t)rx[2] << 8) | rx[3];
    *value = (int32_t)(code & 0x7FFFFFU) - (int32_t)(code & 0x800000U);
    return 1;
}
#endif
