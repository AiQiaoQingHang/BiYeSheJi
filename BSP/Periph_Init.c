#include "Periph_Init.h"
#include "stm32f4xx.h"
#include "USER_Sensor.h"
#include "USER_ESP_USART.h"

static void All_Clock_Init(void);                 // 开时钟
static void ICM_Hardware_Init(void);              // ICM外设初始化
static void NRF_Hardware_Init(void);              // NRF外设初始化
static void PWM_Hardware_Init(void);              // PWM外设初始化
static void PID_Eular_Hardware_Init(void);        // PID计算外设初始化
static void Delay_Func_Hardware_Init(void);       // 延时函数外设初始化
static void ADC_Bat_Init(void);                   // 电池电压采集外设初始化
static void UART1_DMA_Init(void);                 // ESP32S3串口DMA初始化
static void ESP32S3_UART_Init(uint32_t BaudRate); // ESP32S3通信串口外设初始化

/**
 * @brief MCU外设初始化
 *
 */
void MCU_Hardware_Init(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4); // FreeRTOS不需要响应优先级
    All_Clock_Init();
    ICM_Hardware_Init();
    NRF_Hardware_Init();
    PWM_Hardware_Init();
    ADC_Bat_Init();
    PID_Eular_Hardware_Init();
    Delay_Func_Hardware_Init();
    ESP32S3_UART_Init(9600);
}

/**
 * @brief 开启所有所需时钟
 *
 */
static void All_Clock_Init(void)
{
    /* GPIO时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE); // PWM、ESP32UART
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE); // 六轴GPIO,NRF GPIO
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE); // ADC_Bat
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE); // NRF GPIO,
    /* 外设时钟 */
    /* APB1 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE); // 六轴IIC
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE); // 延迟函数定时器
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE); // PID,解算欧拉角定时器
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE); // PWM
    /* AHB1 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE); // DMA1,六轴
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE); // DMA2,USART1
    /* APB2 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1, ENABLE);   // NRF
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE); // NRF
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);   // ADC_Bat
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE); // ESP32UART
}

/**
 * @brief 六轴外设初始化
 *
 */
static void ICM_Hardware_Init(void)
{
    // PB6-SCL  PB7-SDA
    GPIO_InitTypeDef Gyroscope_GPIO_Initstruct = {
        .GPIO_Mode = GPIO_Mode_AF,
        .GPIO_OType = GPIO_OType_OD,
        .GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7,
        .GPIO_PuPd = GPIO_PuPd_UP,
        .GPIO_Speed = GPIO_Speed_100MHz,
    };
    GPIO_Init(GPIOB, &Gyroscope_GPIO_Initstruct);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_I2C1);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_I2C1);

    I2C_InitTypeDef ICM_IIC_Initstruct = {
        .I2C_Ack = I2C_Ack_Enable,
        .I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit,
        .I2C_ClockSpeed = (100 * 1000),
        .I2C_DutyCycle = I2C_DutyCycle_2,
        .I2C_Mode = I2C_Mode_I2C,
        .I2C_OwnAddress1 = 0x00,
    };
    I2C_DeInit(ICM_USE_IIC); // 先复位
    I2C_Init(ICM_USE_IIC, &ICM_IIC_Initstruct);
    I2C_AcknowledgeConfig(ICM_USE_IIC, ENABLE);
    I2C_DMACmd(ICM_USE_IIC, ENABLE);
    I2C_Cmd(ICM_USE_IIC, ENABLE);
    while (I2C_GetFlagStatus(ICM_USE_IIC, I2C_FLAG_BUSY))
    {
    };
}

/**
 * @brief NRF外设初始化
 *
 */
static void NRF_Hardware_Init(void)
{
    // PE2-CE  PE3-CS  PE4-IRQ  PB3-SCK  PB4-MISO  PB5-MOSI
    // PE2-CE  PE3-CS
    GPIO_InitTypeDef NRF_CE_CS_GPIO_Initstruct = {
        .GPIO_Mode = GPIO_Mode_OUT,
        .GPIO_OType = GPIO_OType_PP,
        .GPIO_Pin = GPIO_Pin_2 | GPIO_Pin_3,
        .GPIO_PuPd = GPIO_PuPd_NOPULL,
        .GPIO_Speed = GPIO_Speed_50MHz,
    };
    GPIO_Init(GPIOE, &NRF_CE_CS_GPIO_Initstruct);
    GPIO_WriteBit(GPIOE, GPIO_Pin_2, Bit_RESET); // CE高电平有效，默认低电平
    GPIO_WriteBit(GPIOE, GPIO_Pin_3, Bit_SET);   // CS低电平有效，默认高电平
    // PE4-IRQ
    GPIO_InitTypeDef NRF_IRQ_GPIO_Initstruct = {
        .GPIO_Mode = GPIO_Mode_IN,
        .GPIO_Pin = GPIO_Pin_4,
        .GPIO_Speed = GPIO_Speed_50MHz,
        .GPIO_PuPd = GPIO_PuPd_UP, // NRF中断低电平有效
    };
    GPIO_Init(GPIOE, &NRF_IRQ_GPIO_Initstruct);
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOE, EXTI_PinSource4);
    EXTI_InitTypeDef NRF_IRQ_EXTI_Initstruct = {
        .EXTI_Line = EXTI_Line4,
        .EXTI_LineCmd = ENABLE,
        .EXTI_Mode = EXTI_Mode_Interrupt,
        .EXTI_Trigger = EXTI_Trigger_Falling,
    };
    EXTI_Init(&NRF_IRQ_EXTI_Initstruct);
    NVIC_InitTypeDef NRF_IRQ_NVIC_Initstruct = {
        .NVIC_IRQChannel = EXTI4_IRQn,
        .NVIC_IRQChannelCmd = ENABLE,
        .NVIC_IRQChannelPreemptionPriority = IRQ_PRIORITY_NRF_EXTI,
        .NVIC_IRQChannelSubPriority = 0,
    };
    NVIC_Init(&NRF_IRQ_NVIC_Initstruct);
    // PB3-SCK  PB5-MOSI
    GPIO_InitTypeDef NRF_SCK_MISO_GPIO_Initstruct = {
        .GPIO_Mode = GPIO_Mode_AF,
        .GPIO_OType = GPIO_OType_PP,
        .GPIO_Pin = GPIO_Pin_3 | GPIO_Pin_5,
        .GPIO_PuPd = GPIO_PuPd_NOPULL,
        .GPIO_Speed = GPIO_Speed_50MHz,
    };
    GPIO_Init(GPIOB, &NRF_SCK_MISO_GPIO_Initstruct);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource3, GPIO_AF_SPI1);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource5, GPIO_AF_SPI1);
    // PB4-MISO
    GPIO_InitTypeDef NRF_MISO_GPIO_Initstruct = {
        .GPIO_Mode = GPIO_Mode_AF,
        .GPIO_Pin = GPIO_Pin_4,
        .GPIO_PuPd = GPIO_PuPd_NOPULL,
        .GPIO_Speed = GPIO_Speed_50MHz,
    };
    GPIO_Init(GPIOB, &NRF_MISO_GPIO_Initstruct);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource4, GPIO_AF_SPI1);

    SPI_InitTypeDef NRF_SPI_Initstruct = {
        .SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_16, // 84 / 16 = 5Mhz，84 / 8 = 10.5Mhz，NRF最大支持【10Mbits】，实测10.5Mhz也可以
        .SPI_CPHA = SPI_CPHA_1Edge,
        .SPI_CPOL = SPI_CPOL_Low,
        .SPI_DataSize = SPI_DataSize_8b,
        .SPI_Direction = SPI_Direction_2Lines_FullDuplex,
        .SPI_FirstBit = SPI_FirstBit_MSB,
        .SPI_Mode = SPI_Mode_Master,
        .SPI_NSS = SPI_NSS_Soft,
    };
    SPI_Init(NRF_USE_SPI, &NRF_SPI_Initstruct);
    SPI_Cmd(NRF_USE_SPI, ENABLE);
}

/**
 * @brief 六轴DMA初始化
 *
 */
void ICM_DMA_Init()
{
    /* DMA1_Channel_1  Stream0 */
    DMA_InitTypeDef ICM_DMA_Initstruct =
        {
            .DMA_BufferSize = ICM_DATA_SIZE,
            .DMA_Channel = DMA_Channel_1,
            .DMA_DIR = DMA_DIR_PeripheralToMemory,
            .DMA_Mode = DMA_Mode_Normal,

            .DMA_FIFOMode = DMA_FIFOMode_Disable,
            .DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull,

            .DMA_Memory0BaseAddr = (uint32_t)&Sensor_Drv.ICM->ICM_Data_Buf,
            .DMA_MemoryDataSize = DMA_MemoryDataSize_Byte,
            .DMA_MemoryInc = DMA_MemoryInc_Enable,

            .DMA_PeripheralBaseAddr = (uint32_t)&I2C1->DR,
            .DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte,
            .DMA_PeripheralInc = DMA_PeripheralInc_Disable,

            .DMA_Priority = DMA_Priority_VeryHigh,
            .DMA_MemoryBurst = DMA_MemoryBurst_Single,
            .DMA_PeripheralBurst = DMA_PeripheralBurst_Single,
        };
    DMA_Init(ICM_DMA_USE, &ICM_DMA_Initstruct);
    DMA_ITConfig(ICM_DMA_USE, DMA_IT_TC, ENABLE);
    DMA_Cmd(ICM_DMA_USE, DISABLE);
    NVIC_InitTypeDef ICM_DMA_NVIC_Initstruct = {
        .NVIC_IRQChannel = DMA1_Stream0_IRQn,
        .NVIC_IRQChannelCmd = ENABLE,
        .NVIC_IRQChannelPreemptionPriority = IRQ_PRIORITY_ICM_DMA, // 抢占优先级 7
        .NVIC_IRQChannelSubPriority = 0,
    };
    NVIC_Init(&ICM_DMA_NVIC_Initstruct);
}

/**
 * @brief PWM波外设初始化
 *
 */
static void PWM_Hardware_Init(void)
{
    // PA0-TIM2CH1  PA1-TIM2CH2  PA2-TIM2CH3  PA3-TIM2CH4
    GPIO_InitTypeDef TIM2_CH_GPIO_Initstruct = {
        .GPIO_Mode = GPIO_Mode_AF,
        .GPIO_OType = GPIO_OType_PP,
        .GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3,
        .GPIO_PuPd = GPIO_PuPd_NOPULL,
        .GPIO_Speed = GPIO_Speed_100MHz,
    };
    GPIO_Init(GPIOA, &TIM2_CH_GPIO_Initstruct);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_TIM2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_TIM2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_TIM2);

    TIM_TimeBaseInitTypeDef PWM_TIMBase_Initstruct = {
        .TIM_CounterMode = TIM_CounterMode_Up,
        .TIM_Prescaler = (42 - 1),   // (42 / 42 ) = 1Mhz,1us计数一次，PWM频率
        .TIM_Period = PWM_MAX_COUNT, // 1ms  // PWM分辨率，占空比
        .TIM_RepetitionCounter = 0,
    };
    TIM_TimeBaseInit(PWM_USE_TIM, &PWM_TIMBase_Initstruct);
    TIM_OCInitTypeDef PWM_TIMOC_Initstruct = {
        .TIM_OCIdleState = TIM_OCIdleState_Reset,
        .TIM_OCMode = TIM_OCMode_PWM1,
        .TIM_OCPolarity = TIM_OCPolarity_High,
        .TIM_OutputState = TIM_OutputState_Enable,
        .TIM_Pulse = 0, // CCR = 0;
    };
    TIM_OC1PreloadConfig(PWM_USE_TIM, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(PWM_USE_TIM, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(PWM_USE_TIM, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(PWM_USE_TIM, TIM_OCPreload_Enable);
    TIM_OC1Init(PWM_USE_TIM, &PWM_TIMOC_Initstruct);
    TIM_OC2Init(PWM_USE_TIM, &PWM_TIMOC_Initstruct);
    TIM_OC3Init(PWM_USE_TIM, &PWM_TIMOC_Initstruct);
    TIM_OC4Init(PWM_USE_TIM, &PWM_TIMOC_Initstruct);
    TIM_Cmd(PWM_USE_TIM, ENABLE);
}

/**
 * @brief PID计算与欧拉角解算外设初始化
 *
 */
static void PID_Eular_Hardware_Init(void)
{
    TIM_TimeBaseInitTypeDef PID_Eular_TIM_Initstruct = {
        .TIM_CounterMode = TIM_CounterMode_Up,
        .TIM_RepetitionCounter = 0,
        .TIM_Prescaler = (42 - 1), // 42 / 42 = 1Mhz
        .TIM_Period = (5000 - 1),  // 5ms
    };
    TIM_TimeBaseInit(PID_Eular_USE_TIM, &PID_Eular_TIM_Initstruct);
    TIM_ClearITPendingBit(PID_Eular_USE_TIM, TIM_IT_Update);
    TIM_ITConfig(PID_Eular_USE_TIM, TIM_IT_Update, ENABLE);
    TIM_Cmd(PID_Eular_USE_TIM, DISABLE);
    NVIC_InitTypeDef PID_Eular_NVIC_Initstruct = {
        .NVIC_IRQChannel = TIM7_IRQn,
        .NVIC_IRQChannelCmd = ENABLE,
        .NVIC_IRQChannelPreemptionPriority = IRQ_PRIORITY_PID_EULAR_TIM7, // 最高优先级，FreeRTOS使用ISR
        .NVIC_IRQChannelSubPriority = 0,
    };
    NVIC_Init(&PID_Eular_NVIC_Initstruct);
}

/**
 * @brief 延迟函数外设初始化
 *
 */
static void Delay_Func_Hardware_Init(void)
{
    TIM_TimeBaseInitTypeDef Delay_func_TIM_Initstruct = {
        .TIM_CounterMode = TIM_CounterMode_Up,
        .TIM_RepetitionCounter = 0,
        .TIM_Prescaler = (42 - 1), // 42 / 42 = 1Mhz
        .TIM_Period = 0xFFFF,
    };
    TIM_TimeBaseInit(Delay_func_USE_TIM, &Delay_func_TIM_Initstruct);
    TIM_Cmd(Delay_func_USE_TIM, DISABLE);
}

/**
 * @brief 电池电压采集外设初始化
 *
 */
static void ADC_Bat_Init(void)
{
    // PC4-ADC_IN14
    GPIO_InitTypeDef ADC_Bat_GPIO_Initstruct = {
        .GPIO_Mode = GPIO_Mode_AIN,
        .GPIO_Pin = GPIO_Pin_4,
        .GPIO_PuPd = GPIO_PuPd_NOPULL,
        .GPIO_Speed = GPIO_Speed_2MHz,
    };
    GPIO_Init(GPIOC, &ADC_Bat_GPIO_Initstruct);
    // ADC1_IN14
    ADC_CommonInitTypeDef ADC_Bat_ADC_Common_Initstruct = {
        .ADC_DMAAccessMode = ADC_DMAAccessMode_Disabled,
        .ADC_Mode = ADC_Mode_Independent,
        .ADC_Prescaler = ADC_Prescaler_Div4, // 84 / 4 = 21Mhz
        .ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_12Cycles,
    };
    ADC_CommonInit(&ADC_Bat_ADC_Common_Initstruct);
    ADC_InitTypeDef ADC_Bat_ADC_Initstruct = {
        .ADC_ContinuousConvMode = DISABLE,
        .ADC_DataAlign = ADC_DataAlign_Right,
        .ADC_NbrOfConversion = 1,
        .ADC_Resolution = ADC_Resolution_12b,
        .ADC_ScanConvMode = DISABLE,
    };
    ADC_Init(ADC_BAT_USE_ADC, &ADC_Bat_ADC_Initstruct);
    ADC_RegularChannelConfig(ADC_BAT_USE_ADC, ADC_Channel_14, 1, ADC_SampleTime_56Cycles);
    ADC_ITConfig(ADC_BAT_USE_ADC, ADC_IT_EOC, ENABLE);
    NVIC_InitTypeDef ADC_Bat_NVIC_Initstruct = {
        .NVIC_IRQChannel = ADC_IRQn,
        .NVIC_IRQChannelCmd = ENABLE,
        .NVIC_IRQChannelPreemptionPriority = IRQ_PRIORITY_ADC_BAT,
        .NVIC_IRQChannelSubPriority = 0,
    };
    NVIC_Init(&ADC_Bat_NVIC_Initstruct);
    ADC_Cmd(ADC_BAT_USE_ADC, ENABLE);
}

/**
 * @brief ESP32S3通信串口外设初始化
 *
 * @param BaudRate 波特率
 */
static void ESP32S3_UART_Init(uint32_t BaudRate)
{
    // PA9-Tx
    GPIO_InitTypeDef TX_GPIO_InitStructure = {
        .GPIO_Mode = GPIO_Mode_AF,
        .GPIO_OType = GPIO_OType_PP,
        .GPIO_Speed = GPIO_Speed_50MHz,
        .GPIO_PuPd = GPIO_PuPd_UP,
        .GPIO_Pin = GPIO_Pin_9,
    };
    GPIO_Init(GPIOA, &TX_GPIO_InitStructure);
    // PA10-Rx
    GPIO_InitTypeDef RX_GPIO_InitStructure = {
        .GPIO_Mode = GPIO_Mode_AF,
        .GPIO_PuPd = GPIO_PuPd_UP,
        .GPIO_Pin = GPIO_Pin_10,
    };
    GPIO_Init(GPIOA, &RX_GPIO_InitStructure);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    // 配置串口参数
    USART_InitTypeDef USART_InitStructure = {
        .USART_BaudRate = BaudRate,                                  // 波特率
        .USART_WordLength = USART_WordLength_8b,                     // 8位数据
        .USART_StopBits = USART_StopBits_1,                          // 1位停止位
        .USART_Parity = USART_Parity_No,                             // 无奇偶校验
        .USART_HardwareFlowControl = USART_HardwareFlowControl_None, // 无硬件流控
        .USART_Mode = USART_Mode_Rx | USART_Mode_Tx,                 // 收发模式
    };
    USART_Init(ESP_USE_USART, &USART_InitStructure);
    USART_ITConfig(ESP_USE_USART, USART_IT_IDLE, ENABLE);
    USART_DMACmd(ESP_USE_USART, USART_DMAReq_Rx, ENABLE);
    USART_DMACmd(ESP_USE_USART, USART_DMAReq_Tx, ENABLE);
    NVIC_InitTypeDef USART_NVIV_Initstruct = {
        .NVIC_IRQChannel = USART1_IRQn,
        .NVIC_IRQChannelCmd = ENABLE,
        .NVIC_IRQChannelPreemptionPriority = IRQ_PRIORITY_UART1,
        .NVIC_IRQChannelSubPriority = 0,
    };
    NVIC_Init(&USART_NVIV_Initstruct);
    (void)USART1->SR;
    (void)USART1->DR;
    USART_ClearITPendingBit(USART1, USART_IT_IDLE);
    USART_Cmd(ESP_USE_USART, ENABLE);
    UART1_DMA_Init();
}

void UART1_DMA_Init(void)
{
    /* DMA2_Channel_4_Stream2（Rx） */
    DMA_InitTypeDef USART1Rx_DMA_Initstruct = {
        .DMA_BufferSize = ESP_USART_RXDMA_COUNT,
        .DMA_Channel = DMA_Channel_4,
        .DMA_DIR = DMA_DIR_PeripheralToMemory,
        .DMA_Mode = DMA_Mode_Circular,

        .DMA_FIFOMode = DMA_FIFOMode_Disable,
        .DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull,

        .DMA_Memory0BaseAddr = (uint32_t)USART1_Handle.Rx_Buf[USART1_Handle.Rx_Index],
        .DMA_MemoryDataSize = DMA_MemoryDataSize_Byte,
        .DMA_MemoryInc = DMA_MemoryInc_Enable,

        .DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR,
        .DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte,
        .DMA_PeripheralInc = DMA_PeripheralInc_Disable,

        .DMA_Priority = DMA_Priority_VeryHigh,
        .DMA_MemoryBurst = DMA_MemoryBurst_Single,
        .DMA_PeripheralBurst = DMA_PeripheralBurst_Single,
    };
    DMA_Init(ESP_USART_RXDMA_USE, &USART1Rx_DMA_Initstruct);
    DMA_Cmd(ESP_USART_RXDMA_USE, ENABLE);

    /* DMA2_Channel_4_Stream7（Tx） */
    DMA_InitTypeDef USART1Tx_DMA_Initstruct = {
        .DMA_BufferSize = 0,
        .DMA_Channel = DMA_Channel_4,
        .DMA_DIR = DMA_DIR_MemoryToPeripheral,
        .DMA_Mode = DMA_Mode_Normal,

        .DMA_FIFOMode = DMA_FIFOMode_Disable,
        .DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull,

        .DMA_Memory0BaseAddr = (uint32_t)0,
        .DMA_MemoryDataSize = DMA_MemoryDataSize_Byte,
        .DMA_MemoryInc = DMA_MemoryInc_Enable,

        .DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR,
        .DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte,
        .DMA_PeripheralInc = DMA_PeripheralInc_Disable,

        .DMA_Priority = DMA_Priority_VeryHigh,
        .DMA_MemoryBurst = DMA_MemoryBurst_Single,
        .DMA_PeripheralBurst = DMA_PeripheralBurst_Single,
    };
    DMA_Init(ESP_USART_TXDMA_USE, &USART1Tx_DMA_Initstruct);
    DMA_ITConfig(ESP_USART_TXDMA_USE, DMA_IT_TC, ENABLE);
    NVIC_InitTypeDef DMA_NVIV_Initstruct = {
        .NVIC_IRQChannel = DMA2_Stream7_IRQn,
        .NVIC_IRQChannelCmd = ENABLE,
        .NVIC_IRQChannelPreemptionPriority = IRQ_PRIORITY_UART1,
        .NVIC_IRQChannelSubPriority = 0,
    };
    NVIC_Init(&DMA_NVIV_Initstruct);
    DMA_Cmd(ESP_USART_TXDMA_USE, DISABLE);
}
