/* 官方库及驱动函数 */
#include "stm32f4xx.h"
#include <stdbool.h>
/* FreeRTOS库函数 */
#include "FreeRTOS.h"
#include "task.h"
/* 个人库函数 */
#include "USER_Sensor.h"
#include "Periph_Init.h"
#include "USER_Delay.h"
#include "USER_NRF24L01.h"
#include "APP_Task.h"
#include "stm32f4xx_usart.h"


#include <stdio.h>

void USART3_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    /* 1. 使能 USART3 和 GPIOB 时钟 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

    /* 2. 复用功能映射：PB10 -> USART3_TX，PB11 -> USART3_RX */
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource10, GPIO_AF_USART3);  // AF7
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource11, GPIO_AF_USART3);

    /* 3. 配置 GPIO 引脚模式 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_10 | GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;      // 复用功能
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;     // 推挽输出（TX）
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;      // 上拉（RX 可选）
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* 4. 配置 USART3 参数 */
    USART_InitStructure.USART_BaudRate            = baudrate;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(USART3, &USART_InitStructure);

    /* 5. 使能 USART3 */
    USART_Cmd(USART3, ENABLE);
}

int fputc(int ch, FILE *f)
{
    /* 阻塞发送一个字节 */
    USART_SendData(USART3, (uint8_t)ch);
    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
    return ch;
}


int main()
{
    /* 硬件初始化 */
    MCU_Hardware_Init();
    USER_Sensor_Init();
    USER_NRF_Init();
    USER_FreeRTOS_Init();
    USART3_Init(921600);
    PID_EULAR_TIM_START();
    /* 开启调度器 */
    vTaskStartScheduler();
    /* 下面正常不会执行到 */
    while (1)
    {
        NVIC_SystemReset(); // 触发系统复位
        // FreeRTOS跑飞错误处理，待添加...
    };
}
