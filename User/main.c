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

#include <stdio.h>
void USART1_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    // 1. 使能时钟
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);  // USART1的TX(PA9), RX(PA10)
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE); // USART1挂在APB2总线[citation:10]

    // 2. 配置GPIO为复用功能
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF; // 复用模式
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; // 推挽输出
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;   // 上拉
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // 3. 将GPIO引脚映射到USART功能
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    // 4. 配置串口参数
    USART_InitStructure.USART_BaudRate = baudrate;                                  // 波特率，如115200
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;                     // 8位数据
    USART_InitStructure.USART_StopBits = USART_StopBits_1;                          // 1位停止位
    USART_InitStructure.USART_Parity = USART_Parity_No;                             // 无奇偶校验
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; // 无硬件流控
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;                 // 收发模式
    USART_Init(USART1, &USART_InitStructure);

    // 5. 使能串口
    USART_Cmd(USART1, ENABLE);
}
#include "stm32f4xx.h"

int fputc(int ch, FILE *p)
{
    USART_SendData(USART1,ch);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    };
    return ch;
}

int main()
{
    /* 硬件初始化 */
    MCU_Hardware_Init();
    USER_Sensor_Init();
    USER_NRF_Init();
    USER_FreeRTOS_Init();
    PID_EUlAR_TIM_START();
    //USART1_Init(9600);
    /* 开启调度器 */
    vTaskStartScheduler();
    /* 下面正常不会执行到 */
    while (1)
    {
        NVIC_SystemReset(); // 触发系统复位
        // FreeRTOS跑飞错误处理，待添加...
    };
}
