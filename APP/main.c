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

int main()
{
    /* 硬件初始化 */
    MCU_Hardware_Init();
    USER_Sensor_Init();
    USER_NRF_Init();
    USER_FreeRTOS_Init();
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



