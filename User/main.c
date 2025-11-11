/* 官方库及驱动函数 */
#include "stm32f4xx.h"
#include <stdbool.h>
/* FreeRTOS库函数 */
#include "FreeRTOS.h"
#include "task.h"
/* 个人库函数 */
#include "Sensor_USER.h"
#include "Periph_Init.h"
#include "Delay_USER.h"
#include "NRF24L01_USER.h"
#include "Task_USER.h"

int main()
{
    /* 硬件初始化 */
    MCU_Hardware_Init();
    USER_Sensor_Init();
    USER_NRF_Init();
    USER_FreeRTOS_Init();
    TIM_Cmd(PID_Eular_USE_TIM, ENABLE);
    /* 开启调度器 */
    vTaskStartScheduler();
    /* 下面正常不会执行到 */
    while (1)
    {
        NVIC_SystemReset(); // 触发系统复位
        // FreeRTOS跑飞错误处理，待添加...
    };
}

