#include "stm32f4xx.h"
#include "Periph_Init.h"
#include "USER_Delay.h"

/**
 * @brief 微秒延时
 * 
 * @param time_us 延时时间
 * @note 最大65536【65.536ms】
 */
void USER_Delay_us(uint32_t time_us)
{
    TIM_SetCounter(Delay_func_USE_TIM,0);
    TIM_Cmd(Delay_func_USE_TIM,ENABLE);
    while(TIM_GetCounter(Delay_func_USE_TIM) < time_us);
    TIM_Cmd(Delay_func_USE_TIM,DISABLE);
}

/**
 * @brief 毫秒延时
 * 
 * @param time_ms 延时时间
 */
void USER_Delay_ms(uint32_t time_ms)
{
    for(uint32_t i = 0;i < time_ms;i++)
    {
        USER_Delay_us(1000); // 1ms
    }
}

/**
 * @brief 秒延迟
 * 
 * @param time_s 延时时间
 */
void USER_Delay_s(uint32_t time_s)
{
    for(uint32_t i = 0;i < (time_s*2);i++)
    {
        USER_Delay_us(500000);   // 500ms
    }
}