#ifndef PERIPH_INIT_H
#define PERIPH_INIT_H
#include "stm32f4xx.h"
#include "FreeRTOS.h"

#define Delay_func_USE_TIM TIM6
#define ICM_DMA_USE DMA1_Stream0
#define ICM_USE_IIC I2C1
#define NRF_USE_SPI SPI1
#define PID_Eular_USE_TIM TIM7
#define PWM_USE_TIM TIM2
#define PWM_MAX_COUNT 1000
#define ADC_BAT_USE_ADC ADC1

#define PID_EUlAR_TIM_START() TIM_Cmd(PID_Eular_USE_TIM, ENABLE)
#define ADC_BAT_START() ADC_SoftwareStartConv(ADC_BAT_USE_ADC)

// 基于FreeRTOS能管理的中断分配中断优先级，需要使用FromISR系列函数
#define IRQ_PRIORITY_NRF_EXTI (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY + 2)
#define IRQ_PRIORITY_PID_EULAR_TIM7 (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY + 1)
#define IRQ_PRIORITY_ICM_DMA (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY + 2)
#define IRQ_PRIORITY_ADC_BAT (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY + 3)

void MCU_Hardware_Init(void);
void ICM_DMA_Init(void);
#endif
