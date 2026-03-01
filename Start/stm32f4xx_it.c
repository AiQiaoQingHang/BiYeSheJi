/**
 ******************************************************************************
 * @file    Project/STM32F4xx_StdPeriph_Templates/stm32f4xx_it.c
 * @author  MCD Application Team
 * @version V1.8.0
 * @date    04-November-2016
 * @brief   Main Interrupt Service Routines.
 *          This file provides template for all exceptions handler and
 *          peripherals interrupt service routine.
 ******************************************************************************
 * @attention
 *
 * <h2><center>&copy; COPYRIGHT 2016 STMicroelectronics</center></h2>
 *
 * Licensed under MCD-ST Liberty SW License Agreement V2, (the "License");
 * You may not use this file except in compliance with the License.
 * You may obtain a copy of the License at:
 *
 *        http://www.st.com/software_license_agreement_liberty_v2
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_it.h"
#include "Periph_Init.h"
#include "APP_Task.h"
#include "USER_NRF24L01.h"
#include "USER_Sensor.h"
#include "USER_ESP_USART.h"
/** @addtogroup Template_Project
 * @{
 */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/

/******************************************************************************/
/*            Cortex-M4 Processor Exceptions Handlers                         */
/******************************************************************************/

/**
 * @brief  This function handles NMI exception.
 * @param  None
 * @retval None
 */
void NMI_Handler(void)
{
}

/**
 * @brief  This function handles Hard Fault exception.
 * @param  None
 * @retval None
 */
void HardFault_Handler(void)
{
  /* Go to infinite loop when Hard Fault exception occurs */
  while (1)
  {
  }
}

/**
 * @brief  This function handles Memory Manage exception.
 * @param  None
 * @retval None
 */
void MemManage_Handler(void)
{
  /* Go to infinite loop when Memory Manage exception occurs */
  while (1)
  {
  }
}

/**
 * @brief  This function handles Bus Fault exception.
 * @param  None
 * @retval None
 */
void BusFault_Handler(void)
{
  /* Go to infinite loop when Bus Fault exception occurs */
  while (1)
  {
  }
}

/**
 * @brief  This function handles Usage Fault exception.
 * @param  None
 * @retval None
 */
void UsageFault_Handler(void)
{
  /* Go to infinite loop when Usage Fault exception occurs */
  while (1)
  {
  }
}

/**
 * @brief  This function handles SVCall exception.
 * @param  None
 * @retval None
 */
// void SVC_Handler(void)
//{
// }

/**
 * @brief  This function handles Debug Monitor exception.
 * @param  None
 * @retval None
 */
void DebugMon_Handler(void)
{
}

/**
 * @brief  This function handles PendSVC exception.
 * @param  None
 * @retval None
 */
// void PendSV_Handler(void)
//{
// }

/**
 * @brief  This function handles SysTick Handler.
 * @param  None
 * @retval None
 */
// void SysTick_Handler(void)
//{
//   TimingDelay_Decrement();
// }

/******************************************************************************/
/*                 STM32F4xx Peripherals Interrupt Handlers                   */
/*  Add here the Interrupt Handler for the used peripheral(s) (PPP), for the  */
/*  available peripheral interrupt handler's name please refer to the startup */
/*  file (startup_stm32f4xx.s).                                               */
/******************************************************************************/

/**
 * @brief  This function handles PPP interrupt request.
 * @param  None
 * @retval None
 */
/*void PPP_IRQHandler(void)
{
}*/

/**
 * @}
 */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/

/***************** ICM DMA传输完成中断 *****************/
void DMA1_Stream0_IRQHandler(void)
{
  if (DMA_GetITStatus(ICM_DMA_USE, DMA_IT_TCIF0) != RESET)
  {
    /* IIC重新配置 */
    I2C_GenerateSTOP(ICM_USE_IIC, ENABLE);
    I2C_AcknowledgeConfig(ICM_USE_IIC, ENABLE);
    /* DMA重新配置 */
    DMA_ClearITPendingBit(ICM_DMA_USE, DMA_IT_TCIF0);
    DMA_Cmd(ICM_DMA_USE, DISABLE);
    DMA_SetCurrDataCounter(ICM_DMA_USE, ICM_DATA_SIZE);
    /* FreeRTOS信号量 */
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(ICM_DMA_Free_BH, &xHigherPriorityTaskWoken); // 给予信号量
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);                      // 判断需不需要触发一次任务切换
  }
}

/***************** NRF接收数据中断 *****************/
void EXTI4_IRQHandler(void)
{
  if (EXTI_GetITStatus(EXTI_Line4) != RESET)
  {
    EXTI_ClearITPendingBit(EXTI_Line4);
    /* FreeRTOS任务通知 */
    BaseType_t pxHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(NRF_Rece_TH, &pxHigherPriorityTaskWoken); // 通知任务
    portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);                   // 判断需不需要触发一次任务切换
  }
}

/***************** PID与解算欧拉角定时器中断 *****************/
void TIM7_IRQHandler(void)
{
  if (TIM_GetITStatus(PID_Eular_USE_TIM, TIM_IT_Update) != RESET)
  {
    TIM_ClearITPendingBit(PID_Eular_USE_TIM, TIM_IT_Update);
    /* FreeRTOS任务通知 */
    BaseType_t pxHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(Control_TH, &pxHigherPriorityTaskWoken); // 通知任务
    portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);                  // 判断需不需要触发一次任务切换
  }
}

/****************** 电池电压ADC采集完成中断 ******************/
void ADC_IRQHandler(void)
{
  if (ADC_GetITStatus(ADC_BAT_USE_ADC, ADC_IT_EOC) != RESET)
  {
    ADC_ClearITPendingBit(ADC_BAT_USE_ADC, ADC_IT_EOC);
    /* FreeRTOS任务通知 */
    BaseType_t pxHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(ADC_Bat_TH, &pxHigherPriorityTaskWoken); // 通知任务
    portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);                  // 判断需不需要触发一次任务切换
  }
}

/****************** USART1空闲中断 ******************/
void USART1_IRQHandler(void)
{

  if (USART_GetITStatus(ESP_USE_USART, USART_IT_IDLE) != RESET)
  {
    /* 清除中断标志位 */
    USART_ClearITPendingBit(ESP_USE_USART, USART_IT_IDLE);
    (void)ESP_USE_USART->SR;
    (void)ESP_USE_USART->DR;
    /* 关DMA */
    DMA_Cmd(ESP_USART_RXDMA_USE, DISABLE);
    /* 填充队列 */
    USART_QMsg_t Msg = {0};
    Hal_USART_RxProcISR(&USART1_Handle,
                     ESP_USART_RXDMA_COUNT - DMA_GetCurrDataCounter(ESP_USART_RXDMA_USE),
                     &Msg);
    /* 重新配置DMA */
    ESP_USART_RXDMA_USE->M0AR = (uint32_t)USART1_Handle.Rx_Buf[USART1_Handle.Rx_Index];
    DMA_SetCurrDataCounter(ESP_USART_RXDMA_USE, ESP_USART_RXDMA_COUNT);
    DMA_Cmd(ESP_USART_RXDMA_USE, ENABLE);
    /* 发送消息到队列 */
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xQueueSendFromISR(ESP_UsartRx_Msg_QH, &Msg, &xHigherPriorityTaskWoken);
    /* 触发上下文切换 */
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

volatile uint8_t Cnt = 0;
/****************** DMA2中断 ******************/
void DMA2_Stream7_IRQHandler(void)
{
  if (DMA_GetITStatus(ESP_USART_TXDMA_USE, DMA_IT_TCIF7) != RESET)
  {
    Cnt++;
    DMA_ClearITPendingBit(ESP_USART_TXDMA_USE, DMA_IT_TCIF7);
    Hal_USART_TxProcISR(&USART1_Handle);
  }
}