/* 官方库及驱动函数 */
#include "stm32f4xx.h"
/* FreeRTOS库函数 */
#include "FreeRTOS.h"
#include "semphr.h"
/* 个人库函数 */
#include "Drv_USART.h"
#include "USER_ESP_USART.h"
#include "Periph_Init.h"
#include "APP_Task.h"

static uint8_t USART1_RxBuf[RX_BUFCNT][RX_SINGLE_BUFSIZE]; // 接收缓存区
static uint8_t USART1_TxBuf[TX_BUFCNT][TX_SINGLE_BUFSIZE]; // 发送缓存区
USART_Driver_t USART1_Handle = {0};

/**
 * @brief 填充ESP串口驱动实例
 *
 */
void USER_ESP_USART_Init(void)
{
    Hal_USART_DrvInit(&USART1_Handle);
    for (uint8_t i = 0; i < RX_BUFCNT; i++)
    {
        USART1_Handle.Rx_Buf[i] = USART1_RxBuf[i];
    }
    for (uint8_t i = 0; i < TX_BUFCNT; i++)
    {
        USART1_Handle.Tx_Buf[i] = USART1_TxBuf[i];
    }
}

/**
 * @brief 启动串口发送
 *
 * @param DMA_Use DMA通道选择
 * @param Addr 数据源地址
 * @param DMA_Count DMA计数值
 * @return true 获取DMA锁成功
 * @return false 获取DMA锁失败
 */
bool USER_Usart_DMASend(DMA_Stream_TypeDef *DMA_Use, uint32_t Addr, uint16_t DMA_Count)
{
    if (xSemaphoreTake(USART1_Handle.Tx_DMA_Lock, 10) == pdTRUE)
    {
        DMA_Cmd(DMA_Use, DISABLE);
        DMA_Use->M0AR = (uint32_t)Addr;
        DMA_SetCurrDataCounter(DMA_Use, DMA_Count);
        DMA_Cmd(DMA_Use, ENABLE);
        return true;
    }
    return false;
}


