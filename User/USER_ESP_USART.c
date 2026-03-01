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
    for(uint8_t i = 0;i<RX_BUFCNT;i++)
    {
        USART1_Handle.Rx_Buf[i] = USART1_RxBuf[i];
    }
        for(uint8_t i = 0;i<TX_BUFCNT;i++)
    {
        USART1_Handle.Tx_Buf[i] = USART1_TxBuf[i];
    }
}

