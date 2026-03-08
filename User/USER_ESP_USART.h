#ifndef USER_ESP_USART_H
#define USER_ESP_USART_H

#include <stdbool.h>
#include "Periph_Init.h"
#include "Drv_USART.h"


extern USART_Driver_t USART1_Handle;

void USER_ESP_USART_Init(void);
bool USER_Usart_DMASend(DMA_Stream_TypeDef *DMA_Use, uint32_t Addr, uint16_t DMA_Count); // 启动串口发送

#endif
