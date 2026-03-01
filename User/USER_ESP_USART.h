#ifndef USER_ESP_USART_H
#define USER_ESP_USART_H

#include "Periph_Init.h"
#include "Drv_USART.h"

extern USART_Driver_t USART1_Handle;
void USER_ESP_USART_Init(void);
#endif
