#ifndef USER_ESP_USART_H
#define USER_ESP_USART_H

#include <stdbool.h>
#include "Periph_Init.h"
#include "Drv_USART.h"
#include "USER_Usatr_Comm_Protocol.h"

extern USART_Driver_t USART1_Handle;

void USER_ESP_USART_Init(void);
bool USER_Check_DataVal(uint8_t *Data, uint16_t DataLen);                                // 检查数据有效
bool USER_Usart_DMASend(DMA_Stream_TypeDef *DMA_Use, uint32_t Addr, uint16_t DMA_Count); // 启动串口发送
/* 构建STM32 -> ESP32的数据包函数 */
uint16_t USER_Fil_HeartBeatMsg(uint8_t *Data_Temp, float Pitch, float Roll, float Yaw, uint8_t Bat); // 填充STM32心跳包
/* 提取 ESP32 -> STM32的数据包函数 */
void USER_GetHeartBeatData(uint8_t *Input, E2S_HeartBeatPayLoad_t *Output); // 提取心跳包数据
void USER_GetGPSData(uint8_t *Input, E2S_GPSPayLoad_t *Output);             // 提取GPS数据
#endif
