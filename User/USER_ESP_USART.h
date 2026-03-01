#ifndef USER_ESP_USART_H
#define USER_ESP_USART_H

#include "Periph_Init.h"
#include "Drv_USART.h"

/************************************************
 * STM32 <-> ESP32 串口通信协议
 ************************************************/
/* 基础帧固定字段 */
#define U_FRAME_HEADER1 0xAA
#define U_FRAME_HEADER2 0x55
/* 开关量定义 */
#define U_ENABLE 0x01
#define U_DISABLE 0x00
/* 功能码 */
#define U_FUN_HEARTBEAT 0x01    // 心跳包(ESP32 <-> STM32)
#define U_FUN_GPS 0x02          // GPS数据(ESP32 -> STM32)

extern USART_Driver_t USART1_Handle;
void USER_ESP_USART_Init(void);
#endif
