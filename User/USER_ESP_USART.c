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
 * @brief 检查串口数据检验和
 *
 * @param Data 数据指针
 * @param DataLen 数据长度
 * @return true 校验成功
 * @return false 校验失败
 */
bool USER_Check_DataVal(uint8_t *Data, uint16_t DataLen)
{
    /* 帧头校验 */
    if ((Data[0] != U_FRAME_HEADER1) || (Data[1] != U_FRAME_HEADER2))
        return false;
    /* 校验和 */
    uint16_t PayloadLen = (Data[U_DATALEN_OF + 1] << 8) | Data[U_DATALEN_OF];
    uint16_t MsgSum = (Data[DataLen - 2] << 8) | Data[DataLen - 1];
    uint16_t ActSum = 0;
    for (uint16_t i = 0; i < PayloadLen; i++)
    {
        ActSum += Data[U_PAYLOAD_OF + i];
    }
    return (ActSum == MsgSum) ? true : false;
}

/**
 * @brief 填充心跳包【STM32 -> ESP32】
 *
 * @param Data_Temp 数据缓存区指针
 * @param Pitch 俯仰角
 * @param Roll 翻滚角
 * @param Yaw 偏航角
 * @param Bat 电池电压
 * @return uint16_t 数据包长度
 */
uint16_t USER_Fil_HeartBeatMsg(uint8_t *Data_Temp, float Pitch, float Roll, float Yaw, uint8_t Bat)
{
    FrameHeader_t *Header = (FrameHeader_t *)Data_Temp;
    S2E_HeartBeatPayLoad_t *PayLoad = (S2E_HeartBeatPayLoad_t *)(Data_Temp + sizeof(FrameHeader_t));
    uint16_t Check_Sum = 0;
    Header->Header1 = U_FRAME_HEADER1;
    Header->Header2 = U_FRAME_HEADER2;
    Header->FunCode = U_FUN_HEARTBEAT;
    Header->DataLen = sizeof(S2E_HeartBeatPayLoad_t);

    PayLoad->TickCount = xTaskGetTickCount();
    PayLoad->Pitch = (int16_t)(Pitch * 100.0f);
    PayLoad->Roll = (int16_t)(Roll * 100.0f);
    PayLoad->Yaw = (int16_t)(Yaw * 100.0f);
    PayLoad->Bat = Bat;

    uint8_t *PayLoad_Ptr = (uint8_t *)PayLoad;
    for (uint16_t i = 0; i < Header->DataLen; i++)
    {
        Check_Sum += PayLoad_Ptr[i];
    }

    uint8_t *Check_Sum_ptr = Data_Temp + sizeof(FrameHeader_t) + Header->DataLen;
    Check_Sum_ptr[0] = (uint8_t)(Check_Sum >> 8);   // 高8位
    Check_Sum_ptr[1] = (uint8_t)(Check_Sum & 0xFF); // 低8位
    return U_S2E_HEARTBEAT_LEN;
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

/**
 * @brief 提取心跳包【ESP32 -> STM32】
 * 
 * @param Input 数据包数组
 * @param Output 提取数据结构体
 */
void USER_GetHeartBeatData(uint8_t *Input, E2S_HeartBeatPayLoad_t *Output)
{
    E2S_HeartBeatPayLoad_t *PayLoad = (E2S_HeartBeatPayLoad_t *)(Input + sizeof(FrameHeader_t));
    memcpy((uint8_t *)Output, (uint8_t *)PayLoad, sizeof(Output));
}

/**
 * @brief 提取GPS包【ESP32 -> STM32】
 * 
 * @param Input 数据包数组
 * @param Output 提取数据结构体
 */
void USER_GetGPSData(uint8_t *Input, E2S_GPSPayLoad_t *Output)
{
    E2S_GPSPayLoad_t *PayLoad = (E2S_GPSPayLoad_t *)(Input + sizeof(FrameHeader_t));
    memcpy((uint8_t *)Output, (uint8_t *)PayLoad, sizeof(Output));
}
