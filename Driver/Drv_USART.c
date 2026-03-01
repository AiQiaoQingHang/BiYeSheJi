/* 官方库及驱动函数 */
#include <stdint.h>
#include <string.h>
/* FreeRTOS库函数 */

/* 个人库函数 */
#include "Drv_USART.h"

/**
 * @brief 初始化驱动实例
 *
 * @param Drv 驱动实例
 */
void Hal_USART_DrvInit(USART_Driver_t *Drv)
{
    memset(Drv, 0, sizeof(USART_Driver_t));
    Drv->Tx_FreeBufCnt = TX_BUFCNT;
    LOCK_INIT(Drv->Rx_Lock);
    LOCK_INIT(Drv->Tx_Lock);
    LOCK_DMA_INIT(Drv->Tx_DMA_Lock);
}

/**
 * @brief 填充串口发送缓存区
 *
 * @param Drv 驱动实例
 * @param SendData 待发送的数据
 * @param DataLen 数据长度
 * @param Output_QMsg 输出的队列消息
 * @return USART_Err 错误码
 * @attention DataLen不能超过单个缓存区大小，Output_QMsg为NULL时不会输出数据
 */
USART_Err Hal_USART_FilTxBuf(USART_Driver_t *Drv, uint8_t *SendData, uint16_t DataLen, USART_QMsg_t *Output_QMsg)
{
    if (DataLen > TX_SINGLE_BUFSIZE || DataLen == 0)
        return HAL_USART_TX_OVER; // 写入长度超限
    LOCK_TAKE(Drv->Tx_Lock, 10);
    if (Drv->Tx_FreeBufCnt <= 0)
    {
        LOCK_GIVE(Drv->Tx_Lock);
        return HAL_USART_TX_NOFREE; // 无剩余缓存区
    }
    memcpy(Drv->Tx_Buf[Drv->Tx_Index], SendData, DataLen);
    if (Output_QMsg != NULL)
    {
        Output_QMsg->Data_Len = DataLen;
        Output_QMsg->Start_Addr = (uint32_t)Drv->Tx_Buf[Drv->Tx_Index];
    }
    /* 更新索引到下一个写数组 */
    TX_UPINDEX(Drv);
    LOCK_GIVE(Drv->Tx_Lock);
    return HAL_USART_OK;
}

/**
 * @brief 获取串口接收缓存区数据
 *
 * @param Drv 驱动实例
 * @param Input_QMsg 队列消息
 * @param Rece 接收数组
 * @return USART_Err 错误码
 * @attention 函数是根据Input_QMsg进行缓存获取的，确保参数有效
 */
USART_Err Hal_USART_GetRxData(USART_Driver_t *Drv, USART_QMsg_t Input_QMsg, uint8_t *Rece)
{
    uint8_t i = 0;
    uint8_t Match_Flag = 0;
    if (Input_QMsg.Data_Len > RX_SINGLE_BUFSIZE || Input_QMsg.Data_Len == 0)
    {
        return HAL_USART_RX_INVLEN; // 长度非法
    }
    /* 获取锁 */
    LOCK_TAKE(Drv->Rx_Lock, LOCK_TAKE_TIMEOUT);
    for (i = 0; i < RX_BUFCNT; i++)
    {
        if ((uint32_t)Drv->Rx_Buf[i] == Input_QMsg.Start_Addr)
        {
            Match_Flag = 1;
            break; // 找到匹配的缓冲区，退出循环
        }
    }
    if (Match_Flag == 0)
    {
        LOCK_GIVE(Drv->Rx_Lock);
        return HAL_USART_RX_INVADDR; // 地址非法
    }
    memcpy(Rece, Drv->Rx_Buf[i], Input_QMsg.Data_Len);
    LOCK_GIVE(Drv->Rx_Lock);
    return HAL_USART_OK;
}

/**
 * @brief 接收完成后队列消息打包与维护驱动实例
 *
 * @param Drv 驱动实例
 * @param Data_Len 接收数据长度
 * @param Output_QMsg 输出的队列消息
 * @attention Output_QMsg为NULL时不会返回数据
 */
void Hal_USART_RxProcISR(USART_Driver_t *Drv, uint16_t Data_Len, USART_QMsg_t *Output_QMsg)
{
    if (Output_QMsg != NULL)
    {
        Output_QMsg->Start_Addr = (uint32_t)Drv->Rx_Buf[Drv->Rx_Index];
        Output_QMsg->Data_Len = Data_Len;
    }
    /* 切换缓冲区 */
    RX_UPINDEX(Drv);
}

/**
 * @brief 发送完成后维护驱动实例
 *
 * @param Drv 驱动实例
 */
void Hal_USART_TxProcISR(USART_Driver_t *Drv)
{
    Drv->Tx_FreeBufCnt++;
    LOCK_GIVE_FROMISR(Drv->Tx_DMA_Lock); // 返还DMA锁
}