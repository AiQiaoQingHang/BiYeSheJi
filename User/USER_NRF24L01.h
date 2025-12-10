#ifndef NRF24L01_USER_H
#define NRF24L01_USER_H
#include "Drv_NRF24L01.h"
#include "FreeRTOS.h"
#include "task.h"

#define NRF_DATA_HEAD 0xAA   // 数据包帧头
#define NRF_DATA_END 0x55    // 数据包帧尾
#define NRF_DATA_PLANE_LOCK 0x01      // 飞机上锁
#define NRF_DATA_PLANE_UNLOCK 0x00    // 飞机解锁
#define NRF_DATA_SIZE_BYTE sizeof(NRF_RemoteCtrl_Data_t) // 数据包大小  注：最大32字节，且需与NRF_RemoteCtrl_Data_t字节数对应

extern NRF24L01_Driver_t NRF_Drv;
#define NRF_DRV NRF_Drv
typedef struct __attribute__((packed))
{
    uint8_t Pack_Head;         // 帧头
    uint8_t Plane_Lock_Status; // 飞机上锁
    uint8_t Really_Thr_H;      // 实际油门高8位
    uint8_t Really_Thr_L;      // 实际油门低8位
    int8_t Pitch;              // 俯仰角
    int8_t Roll;               // 翻滚角
    uint8_t Pack_End;          // 帧尾
} NRF_RemoteCtrl_Data_t;

void USER_NRF_Init(void);


static inline void USER_NRF_W_TXFIFO(NRF24L01_Driver_t *drv, W_TX_Command W_TX, uint8_t *Send, uint8_t size, uint8_t Pipe_X)
{
    NRF24L01_W_TxFIFO(drv,W_TX,Send,size,Pipe_X);
}

static inline void USER_NRF_ClearITFLAG(NRF24L01_Driver_t *drv, Reg_STATUS IT_FLAG)
{
    NRF24L01_ClearITFLAG(drv,IT_FLAG);
}

static inline void USER_NRF_R_RxFIFO_LatestData(NRF24L01_Driver_t *drv, NRF24L01_Pack_t *Rece)
{
    NRF24L01_R_RxFIFO_LatestData(drv,Rece);
}

static inline void USER_NRF_ClearFIFORx(NRF24L01_Driver_t *drv)
{
    NRF24L01_ClearFIFORx(drv);
}
#endif