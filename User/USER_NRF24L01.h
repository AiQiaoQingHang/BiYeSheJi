#ifndef NRF24L01_USER_H
#define NRF24L01_USER_H
#include "Drv_NRF24L01.h"
#include "FreeRTOS.h"
#include "task.h"

/**
 * @brief NRF的回复的AckPlayLoad数据枚举
 * 
 */
typedef enum
{
    Replay_PostureStatus = 0,
    Replay_FlightStatus,
    Replay_GPS,
}NRF_ReplayType;
#define NRF_REPLAYTYPE_NUM 3

/**
 * @brief USER层NRF驱动
 * 
 */
typedef struct
{
    NRF24L01_Driver_t NRF_Driver;
    NRF_ReplayType CurReplay;
}U_NRF_Drv_t;

extern U_NRF_Drv_t NRF_Drv;

void USER_NRF_Init(void);

static inline void USER_NRF_W_AckPayLoad(NRF24L01_Driver_t *drv,uint8_t *Send, uint8_t size)
{
    NRF24L01_W_TxFIFO(drv,W_TX_ACK_PAYLOAD,Send,size,0);
}

static inline void USER_NRF_R_RxFIFO_LatestData(NRF24L01_Driver_t *drv,NRF24L01_Pack_t *Rece)
{
    NRF24L01_R_RxFIFO_LatestData(drv,Rece);
}

static inline void USER_NRF_ClearITFlag(NRF24L01_Driver_t *drv, Reg_STATUS IT_FLAG)
{
    NRF24L01_ClearITFLAG(drv,IT_FLAG);
}
#endif