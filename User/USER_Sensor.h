#ifndef ICM42688_USE_H
#define ICM42688_USE_H

#include "Drv_icm42688.h"
#include "Drv_MMC5983MA.h"
#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

// 顶层传感器结构体
typedef struct
{
    ICM42688_Driver_t *ICM;
    MMC_Driver_t *MMC;
    SemaphoreHandle_t ICM_DMA_Lock;
} Sensor_Drive_t;

#define ICM_Addr 0x68
#define ICM_DATA_SIZE ICM_DATA_BUF_SIZE // 读取数据长度，用于DMA

#define MMC_Addr 0x30
#define AK_DATA_SIZE AK_DATA_BUF_SIZE

extern Sensor_Drive_t Sensor_Drv;

/***************** 对外函数 *****************/
void USER_Sensor_Init(void);                                      // 初始化传感器
void USER_Sensor_DataUp(void);                                    // 传感器数据更新
void USER_Sensor_DataProc(float *Pitch, float *Roll, float *Yaw); // 传感器数据处理
bool IICBusLock(void);                                            // IIC总线上锁
bool IICBusUnLock(void);                                          // IIC总线解锁
/***************** 待添加功能 *****************/
#define __icm_dma_timeout_err_proc() (void)0 // 六轴DMA超时错误处理
/*******************************************/

/**
 * @brief 给与ICM_DMA信号量
 *
 * @param pxHigherPriorityTaskWoken
 */
static inline void USER_ICM_DMALock_GiveFromISR(BaseType_t *const pxHigherPriorityTaskWoken)
{
    xSemaphoreGiveFromISR(Sensor_Drv.ICM_DMA_Lock, pxHigherPriorityTaskWoken); // 给予信号量
}

#endif