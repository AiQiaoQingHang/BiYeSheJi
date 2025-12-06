#ifndef ICM42688_USE_H
#define ICM42688_USE_H

#include "Drv_icm42688.h"
#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

// 顶层传感器结构体
typedef struct {
    ICM42688_Driver_t* ICM;
}Sensor_Drive_t;

#define ICM_Addr 0x68
#define ICM_DATA_SIZE ICM_DATA_BUF_SIZE    // 读取数据长度，用于DMA

extern Sensor_Drive_t Sensor_Drv;
#define SENSOR_DRV Sensor_Drv

void USER_Sensor_Init(void);         // 初始化传感器



static inline bool USER_ICM_DMA_UPDATA(ICM42688_Driver_t *Driver)
{
    return icm42688_DMA_UPData(Driver);
}

static inline void USER_ICM_ACCEL_GYRO_Fil(ICM42688_Driver_t *Driver)
{
    icm42688_ACCEL_GYRO_Fil(Driver);
}

static inline void USER_ICM_Slove_Eular(ICM42688_Driver_t *Driver)
{
    icm42688_Slove_Eular(Driver);
}

#endif