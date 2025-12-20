#ifndef ICM42688_USE_H
#define ICM42688_USE_H

#include "Drv_icm42688.h"
#include "Drv_AK09911C.h"
#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

// 顶层传感器结构体
typedef struct
{
    ICM42688_Driver_t *ICM;
    AK09911C_Driver_t *AK;
} Sensor_Drive_t;

#define ICM_Addr 0x68
#define ICM_DATA_SIZE ICM_DATA_BUF_SIZE // 读取数据长度，用于DMA

#define AK_Addr 0x0C
#define AK_DATA_SIZE AK_DATA_BUF_SIZE

extern Sensor_Drive_t Sensor_Drv;
#define SENSOR_DRV Sensor_Drv
/***************** 对外函数 *****************/
void USER_Sensor_Init(void); // 初始化传感器
/*******************************************/

/**
 * @brief ICM_DMA更新数据 内联
 * 
 * @param Driver 驱动实例
 * @return true 成功
 * @return false 失败
 */
static inline bool USER_ICM_DMA_UpData(ICM42688_Driver_t *Driver)
{
    return icm42688_DMA_UPData(Driver);
}

/**
 * @brief ICM数据滤波 内联
 * 
 * @param Driver 驱动实例
 */
static inline void USER_ICM_ACCEL_GYRO_Fil(ICM42688_Driver_t *Driver)
{
    icm42688_ACCEL_GYRO_Fil(Driver);
}

/**
 * @brief 解算姿态角 内联
 * 
 * @param ICM_Driver ICM驱动实例
 * @param AK_Driver AK驱动实例
 * @note 偏航角互补滤波在此处校准
 */
static inline void USER_Slove_Eular(ICM42688_Driver_t *ICM_Driver, AK09911C_Driver_t* AK_Driver)
{
    icm42688_Slove_Eular(ICM_Driver);
    AK09911C_Data_Proc(AK_Driver,ICM_Driver->ICM_Value.Roll,ICM_Driver->ICM_Value.Pitch);  // 注意芯片坐标轴关系
    ICM_Driver->ICM_Value.Yaw = ((ICM_Driver->ICM_Para.Fil_Power) * (ICM_Driver->ICM_Value.Yaw)) + ((1 - (ICM_Driver->ICM_Para.Fil_Power)) * (AK_Driver->AK_Value.Yaw));
}

/**
 * @brief 磁力计更新数据 内联
 * 
 * @param Driver 驱动实例
 */
static inline void USER_AK_UpData(AK09911C_Driver_t *Driver)
{
    AK09911C_UpData(Driver);
}
#endif