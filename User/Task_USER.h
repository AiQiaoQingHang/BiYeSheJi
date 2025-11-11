#ifndef TASK_UESR_H
#define TASK_UESR_H

#include "icm42688_Drv.h"
#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
// 传感器欧拉角数据
typedef struct {
    float Pitch,Roll,Yaw;
}USER_Eular_Data_t;

/***************** 待添加功能 *****************/
#define __magnetometer_data_get (void)0 // 磁力计数据获取
#define __icm_dma_timeout_err_proc (void)0  // 六轴DMA超时错误处理
#define __nrf_rec_head_end_err_proc (void)0 // 控制数据包帧头或帧尾错误处理
/***************** Ack附带载荷 *****************/
#define ACK_PAYLOAD_DATA_SIZE 8    // Ack附带载荷缓存区Ack_Payload_Buf的大小【单位：字节】
#define ACK_PAYLOAD_PITCH_OFFSET 0 // Ack附带载荷缓存区Ack_Payload_Buf中Pitch数据的偏移
#define ACK_PAYLOAD_ROLL_OFFSET 4  // Ack附带载荷缓存区Ack_Payload_Buf中Roll数据的偏移
#define ACK_PAYLOAD_BAT_OFFSET 0   // Ack附带载荷缓存区Ack_Payload_Buf中电池数据的偏移，暂时未添加
/*************** 默认错误处理接口 ***************/
#define QUEUE_REC_ERR_PROC_DEFAULT (void)0  // 队列接收默认错误处理
#define QUEUE_SEND_ERR_PROC_DEFAULT (void)0 // 队列发送默认错误处理
#define SEMA_TAKE_ERR_PROC_DEFAULT (void)0  // 信号量获取默认错误处理
#define SEMA_GIVE_ERR_PROC_DEFAULT (void)0  // 信号量返还默认错误处理
/********** FreeRTOS部分函数错误检查宏 **********/
#define QUEUE_REC_CHECK(Command, Err_Actioon) \
    do                                        \
    {                                         \
        if ((Command) == pdFALSE)             \
        {                                     \
            Err_Actioon;                      \
        }                                     \
    } while (0)

#define QUEUE_SEND_CHECK(Command, Err_Actioon) \
    do                                         \
    {                                          \
        if ((Command) == pdFALSE)              \
        {                                      \
            Err_Actioon;                       \
        }                                      \
    } while (0)

#define SEMA_TAKE_CHECK(Command, Err_Actioon) \
    do                                        \
    {                                         \
        if ((Command) == pdFALSE)             \
        {                                     \
            Err_Actioon;                      \
        }                                     \
    } while (0)

#define SEMA_GIVE_CHECK(Command, Err_Actioon) \
    do                                        \
    {                                         \
        if ((Command) == pdFALSE)             \
        {                                     \
            Err_Actioon;                      \
        }                                     \
    } while (0)
/***************** 控制任务 *****************/
#define CONTROL_TASK_PRIORITY (configMAX_PRIORITIES - 1)

extern TaskHandle_t Control_TH; // ICM传感器任务句柄
#define CONTROL_TH Control_TH

extern QueueHandle_t ICM_DMA_Free_BH; // ICM传感器【DMA空闲】二值信号量句柄
#define ICM_DMA_FREE_BH ICM_DMA_Free_BH

//extern QueueHandle_t ICM_Eular_Sloveing_MH; // ICM42688【欧拉角正在解算】互斥信号量
//#define ICM_EULAR_SLOVEING_MH ICM_Eular_Sloveing_MH
/***************** NRF任务 *****************/
#define NRF_TASK_PRIORITY (configMAX_PRIORITIES - 2)

extern TaskHandle_t NRF_Rece_TH; // NRF任务句柄
#define NRF_RECE_TH NRF_Rece_TH

extern QueueHandle_t Remote_Ctrl_Data_QH; // 遥控器控制数据队列
#define REMOTE_CTRL_DATA_QH Remote_Ctrl_Data_QH
/************* 传感器数据采集任务 *************/
#define SENSOR_COLLECTION_TASK_PRIORITY (configMAX_PRIORITIES - 3)

extern TaskHandle_t Sensor_Collection_TH; // 传感器数据采集任务句柄
#define SENSOR_COLLECTION_TH Sensor_Collection_TH
/************* 传感器数据处理任务 *************/
#define SENSOR_DATA_PROC_TASK_PRIORITY (configMAX_PRIORITIES - 3)

extern TaskHandle_t Sensor_Data_Proc_TH; // 传感器数据处理任务句柄
#define SENSOR_DATA_PROC_TH Sensor_Data_Proc_TH
/***************** 对外函数 *****************/
void USER_FreeRTOS_Init(void);
#endif