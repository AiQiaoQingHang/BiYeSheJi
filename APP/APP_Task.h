#ifndef TASK_UESR_H
#define TASK_UESR_H

#include "Drv_icm42688.h"
#include "Drv_AK09911C.h"
#include "USER_ESP_USART.h"
#include "USER_Usart_Comm_Protocol.h"
#include "USER_NRF_Comm_Protocol.h"
#include <stdint.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
// 任务共享数据
typedef struct
{
    float Sensor_Pitch, Sensor_Roll, Sensor_Yaw;                                // 传感器姿态角【飞控】
    float Ctrl_Pitch, Ctrl_Roll, Ctrl_Thr;                                      // 控制参数【遥控端】
    float Cur_Throttle, LF_MotorDuty, LB_MotorDuty, RF_MotorDuty, RB_MotorDuty; // 油门占空比【飞控】
    float Bat;                                                                  // 电池电压【飞控】
    E2S_GPSPayLoad_t GPS;                                                       // GPS数据，由ESP32串口提供
    E2S_HeartBeatPayLoad_t ESP_Heart;                                           // ESP32心跳包
    SemaphoreHandle_t Share_DataLock;                                           // 数据锁
} Share_Data_t;

#define ANGULAR_VEL_TO_TIMER_COUNT_CONVERSION_FACTOR 25.0f // 内环PID输出单位转换系数(度/秒 >> 定时器CNT)

/***************** 待添加功能 *****************/
#define __low_bat_voltage_proc() (void)0 // 电池电压过低处理
#define __esp_heartbeat_ok() (void)0     // ESP心跳包接收成功
#define __esp_heartbeat_fail() (void)0   // ESP心跳包接收失败
/***************** Ack附带载荷 *****************/
#define ACK_PAYLOAD_DATA_SIZE 12   // Ack附带载荷缓存区Ack_Payload_Buf的大小【单位：字节】
#define ACK_PAYLOAD_PITCH_OFFSET 0 // Ack附带载荷缓存区Ack_Payload_Buf中Pitch数据的偏移
#define ACK_PAYLOAD_ROLL_OFFSET 4  // Ack附带载荷缓存区Ack_Payload_Buf中Roll数据的偏移
#define ACK_PAYLOAD_BAT_OFFSET 8   // Ack附带载荷缓存区Ack_Payload_Buf中电池数据的偏移
/*************** 默认错误处理接口 ***************/
#define QUEUE_REC_ERR_PROC_DEFAULT (void)0  // 队列接收默认错误处理
#define QUEUE_SEND_ERR_PROC_DEFAULT (void)0 // 队列发送默认错误处理
#define SEMA_TAKE_ERR_PROC_DEFAULT (void)0  // 信号量获取默认错误处理
#define SEMA_GIVE_ERR_PROC_DEFAULT (void)0  // 信号量返还默认错误处理
/********** FreeRTOS部分函数错误检查宏 **********/
#define QUEUE_REC_CHECK(Command, Err_Action) \
    do                                       \
    {                                        \
        if ((Command) == pdFALSE)            \
        {                                    \
            (Err_Action);                    \
        }                                    \
    } while (0)

#define QUEUE_SEND_CHECK(Command, Err_Action) \
    do                                        \
    {                                         \
        if ((Command) == pdFALSE)             \
        {                                     \
            (Err_Action);                     \
        }                                     \
    } while (0)

#define SEMA_TAKE_CHECK(Command, Err_Action) \
    do                                       \
    {                                        \
        if ((Command) == pdFALSE)            \
        {                                    \
            (Err_Action);                    \
        }                                    \
    } while (0)

#define SEMA_GIVE_CHECK(Command, Err_Action) \
    do                                       \
    {                                        \
        if ((Command) == pdFALSE)            \
        {                                    \
            (Err_Action);                    \
        }                                    \
    } while (0)
/***************** 控制任务 *****************/
#define TASK_PRIORITY_CONTROL (configMAX_PRIORITIES - 1)
extern TaskHandle_t Control_TH;       // 控制任务句柄
extern QueueHandle_t ICM_DMA_Free_BH; // ICM传感器【DMA空闲】二值信号量句柄

/************** NRF数据接收任务 **************/
#define TASK_PRIORITY_NRF_Rece (configMAX_PRIORITIES - 2)
extern TaskHandle_t NRF_Rece_TH;          // NRF任务句柄
extern QueueHandle_t Remote_Ctrl_Data_QH; // 遥控器控制数据队列

/************* 传感器数据采集任务 *************/
#define TASK_PRIORITY_SENSOR_COLLECTION (configMAX_PRIORITIES - 3)
#define TS_SENSOR_COLLECTION_TASK pdMS_TO_TICKS(10) // 任务执行间隔，采样间隔

/************* 传感器数据处理任务 *************/
#define TASK_PRIORITY_SENSOR_DATA_PROC (configMAX_PRIORITIES - 3)

/************** 电池电压采集任务 **************/
#define TASK_PRIORITY_ADC_BAT (configMAX_PRIORITIES - 5)
#define TS_ADC_BAT_TASK pdMS_TO_TICKS(200) // 任务执行间隔，采样间隔
extern TaskHandle_t ADC_Bat_TH;            // 电池电压采集任务句柄

/*********** ESP串口数据接收任务 **********/
#define TASK_PRIORITY_ESP_USARTRX (configMAX_PRIORITIES - 2)
extern QueueHandle_t ESP_UsartRx_Msg_QH;

/************* ESP串口数据处理任务 *************/
#define TASK_PRIORITY_ESP_USARTPROC (configMAX_PRIORITIES - 5)

/************** 心跳包发送任务 *************/
#define TASK_PRIORITY_HEARTBEAT_SEND (configMAX_PRIORITIES - 5)
#define S2E_HEARTBEAT_TIME (pdMS_TO_TICKS(2000)) // 2hz

/************** ESP心跳包接收任务 *************/
#define TASK_PRIORITY_ESP_HEARTBEAT_RECE (configMAX_PRIORITIES - 5)
#define E2S_HEARTBEAT_TIME (pdMS_TO_TICKS(1000)) // 1hz

/***************** 对外函数 *****************/
void USER_FreeRTOS_Init(void);
/*******************************************/

#endif