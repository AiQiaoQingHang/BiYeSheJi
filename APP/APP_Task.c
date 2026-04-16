/* 官方库及驱动函数 */
#include "stm32f4xx.h"
#include <string.h>
/* 个人库函数 */
#include "OS.h"
#include "APP_Task.h"
#include "Periph_Init.h"
#include "USER_Sensor.h"
#include "USER_Delay.h"
#include "USER_NRF24L01.h"
#include "USER_Motor.h"
#include "USER_ADC.h"
#include "USER_ESP_USART.h"
#include "USER_Usart_Comm_Protocol.h"

/**
 * @brief 任务句柄说明
 * H: Handle
 * T: 任务
 * Q: 队列
 * M: 互斥量
 * B: 二值信号量
 * EG: 事件组
 * 举例
 * 二值信号量句柄: XXX_BH
 * 任务句柄: XXX_TH
 * 事件组句柄: XXX_EGH
 */

/* Control_Task */
static void Control_Task(void *arg);
OS_TaskHandle_t Control_TH = NULL; // 控制任务句柄

/* Sensor_Collection_Task */
static void Sensor_Collection_Task(void *arg);
static OS_TaskHandle_t Sensor_Collection_TH = NULL; // 传感器数据采集任务句柄

/* Sensor_Data_Proc_Task */
static void Sensor_Data_Proc_Task(void *arg);
static OS_TaskHandle_t Sensor_Data_Proc_TH = NULL; // 传感器数据处理任务句柄

/* NRF_Rece_Task */
static void NRF_Rece_Task(void *arg);
OS_TaskHandle_t NRF_Rece_TH = NULL; // NRF任务句柄

/* ADC_Bat_Task */
static void ADC_Bat_Task(void *arg);
OS_TaskHandle_t ADC_Bat_TH = NULL;

/* ESP_USARTRx_Task */
static void ESP_USARTRx_Task(void *arg);
static OS_TaskHandle_t ESP_UsartRx_TH = NULL;
OS_QueueHandle_t ESP_UsartRx_Msg_QH = NULL;

/* ESP_UsartProc_Task */
static void ESP_UsartProc_Task(void *arg);
static OS_TaskHandle_t ESP_UsartProc_TH = NULL;
static OS_QueueHandle_t ESP_UsartData_QH = NULL;

/* HeartBeatSend_Task */
static void HeartBeatSend_Task(void *arg);
static OS_TaskHandle_t HeartBeatSend_TH = NULL;

/* ESP_HeartBeatRece_Task */
static void ESP_HeartBeatRece_Task(void *arg);
static OS_TaskHandle_t ESP_HeartBeatRece_TH = NULL;
static OS_QueueHandle_t ESP_HeartBeatProc_QH = NULL;
/* */

/* 任务共享数据 */
static Share_Data_t Share_Data = {0};

/**
 * @brief 控制任务
 *
 * @param arg
 */
static void Control_Task(void *arg)
{
    float Ctrl_Pitch = 0.0f;
    float Ctrl_Roll = 0.0f;
    float Ctrl_Thr = 0.0f;
    float Sensor_Pitch = 0.0f;
    float Sensor_Roll = 0.0f;
    float Gyro_X = 0.0f;
    float Gyro_Y = 0.0f;
    while (1)
    {
        OS_TaskNotifyTake(pdTRUE, portMAX_DELAY); // 等待任务通知，定时器中断里通知任务

        OS_SemTake(Share_Data.Share_DataLock,20);
        Ctrl_Pitch = Share_Data.Ctrl_Pitch;
        Ctrl_Roll = Share_Data.Ctrl_Roll;
        Ctrl_Thr = Share_Data.Ctrl_Thr;
        Sensor_Pitch = Share_Data.Sensor_Pitch;
        Sensor_Roll = Share_Data.Sensor_Roll;
        Gyro_X = Sensor_Drv.ICM->ICM_Value.gx_dps;
        Gyro_Y = Sensor_Drv.ICM->ICM_Value.gy_dps;
        OS_SemGive(Share_Data.Share_DataLock);

        /* PID计算 */
        float P_Angle_Acce_PID_Output = USER_P_ANGLE_ACCE_PID_Compute(Gyro_X,
                                                                      USER_P_ANGLE_PID_Compute(Sensor_Pitch, Ctrl_Pitch));
        float R_Angle_Acce_PID_Output = USER_R_ANGLE_ACCE_PID_Compute(Gyro_Y,
                                                                      USER_R_ANGLE_PID_Compute(Sensor_Roll, Ctrl_Roll));
        /* 单位转换(度/秒 >> 定时器CNT) */
        P_Angle_Acce_PID_Output *= ANGULAR_VEL_TO_TIMER_COUNT_CONVERSION_FACTOR;
        R_Angle_Acce_PID_Output *= ANGULAR_VEL_TO_TIMER_COUNT_CONVERSION_FACTOR;
        uint16_t Thr = PERCENT_TO_TIM_COUNT(Ctrl_Thr);
        /* 油门混合 */
        float Motor_LF = (float)Thr + P_Angle_Acce_PID_Output + R_Angle_Acce_PID_Output;
        float Motor_RF = (float)Thr + P_Angle_Acce_PID_Output - R_Angle_Acce_PID_Output;
        float Motor_LB = (float)Thr - P_Angle_Acce_PID_Output + R_Angle_Acce_PID_Output;
        float Motor_RB = (float)Thr - P_Angle_Acce_PID_Output - R_Angle_Acce_PID_Output;
        /* 控制电机 */
        USER_Motor_Control(MOTOR_LF, (uint16_t)Motor_LF);
        USER_Motor_Control(MOTOR_RF, (uint16_t)Motor_RF);
        USER_Motor_Control(MOTOR_LB, (uint16_t)Motor_LB);
        USER_Motor_Control(MOTOR_RB, (uint16_t)Motor_RB);
        /* 获取四个电机油门百分比 */
        OS_SemTake(Share_Data.Share_DataLock,20);
        Share_Data.Cur_Throttle = TIM_COUNT_TO_PERCENT(Thr);
        Share_Data.LB_MotorDuty = MOTOR_GET_LB_PERCENT();
        Share_Data.LF_MotorDuty = MOTOR_GET_LF_PERCENT();
        Share_Data.RB_MotorDuty = MOTOR_GET_RB_PERCENT();
        Share_Data.RF_MotorDuty = MOTOR_GET_RF_PERCENT();
        OS_SemGive(Share_Data.Share_DataLock);
    }
}

/**
 * @brief 传感器数据采集任务
 *
 * @param arg
 */
static void Sensor_Collection_Task(void *arg)
{
    OS_Tick_t xLastWakeTime = 0;
    while (1)
    {
        xLastWakeTime = OS_GetTickCount();
        USER_Sensor_DataUp();
        OS_TaskNotifyGive(Sensor_Data_Proc_TH);                       // 通知任务
        OS_DelayUntil(&xLastWakeTime, TS_SENSOR_COLLECTION_TASK);
    }
}

/**
 * @brief 传感器数据处理任务
 *
 * @param arg
 */
static void Sensor_Data_Proc_Task(void *arg)
{
    float Pitch, Roll, Yaw;
    while (1)
    {
        OS_TaskNotifyTake(pdTRUE, portMAX_DELAY); // 等待传感器采集任务通知
        /* 数据处理 */
        USER_Sensor_DataProc(&Pitch,&Roll,&Yaw);
        /* 维护源驱动实例 */
        OS_SemTake(Share_Data.Share_DataLock,20);
        /* 将欧拉角数据数据复制到Ack附带载荷缓存区 */
        Share_Data.Sensor_Pitch = Pitch;
        Share_Data.Sensor_Roll = Roll;
        Share_Data.Sensor_Yaw = Yaw;
        OS_SemGive(Share_Data.Share_DataLock);
    }
}

/**
 * @brief NRF数据接收任务
 *
 * @param arg
 */
static void NRF_Rece_Task(void *arg)
{
    NRF24L01_Pack_t Rx_Buf = {0};             // 接收数据缓存区
    NRF_RemoteCtrlPayLoad_t RemoteData = {0}; // 控制数据接收缓存
    Share_Data_t ShareDataTemp = {0};         // 共享数据快照
    uint8_t Packet_Assembly_Buf[32] = {0};    // 组包缓存区
    while (1)
    {
        OS_TaskNotifyTake(pdTRUE, portMAX_DELAY); // 等待任务通知，在外部中断中给与

        OS_SemTake(Share_Data.Share_DataLock,20);
        memcpy(&ShareDataTemp, &Share_Data, sizeof(Share_Data_t));
        OS_SemGive(Share_Data.Share_DataLock);

        USER_NRF_ClearITFlag(&NRF_Drv.NRF_Driver, RX_DR);

        NRF_Drv.CurReplay = (NRF_ReplayType)((NRF_Drv.CurReplay + 1) % NRF_REPLAYTYPE_NUM); // 取模轮转
        switch (NRF_Drv.CurReplay)
        {
        case Replay_PostureStatus:
            USER_NRF_Fil_PostureStatusMsg(Packet_Assembly_Buf,
                                          ShareDataTemp.Sensor_Pitch,
                                          ShareDataTemp.Sensor_Roll,
                                          ShareDataTemp.Sensor_Yaw);
            USER_NRF_W_AckPayLoad(&NRF_Drv.NRF_Driver, Packet_Assembly_Buf, NRF_POSTURESTATUS_LEN);
            break;
        case Replay_FlightStatus:
            USER_NRF_Fil_FlightStatusMsg(Packet_Assembly_Buf,
                                         ShareDataTemp.Cur_Throttle,
                                         ShareDataTemp.LF_MotorDuty,
                                         ShareDataTemp.LB_MotorDuty,
                                         ShareDataTemp.RF_MotorDuty,
                                         ShareDataTemp.RB_MotorDuty,
                                         ShareDataTemp.Bat);
            USER_NRF_W_AckPayLoad(&NRF_Drv.NRF_Driver, Packet_Assembly_Buf, NRF_FLIGHTSTATUS_LEN);
            break;
        case Replay_GPS:
            USER_NRF_Fil_GPSMsg(Packet_Assembly_Buf, ShareDataTemp.GPS.Latitude,
                                ShareDataTemp.GPS.Longitude,
                                ShareDataTemp.GPS.Nshemi,
                                ShareDataTemp.GPS.Ewhemi);
            USER_NRF_W_AckPayLoad(&NRF_Drv.NRF_Driver, Packet_Assembly_Buf, NRF_GPS_LEN);
            break;
        default:
            break;
        }

        USER_NRF_R_RxFIFO_LatestData(&NRF_Drv.NRF_Driver, &Rx_Buf);
        if (USER_NRF_Check_DataVal(Rx_Buf.Data, NRF_REMOTECTRL_LEN) == true)
        {
            USER_NRF_GetRemoteCtrlData(Rx_Buf.Data, &RemoteData);
            OS_SemTake(Share_Data.Share_DataLock,20);
            Share_Data.Ctrl_Pitch = (float)(RemoteData.Pitch / 100.0f);  // 实际控制值
            Share_Data.Ctrl_Roll = (float)(RemoteData.Roll / 100.0f);    // 实际控制值
            Share_Data.Ctrl_Thr = (float)(RemoteData.Throttle / 100.0f); // 百分比
            OS_SemGive(Share_Data.Share_DataLock);
        }
    }
}

/**
 * @brief 电池电压采集任务
 *
 * @param arg
 */
static void ADC_Bat_Task(void *arg)
{
    OS_Tick_t xLastWakeTime = 0;
    while (1)
    {
        ADC_BAT_START();
        OS_TaskNotifyTake(pdTRUE, OS_DELAY_MAX); // 等待任务通知，在ADC采集完成中断中给与
        xLastWakeTime = OS_GetTickCount();
        float Bat_Value = USER_ADC_TO_VOLTAGE(USER_GET_ADC_VALUE(ADC_BAT_USE_ADC)); // 获取ADC值后反推实际电压值
        OS_SemTake(Share_Data.Share_DataLock,20);
        Share_Data.Bat = Bat_Value;
        OS_SemGive(Share_Data.Share_DataLock);
        __low_bat_voltage_proc();
        OS_DelayUntil(&xLastWakeTime, TS_ADC_BAT_TASK);
    }
}

/**
 * @brief ESP串口数据接收处理任务
 *
 * @param arg
 */
static void ESP_USARTRx_Task(void *arg)
{
    USART_QMsg_t Qmsg = {0};
    uint8_t MsgData[RX_SINGLE_BUFSIZE] = {0};
    while (1)
    {
        OS_QueueReceive(ESP_UsartRx_Msg_QH, &Qmsg, OS_DELAY_MAX);
        if (USER_Check_DataVal((uint8_t *)Qmsg.Start_Addr, Qmsg.Data_Len) == true)
        {
            Hal_USART_GetRxData(&USART1_Handle, Qmsg, MsgData);
            OS_QueueSend(ESP_UsartData_QH, MsgData, 30);
        }
    }
}

/**
 * @brief ESP串口数据处理任务
 *
 * @param arg
 */
static void ESP_UsartProc_Task(void *arg)
{
    uint8_t MsgData[RX_SINGLE_BUFSIZE] = {0};
    while (1)
    {
        OS_QueueReceive(ESP_UsartData_QH, MsgData, OS_DELAY_MAX);
        switch (MsgData[U_FUN_OF])
        {
        case U_FUN_HEARTBEAT:
            OS_QueueSend(ESP_HeartBeatProc_QH, &MsgData, 20); // 把心跳包单独交给任务
            break;
        case U_FUN_GPS:
            USER_E2S_GetGPSData(MsgData, &Share_Data.GPS);
            break;
        default:
            break;
        }
    }
}

/**
 * @brief 心跳包发送任务
 *
 * @param arg
 */
static void HeartBeatSend_Task(void *arg)
{
    OS_Tick_t xLastWakeTime = OS_GetTickCount();
    uint8_t MsgData[TX_SINGLE_BUFSIZE] = {0};
    USART_QMsg_t Msg = {0};
    while (1)
    {
        OS_SemTake(Share_Data.Share_DataLock,20);
        uint16_t Data_Len = USER_S2E_Fil_HeartBeatMsg(MsgData,
                                                      OS_GetTickCount(),
                                                      Share_Data.Sensor_Pitch,
                                                      Share_Data.Sensor_Roll,
                                                      Share_Data.Sensor_Yaw,
                                                      Share_Data.Bat);
        OS_SemGive(Share_Data.Share_DataLock);
        Hal_USART_FilTxBuf(&USART1_Handle, MsgData, Data_Len, &Msg);
        USER_Usart_DMASend(ESP_USART_TXDMA_USE, Msg.Start_Addr, Msg.Data_Len);
        OS_DelayUntil(&xLastWakeTime, S2E_HEARTBEAT_TIME);
    }
}

/**
 * @brief ESP心跳包处理任务
 *
 * @param arg
 */
static void ESP_HeartBeatRece_Task(void *arg)
{
    uint8_t HB_Buf[U_E2S_HEARTBEAT_LEN];
    while (1)
    {
        if (OS_QueueReceive(ESP_HeartBeatProc_QH, &HB_Buf, E2S_HEARTBEAT_TIME) == OS_ERR_OK)
        {
            USER_E2S_GetHeartBeatData(HB_Buf, &Share_Data.ESP_Heart);
            __esp_heartbeat_ok();
        }
        else
        {
            __esp_heartbeat_fail();
        }
    }
}

/**
 * @brief FreeRTOS初始化
 * @note 执行创建任务与信号量
 */
void USER_FreeRTOS_Init(void)
{
    OS_MutexCreate(&Share_Data.Share_DataLock);
    /* 控制任务 */
    OS_TaskCreate(Control_Task,
                "CTRL_Task",
                1024 * 4,
                NULL,
                TASK_PRIORITY_CONTROL,
                &Control_TH);
    /* NRF任务 */
    OS_TaskCreate(NRF_Rece_Task,
                "NRF_Task",
                512 * 4,
                NULL,
                TASK_PRIORITY_NRF_Rece,
                &NRF_Rece_TH);
    /* 传感器数据采集任务 */
    OS_TaskCreate(Sensor_Collection_Task,
                "Sensor_CTask",
                512 * 4,
                NULL,
                TASK_PRIORITY_SENSOR_COLLECTION,
                &Sensor_Collection_TH);
    /* 传感器数据处理任务 */
    OS_TaskCreate(Sensor_Data_Proc_Task,
                "Sensor_PTask",
                256 * 4,
                NULL,
                TASK_PRIORITY_SENSOR_DATA_PROC,
                &Sensor_Data_Proc_TH);
    /* 电池电压采集任务 */
    OS_TaskCreate(ADC_Bat_Task,
                "ADC_BatTask",
                128 * 4,
                NULL,
                TASK_PRIORITY_ADC_BAT,
                &ADC_Bat_TH);
    /* ESP串口数据接收处理任务 */
    USER_ESP_USART_Init();
    OS_TaskCreate(ESP_USARTRx_Task,
                "ESP_USARTRxTask",
                256 * 4,
                NULL,
                TASK_PRIORITY_ESP_USARTRX,
                &ESP_UsartRx_TH);
    OS_QueueCreate(&ESP_UsartRx_Msg_QH ,5, sizeof(USART_QMsg_t));
    /* ESP串口数据处理任务 */
    OS_TaskCreate(ESP_UsartProc_Task,
                "ESP_USARTPrTask",
                256 * 4,
                NULL,
                TASK_PRIORITY_ESP_USARTPROC,
                &ESP_UsartProc_TH);
    OS_QueueCreate(&ESP_UsartData_QH ,5, RX_SINGLE_BUFSIZE);
    /* 心跳包发送任务 */
    OS_TaskCreate(HeartBeatSend_Task,
                "HeartSendTask",
                256 * 4,
                NULL,
                TASK_PRIORITY_HEARTBEAT_SEND,
                &HeartBeatSend_TH);
    /* ESP心跳包处理任务 */
    OS_TaskCreate(ESP_HeartBeatRece_Task,
                "ESP_HeartRTask",
                128 * 4,
                NULL,
                TASK_PRIORITY_ESP_HEARTBEAT_RECE,
                &ESP_HeartBeatRece_TH);
    OS_QueueCreate(&ESP_HeartBeatProc_QH ,1, U_E2S_HEARTBEAT_LEN);
}