/* 官方库及驱动函数 */
#include "stm32f4xx.h"
#include <string.h>
/* FreeRTOS库函数 */
#include "FreeRTOS.h"
#include "task.h"
#include "event_groups.h"
/* 个人库函数 */
#include "APP_Task.h"
#include "Periph_Init.h"
#include "USER_Sensor.h"
#include "USER_Delay.h"
#include "USER_NRF24L01.h"
#include "USER_Motor.h"
#include "USER_ADC.h"
#include "USER_ESP_USART.h"

/**
 * FreeRTOS句柄说明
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

/* Control_FreeRTOSTask */
static void Control_FreeRTOSTask(void *arg);
TaskHandle_t Control_TH = NULL;       // 控制任务句柄
QueueHandle_t ICM_DMA_Free_BH = NULL; // ICM42688的【DMA空闲】二值信号量

/* Sensor_Collection_FreeRTOSTask */
static void Sensor_Collection_FreeRTOSTask(void *arg);
static TaskHandle_t Sensor_Collection_TH = NULL; // 传感器数据采集任务句柄

/* Sensor_Data_Proc_FreeRTOSTask */
static void Sensor_Data_Proc_FreeRTOSTask(void *arg);
static TaskHandle_t Sensor_Data_Proc_TH = NULL;   // 传感器数据处理任务句柄
static USER_Eular_Data_t Sensor_Eular_Data = {0}; // 传感器欧拉角数据

/* NRF_Rece_FreeRTOSTask */
static void NRF_Rece_FreeRTOSTask(void *arg);
static uint8_t Ack_Payload_Buf[ACK_PAYLOAD_DATA_SIZE] = {0}; // Ack附带载荷缓存区   【float 4字节Pitch】【float 4字节Roll】【float 4字节电池电压】
TaskHandle_t NRF_Rece_TH = NULL;                             // NRF任务句柄
static QueueHandle_t Remote_Ctrl_Data_QH = NULL;             // 遥控器控制数据队列

/* ADC_Bat_FreeRTOSTask */
static void ADC_Bat_FreeRTOSTask(void *arg);
TaskHandle_t ADC_Bat_TH = NULL;

/* ESP_USARTRx_FreeRTOSTask */
static void ESP_USARTRx_FreeRTOSTask(void *arg);
static TaskHandle_t ESP_UsartRx_TH = NULL;
QueueHandle_t ESP_UsartRx_Msg_QH = NULL;

/* ESP_USARTTx_FreeRTOSTask */
static void ESP_USARTTx_FreeRTOSTask(void *arg);
static TaskHandle_t ESP_UsartTx_TH = NULL;
/* */

/**
 * @brief 控制任务
 *
 * @param arg
 */
static void Control_FreeRTOSTask(void *arg)
{
    static NRF_RemoteCtrl_Data_t Remote_Ctrl_Buf = {0}; // 接收数据缓存区
    while (1)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);                                                                          // 等待任务通知，定时器中断里通知任务
        QUEUE_REC_CHECK(xQueuePeek(Remote_Ctrl_Data_QH, &Remote_Ctrl_Buf, pdMS_TO_TICKS(0)), QUEUE_REC_ERR_PROC_DEFAULT); // 获取远程控制数据包
        /* PID计算 */
        float P_Angle_Acce_PID_Output = USER_P_ANGLE_ACCE_PID_Compute(Sensor_Eular_Data.Pitch,
                                                                      USER_P_ANGLE_PID_Compute(Sensor_Eular_Data.Pitch, (float)Remote_Ctrl_Buf.Pitch));
        float R_Angle_Acce_PID_Output = USER_R_ANGLE_ACCE_PID_Compute(Sensor_Eular_Data.Roll,
                                                                      USER_R_ANGLE_PID_Compute(Sensor_Eular_Data.Roll, (float)Remote_Ctrl_Buf.Roll));
        /* 油门混合 */
        float RemoteThr = (float)((Remote_Ctrl_Buf.Really_Thr_H << 8) | (Remote_Ctrl_Buf.Really_Thr_L)); // 油门获取
        USER_Motor_Control(MOTOR_LF, (uint16_t)(RemoteThr + P_Angle_Acce_PID_Output + R_Angle_Acce_PID_Output));
        USER_Motor_Control(MOTOR_RF, (uint16_t)(RemoteThr + P_Angle_Acce_PID_Output - R_Angle_Acce_PID_Output));
        USER_Motor_Control(MOTOR_LB, (uint16_t)(RemoteThr - P_Angle_Acce_PID_Output + R_Angle_Acce_PID_Output));
        USER_Motor_Control(MOTOR_RB, (uint16_t)(RemoteThr - P_Angle_Acce_PID_Output - R_Angle_Acce_PID_Output));
    }
}

/**
 * @brief 传感器数据采集任务
 *
 * @param arg
 */
static void Sensor_Collection_FreeRTOSTask(void *arg)
{
    TickType_t xLastWakeTime = 0;
    while (1)
    {
        xLastWakeTime = xTaskGetTickCount();
        SEMA_TAKE_CHECK(xSemaphoreTake(ICM_DMA_Free_BH, portMAX_DELAY), SEMA_TAKE_ERR_PROC_DEFAULT); // 等待ICM_DMA空闲
        USER_ICM_DMA_UpData(Sensor_Drv.ICM);                                                         // 中断里给予信号量
        if (xSemaphoreTake(ICM_DMA_Free_BH, pdTICKS_TO_MS(3)) != pdTRUE)                             // 等待DMA搬运结束
        {
            // ICM_DMA超时
            /* DMA重新配置 */
            DMA_ClearITPendingBit(ICM_DMA_USE, DMA_IT_TCIF0);
            DMA_Cmd(ICM_DMA_USE, DISABLE);
            DMA_SetCurrDataCounter(ICM_DMA_USE, ICM_DATA_SIZE);
            __icm_dma_timeout_err_proc();
        }
        USER_AK_UpData(Sensor_Drv.AK);                                                // 磁力计数据获取
        SEMA_GIVE_CHECK(xSemaphoreGive(ICM_DMA_Free_BH), SEMA_TAKE_ERR_PROC_DEFAULT); // 给与信号量供下次判断
        xTaskNotifyGive(Sensor_Data_Proc_TH);                                         // 通知任务
        vTaskDelayUntil(&xLastWakeTime, TS_SENSOR_COLLECTION_TASK);                   // 2ms执行一次
    }
}

/**
 * @brief 传感器数据处理任务
 *
 * @param arg
 */
static void Sensor_Data_Proc_FreeRTOSTask(void *arg)
{
    static ICM42688_Driver_t ICM_Drv_Buf = {0};
    static AK09911C_Driver_t AK_Drv_Buf = {0};
    memcpy(&ICM_Drv_Buf, Sensor_Drv.ICM, sizeof(ICM42688_Driver_t)); // 从一级传感器拷贝本地快照
    memcpy(&AK_Drv_Buf, Sensor_Drv.AK, sizeof(AK09911C_Driver_t));
    while (1)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // 等待传感器采集任务通知

        vTaskSuspendAll();                               // 挂起调度器
        Copy_ICM_CoreData(&ICM_Drv_Buf, Sensor_Drv.ICM); // 拷贝ICM42688快照
        Copy_AK_CoreData(&AK_Drv_Buf, Sensor_Drv.AK);    // 拷贝AK09911C快照
        xTaskResumeAll();                                // 解挂调度器

        /* 数据处理 */
        BYTESWAP_ARRAY_16BIT(&ICM_Drv_Buf.ICM_Data_Buf, ICM_ALL_DATA_SIZE_16BIT); // 交换字节序
        USER_ICM_ACCEL_GYRO_Fil(&ICM_Drv_Buf);                                    // 数据滤波
        USER_Slove_Eular(&ICM_Drv_Buf, &AK_Drv_Buf);                              // 解算欧拉角

        /* 维护源驱动实例 */
        vTaskSuspendAll();                                     // 挂起调度器
        ICM_Up_DrvBuf_To_SrcDrv(Sensor_Drv.ICM, &ICM_Drv_Buf); // ICM42688维护【源结构体】
        AK_Up_DrvBuf_To_SrcDrv(Sensor_Drv.AK, &AK_Drv_Buf);    // AK09911C维护【源结构体】
        /* 将欧拉角数据数据复制到Ack附带载荷缓存区 */
        memcpy(&Ack_Payload_Buf[ACK_PAYLOAD_PITCH_OFFSET], &ICM_Drv_Buf.ICM_Value.Pitch, sizeof(float));
        memcpy(&Ack_Payload_Buf[ACK_PAYLOAD_ROLL_OFFSET], &ICM_Drv_Buf.ICM_Value.Roll, sizeof(float));
        /* 把欧拉角数据拷贝一份给PID控制使用 */
        Sensor_Eular_Data.Pitch = ICM_Drv_Buf.ICM_Value.Pitch;
        Sensor_Eular_Data.Roll = ICM_Drv_Buf.ICM_Value.Roll;
        Sensor_Eular_Data.Yaw = ICM_Drv_Buf.ICM_Value.Yaw;
        xTaskResumeAll(); // 解挂调度器
    }
}

/**
 * @brief NRF数据接收任务
 *
 * @param arg
 */
static void NRF_Rece_FreeRTOSTask(void *arg)
{
    static NRF24L01_Pack_t Rx_Buf = {0};                     // 接收数据缓存区
    static NRF_RemoteCtrl_Data_t Remote_Ctrl_Data_Buf = {0}; // 远程控制数据包缓存区
    while (1)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // 等待任务通知，在外部中断中给与
        /* 最快速度写入AckPayload，130us后芯片回复Ack并且将附带载荷传回 */
        taskENTER_CRITICAL();
        USER_NRF_W_TXFIFO(&NRF_DRV, W_TX_ACK_PAYLOAD, Ack_Payload_Buf, sizeof(Ack_Payload_Buf), 0); // 写Ack附带载荷
        taskEXIT_CRITICAL();

        USER_NRF_ClearITFLAG(&NRF_DRV, RX_DR); // 清除中断标志位，恢复引脚电平
        USER_NRF_R_RxFIFO_LatestData(&NRF_DRV, &Rx_Buf);
        if ((Rx_Buf.Data[0] == NRF_DATA_HEAD) && (Rx_Buf.Data[NRF_DATA_SIZE_BYTE - 1] == NRF_DATA_END))
        {
            // 发送端直接定义结构体，再用8位指针与sizeof配合将结构体整体打包发送（包含填充字节），避免内存对齐问题，注意要小于32字节
            memcpy(&Remote_Ctrl_Data_Buf, &Rx_Buf, sizeof(NRF_RemoteCtrl_Data_t));
            QUEUE_SEND_CHECK(xQueueOverwrite(Remote_Ctrl_Data_QH, &Remote_Ctrl_Data_Buf), QUEUE_SEND_ERR_PROC_DEFAULT); // 将数据发送到队列
        }
        else
        {
            __nrf_rec_head_end_err_proc();
        }
    }
}

/**
 * @brief 电池电压采集任务
 *
 * @param arg
 */
static void ADC_Bat_FreeRTOSTask(void *arg)
{
    TickType_t xLastWakeTime = 0;
    while (1)
    {
        ADC_BAT_START();
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // 等待任务通知，在ADC采集完成中断中给与
        xLastWakeTime = xTaskGetTickCount();
        float Bat_Value = USER_ADC_TO_VOLTAGE(USER_GET_ADC_VALUE(ADC_BAT_USE_ADC)); // 获取ADC值后反推实际电压值

        taskENTER_CRITICAL();
        memcpy(&Ack_Payload_Buf[ACK_PAYLOAD_BAT_OFFSET], &Bat_Value, sizeof(float)); // 把数据写到Ack缓存区
        taskEXIT_CRITICAL();

        __low_bat_voltage_proc();

        xTaskDelayUntil(&xLastWakeTime, TS_ADC_BAT_TASK);
    }
}

uint8_t Rx_test[128] = {0};
/**
 * @brief ESP串口数据接收处理任务
 *
 * @param arg
 */
static void ESP_USARTRx_FreeRTOSTask(void *arg)
{
    USART_QMsg_t queue = {0};
    while (1)
    {
        xQueueReceive(ESP_UsartRx_Msg_QH, &queue, portMAX_DELAY);
        Hal_USART_GetRxData(&USART1_Handle, queue, Rx_test);
    }
}

/**
 * @brief ESP串口数据发送处理任务
 *
 * @param arg
 */
static void ESP_USARTTx_FreeRTOSTask(void *arg)
{
    uint8_t test[4] = {0, 1, 2, 3};
    USART_QMsg_t a = {0};
    while (1)
    {
        Hal_USART_FilTxBuf(&USART1_Handle, test, 4, &a);
        DMA_Cmd(ESP_USART_TXDMA_USE, DISABLE);
        ESP_USART_TXDMA_USE->M0AR = (uint32_t)a.Start_Addr;

        DMA_SetCurrDataCounter(ESP_USART_TXDMA_USE, a.Data_Len);
        xSemaphoreTake(USART1_Handle.Tx_DMA_Lock, 10);
        DMA_Cmd(ESP_USART_TXDMA_USE, ENABLE);
        for (uint8_t i = 0; i < 4; i++)
        {
            test[i]++;
        }
        vTaskDelay(2000);
    }
}

/**
 * @brief FreeRTOS初始化
 * @note 执行创建任务与信号量
 */
void USER_FreeRTOS_Init(void)
{
    /* 控制任务 */
    ICM_DMA_Free_BH = xSemaphoreCreateBinary();
    SEMA_GIVE_CHECK(xSemaphoreGive(ICM_DMA_Free_BH), SEMA_GIVE_ERR_PROC_DEFAULT);
    xTaskCreate(Control_FreeRTOSTask,
                "ICM_Task",
                1024,
                NULL,
                TASK_PRIORITY_CONTROL,
                &Control_TH);
    /* NRF任务 */
    xTaskCreate(NRF_Rece_FreeRTOSTask,
                "NRF_Task",
                1024,
                NULL,
                TASK_PRIORITY_NRF_Rece,
                &NRF_Rece_TH);
    Remote_Ctrl_Data_QH = xQueueCreate(1, sizeof(NRF_RemoteCtrl_Data_t));
    /* 传感器数据采集任务 */
    xTaskCreate(Sensor_Collection_FreeRTOSTask,
                "Sensor_CTask",
                1024,
                NULL,
                TASK_PRIORITY_SENSOR_COLLECTION,
                &Sensor_Collection_TH);
    /* 传感器数据处理任务 */
    xTaskCreate(Sensor_Data_Proc_FreeRTOSTask,
                "Sensor_PTask",
                1024,
                NULL,
                TASK_PRIORITY_SENSOR_DATA_PROC,
                &Sensor_Data_Proc_TH);
    /* 电池电压采集任务 */
    xTaskCreate(ADC_Bat_FreeRTOSTask,
                "ADC_BatTask",
                256,
                NULL,
                TASK_PRIORITY_ADC_BAT,
                &ADC_Bat_TH);
    /* ESP串口数据接收处理任务 */
    USER_ESP_USART_Init();
    xTaskCreate(ESP_USARTRx_FreeRTOSTask,
                "ESP_USARTRxTask",
                256,
                NULL,
                TASK_PRIORITY_ESP_USARTRX,
                &ESP_UsartRx_TH);
    ESP_UsartRx_Msg_QH = xQueueCreate(5, sizeof(USART_QMsg_t));
    /* ESP串口数据发送处理任务 */
    xTaskCreate(ESP_USARTTx_FreeRTOSTask,
                "ESP_USARTTxTask",
                256,
                NULL,
                TASK_PRIORITY_ESP_USARTTX,
                &ESP_UsartTx_TH);
}