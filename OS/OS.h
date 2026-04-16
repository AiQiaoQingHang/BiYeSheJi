#ifndef __OS_H
#define __OS_H

#include <stdint.h>
#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include "timers.h"

#define OS_ASSERT(x)                     \
    do                                   \
    {                                    \
        if (x == NULL || x == 0)         \
        {                                \
            return OS_ERR_INVALID_PARAM; \
        }                                \
    } while (0)
// #define OS_ASSERT(x) (void)(x)

#define OS_TASK_NAME_LEN configMAX_TASK_NAME_LEN  // 任务名称最大长度
#define OS_MAX_TASK_PRIORITY configMAX_PRIORITIES // 最大任务优先级
/* 数据类型定义 */
typedef void (*OS_TaskFunc_t)(void *arg);       // 任务函数指针类型
typedef TaskHandle_t OS_TaskHandle_t;        // 任务句柄
typedef SemaphoreHandle_t OS_SemHandle_t;    // 信号量句柄
typedef QueueHandle_t OS_QueueHandle_t;      // 队列句柄
typedef EventGroupHandle_t OS_EventHandle_t; // 事件组句柄
typedef TimerHandle_t OS_TimerHandle_t;      // 软件定时器句柄
typedef TickType_t OS_Tick_t;                // 系统时钟节拍
/* OS错误码 */
typedef enum
{
    OS_ERR_OK = 0,        // 操作成功
    OS_ERR_FAIL,          // 操作失败
    OS_ERR_TIMEOUT,       // 操作超时
    OS_ERR_INVALID_PARAM, // 参数错误
    OS_ERR_MEMORY,        // 内存不足
} OS_Err_t;
/* 常量定义 */
#define OS_DELAY_MAX portMAX_DELAY // 无限等待
#define OS_DELAY_IMMEDIATE 0       // 立即返回
/* 任务管理API */
// 任务创建
OS_Err_t OS_TaskCreate(OS_TaskFunc_t TaskFunc,
                       const char *Name,
                       uint32_t StackSize,
                       void *Param,
                       uint8_t Priority,
                       OS_TaskHandle_t *TaskHandle);
// 任务通知
uint32_t OS_TaskNotifyTake(uint8_t ClearCountOnExit, OS_Tick_t Timeout);
OS_Err_t OS_TaskNotifyGive(OS_TaskHandle_t TaskHandle);
OS_Err_t OS_TaskNotifyGiveFromISR(OS_TaskHandle_t TaskHandle);
OS_Err_t OS_TaskNotify(OS_TaskHandle_t TaskHandle, uint32_t Value, uint8_t Action);
// 任务删除
OS_Err_t OS_TaskDelete(OS_TaskHandle_t TaskHandle);
// 任务挂起与恢复
OS_Err_t OS_TaskSuspend(OS_TaskHandle_t TaskHandle);
OS_Err_t OS_TaskResume(OS_TaskHandle_t TaskHandle);
// 任务延时
#define OS_DelayMs(Milliseconds) vTaskDelay(pdMS_TO_TICKS(Milliseconds))
#define OS_DelayTick(Ticks) vTaskDelay(Ticks)
#define OS_DelayUntil(LastWakeTime, TimeToWait) xTaskDelayUntil(LastWakeTime, TimeToWait)
#define OS_GetTickCount() xTaskGetTickCount()
/* 信号量API */
// 二进制信号量
OS_Err_t OS_SemBinaryCreate(OS_SemHandle_t *SemHandle);
// 计数信号量
OS_Err_t OS_SemCountingCreate(OS_SemHandle_t *SemHandle, uint32_t MaxCount, uint32_t InitialCount);
// 互斥信号量
OS_Err_t OS_MutexCreate(OS_SemHandle_t *MutexHandle);
// 信号量操作
OS_Err_t OS_SemTake(OS_SemHandle_t SemHandle, OS_Tick_t Timeout);
OS_Err_t OS_SemGive(OS_SemHandle_t SemHandle);
OS_Err_t OS_SemGiveFromISR(OS_SemHandle_t SemHandle);
OS_Err_t OS_SemDelete(OS_SemHandle_t SemHandle);
/* 消息队列API */
OS_Err_t OS_QueueCreate(OS_QueueHandle_t *QueueHandle,
                        uint32_t QueueLength,
                        uint32_t ItemSize);
OS_Err_t OS_QueueSend(OS_QueueHandle_t QueueHandle,
                      const void *Item,
                      OS_Tick_t Timeout);
OS_Err_t OS_QueueSendFromISR(OS_QueueHandle_t QueueHandle,
                             const void *Item);
OS_Err_t OS_QueueReceive(OS_QueueHandle_t QueueHandle,
                         void *Buffer,
                         OS_Tick_t Timeout);
OS_Err_t OS_QueueReceiveFromISR(OS_QueueHandle_t QueueHandle,
                                void *Buffer);
OS_Err_t OS_QueueDelete(OS_QueueHandle_t QueueHandle);
/* 事件组API */
OS_Err_t OS_EventGroupCreate(OS_EventHandle_t *EventHandle);
OS_Err_t OS_EventGroupSetBits(OS_EventHandle_t EventHandle, uint32_t BitsToSet);
OS_Err_t OS_EventGroupClearBits(OS_EventHandle_t EventHandle, uint32_t BitsToClear);
uint32_t OS_EventGroupWaitBits(OS_EventHandle_t EventHandle,
                               uint32_t BitsToWaitFor,
                               uint8_t ClearOnExit,
                               uint8_t WaitForAllBits,
                               OS_Tick_t Timeout);
OS_Err_t OS_EventGroupDelete(OS_EventHandle_t EventHandle);
/* 软件定时器API */
// 定时器回调函数类型
typedef void (*OS_TimerCallback_t)(OS_TimerHandle_t TimerHandle, void *Param);
// 定时器创建
OS_Err_t OS_TimerCreate(OS_TimerHandle_t *TimerHandle,
                        const char *TimerName,
                        OS_Tick_t TimerPeriod,
                        uint8_t AutoReload,
                        void *TimerParam,
                        OS_TimerCallback_t CallbackFunction);
OS_Err_t OS_TimerStart(OS_TimerHandle_t TimerHandle, OS_Tick_t Timeout);
OS_Err_t OS_TimerStop(OS_TimerHandle_t TimerHandle, OS_Tick_t Timeout);
OS_Err_t OS_TimerDelete(OS_TimerHandle_t TimerHandle, OS_Tick_t Timeout);
/* 临界区API */
#define OS_ENTER_CRITICAL() taskENTER_CRITICAL()
#define OS_EXIT_CRITICAL() taskEXIT_CRITICAL()
/* 调度器控制API */
#define OS_SCHEDULER_START() vTaskStartScheduler()
#define OS_SUSPEND_ALL() vTaskSuspendAll()
#define OS_RESUME_ALL() xTaskResumeAll()

#endif /* __OS_H */