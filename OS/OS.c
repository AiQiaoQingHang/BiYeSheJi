#include "OS.h"

/**
 * @brief 等待任务通知
 * @param ClearCountOnExit 退出时是否清除通知计数
 * @param Timeout 超时时间
 * @return 通知值
 */
uint32_t OS_TaskNotifyTake(uint8_t ClearCountOnExit, OS_Tick_t Timeout)
{
    return ulTaskNotifyTake(ClearCountOnExit ? pdTRUE : pdFALSE, Timeout);
}

/**
 * @brief 发送任务通知（增加通知计数）
 * @param TaskHandle 任务句柄
 * @return OS错误码
 */
OS_Err_t OS_TaskNotifyGive(OS_TaskHandle_t TaskHandle)
{
    OS_ASSERT(TaskHandle);
    BaseType_t result = xTaskNotifyGive(TaskHandle);
    return (result == pdPASS) ? OS_ERR_OK : OS_ERR_FAIL;
}

/**
 * @brief 发送任务通知（增加通知计数，ISR版本）
 * @param TaskHandle 任务句柄
 * @return OS错误码
 */
OS_Err_t OS_TaskNotifyGiveFromISR(OS_TaskHandle_t TaskHandle)
{
    OS_ASSERT(TaskHandle);
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(TaskHandle, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    return OS_ERR_OK;
}
/**
 * @brief 发送任务通知（带参数和操作类型）
 * @param TaskHandle 任务句柄
 * @param Value 通知值
 * @param Action 操作类型
 * @return OS错误码
 */
OS_Err_t OS_TaskNotify(OS_TaskHandle_t TaskHandle, uint32_t Value, uint8_t Action)
{
    OS_ASSERT(TaskHandle);
    BaseType_t result = xTaskNotify(TaskHandle, Value, (eNotifyAction)Action);
    return (result == pdPASS) ? OS_ERR_OK : OS_ERR_FAIL;
}

/**
 * @brief 创建任务
 * @param TaskFunc 任务函数指针
 * @param Name 任务名称
 * @param StackSize 堆栈大小（字节）
 * @param Param 任务参数
 * @param Priority 任务优先级
 * @param TaskHandle 任务句柄指针
 * @return OS错误码
 */
OS_Err_t OS_TaskCreate(OS_TaskFunc_t TaskFunc,
                       const char *Name,
                       uint32_t StackSize,
                       void *Param,
                       uint8_t Priority,
                       OS_TaskHandle_t *TaskHandle)
{
    OS_ASSERT(TaskFunc);
    OS_ASSERT(Name);
    OS_ASSERT(TaskHandle);

    if (Priority >= OS_MAX_TASK_PRIORITY)
    {
        Priority = OS_MAX_TASK_PRIORITY - 1;
    }

    BaseType_t result = xTaskCreate(
        (TaskFunction_t)TaskFunc,
        Name,
        StackSize / sizeof(StackType_t),
        Param,
        Priority,
        TaskHandle);

    return (result == pdPASS) ? OS_ERR_OK : OS_ERR_FAIL;
}

/**
 * @brief 删除任务
 * @param TaskHandle 任务句柄
 * @return OS错误码
 */
OS_Err_t OS_TaskDelete(OS_TaskHandle_t TaskHandle)
{
    OS_ASSERT(TaskHandle);
    vTaskDelete(TaskHandle);
    return OS_ERR_OK;
}

/**
 * @brief 挂起任务
 * @param TaskHandle 任务句柄
 * @return OS错误码
 */
OS_Err_t OS_TaskSuspend(OS_TaskHandle_t TaskHandle)
{
    OS_ASSERT(TaskHandle);
    vTaskSuspend(TaskHandle);
    return OS_ERR_OK;
}

/**
 * @brief 恢复任务
 * @param TaskHandle 任务句柄
 * @return OS错误码
 */
OS_Err_t OS_TaskResume(OS_TaskHandle_t TaskHandle)
{
    OS_ASSERT(TaskHandle);
    vTaskResume(TaskHandle);
    return OS_ERR_OK;
}

/**
 * @brief 创建二进制信号量
 * @param SemHandle 信号量句柄指针
 * @return OS错误码
 */
OS_Err_t OS_SemBinaryCreate(OS_SemHandle_t *SemHandle)
{
    OS_ASSERT(SemHandle);
    *SemHandle = xSemaphoreCreateBinary();
    return (*SemHandle != NULL) ? OS_ERR_OK : OS_ERR_MEMORY;
}

/**
 * @brief 创建计数信号量
 * @param SemHandle 信号量句柄指针
 * @param MaxCount 最大计数值
 * @param InitialCount 初始计数值
 * @return OS错误码
 */
OS_Err_t OS_SemCountingCreate(OS_SemHandle_t *SemHandle, uint32_t MaxCount, uint32_t InitialCount)
{
    OS_ASSERT(SemHandle);
    *SemHandle = xSemaphoreCreateCounting(MaxCount, InitialCount);
    return (*SemHandle != NULL) ? OS_ERR_OK : OS_ERR_MEMORY;
}

/**
 * @brief 创建互斥信号量
 * @param MutexHandle 互斥信号量句柄指针
 * @return OS错误码
 */
OS_Err_t OS_MutexCreate(OS_SemHandle_t *MutexHandle)
{
    OS_ASSERT(MutexHandle);
    *MutexHandle = xSemaphoreCreateMutex();
    return (*MutexHandle != NULL) ? OS_ERR_OK : OS_ERR_MEMORY;
}

/**
 * @brief 获取信号量
 * @param SemHandle 信号量句柄
 * @param Timeout 超时时间
 * @return OS错误码
 */
OS_Err_t OS_SemTake(OS_SemHandle_t SemHandle, OS_Tick_t Timeout)
{
    OS_ASSERT(SemHandle);
    BaseType_t result = xSemaphoreTake(SemHandle, Timeout);
    if (result == pdTRUE)
    {
        return OS_ERR_OK;
    }
    else if (Timeout == OS_DELAY_IMMEDIATE)
    {
        return OS_ERR_FAIL;
    }
    else
    {
        return OS_ERR_TIMEOUT;
    }
}

/**
 * @brief 释放信号量
 * @param SemHandle 信号量句柄
 * @return OS错误码
 */
OS_Err_t OS_SemGive(OS_SemHandle_t SemHandle)
{
    OS_ASSERT(SemHandle);
    BaseType_t result = xSemaphoreGive(SemHandle);
    return (result == pdTRUE) ? OS_ERR_OK : OS_ERR_FAIL;
}

/**
 * @brief 从中断释放信号量
 * @param SemHandle 信号量句柄
 * @return OS错误码
 */
OS_Err_t OS_SemGiveFromISR(OS_SemHandle_t SemHandle)
{
    OS_ASSERT(SemHandle);
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    BaseType_t result = xSemaphoreGiveFromISR(SemHandle, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    return (result == pdTRUE) ? OS_ERR_OK : OS_ERR_FAIL;
}

/**
 * @brief 删除信号量
 * @param SemHandle 信号量句柄
 * @return OS错误码
 */
OS_Err_t OS_SemDelete(OS_SemHandle_t SemHandle)
{
    OS_ASSERT(SemHandle);
    vSemaphoreDelete(SemHandle);
    return OS_ERR_OK;
}

/**
 * @brief 创建消息队列
 * @param QueueHandle 队列句柄指针
 * @param QueueLength 队列长度
 * @param ItemSize 消息项大小
 * @return OS错误码
 */
OS_Err_t OS_QueueCreate(OS_QueueHandle_t *QueueHandle,
                        uint32_t QueueLength,
                        uint32_t ItemSize)
{
    OS_ASSERT(QueueHandle);
    if (QueueLength == 0 || ItemSize == 0)
    {
        return OS_ERR_INVALID_PARAM;
    }
    *QueueHandle = xQueueCreate(QueueLength, ItemSize);
    return (*QueueHandle != NULL) ? OS_ERR_OK : OS_ERR_MEMORY;
}

/**
 * @brief 发送消息到队列
 * @param QueueHandle 队列句柄
 * @param Item 消息指针
 * @param Timeout 超时时间
 * @return OS错误码
 */
OS_Err_t OS_QueueSend(OS_QueueHandle_t QueueHandle,
                      const void *Item,
                      OS_Tick_t Timeout)
{
    OS_ASSERT(QueueHandle);
    OS_ASSERT(Item);
    BaseType_t result = xQueueSend(QueueHandle, Item, Timeout);
    if (result == pdTRUE)
    {
        return OS_ERR_OK;
    }
    else if (Timeout == OS_DELAY_IMMEDIATE)
    {
        return OS_ERR_FAIL;
    }
    else
    {
        return OS_ERR_TIMEOUT;
    }
}

/**
 * @brief 从中断发送消息到队列
 * @param QueueHandle 队列句柄
 * @param Item 消息指针
 * @return OS错误码
 */
OS_Err_t OS_QueueSendFromISR(OS_QueueHandle_t QueueHandle,
                             const void *Item)
{
    OS_ASSERT(QueueHandle);
    OS_ASSERT(Item);
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    BaseType_t result = xQueueSendFromISR(QueueHandle, Item, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    return (result == pdTRUE) ? OS_ERR_OK : OS_ERR_FAIL;
}

/**
 * @brief 从队列接收消息
 * @param QueueHandle 队列句柄
 * @param Buffer 接收缓冲区
 * @param Timeout 超时时间
 * @return OS错误码
 */
OS_Err_t OS_QueueReceive(OS_QueueHandle_t QueueHandle,
                         void *Buffer,
                         OS_Tick_t Timeout)
{
    OS_ASSERT(QueueHandle);
    OS_ASSERT(Buffer);
    BaseType_t result = xQueueReceive(QueueHandle, Buffer, Timeout);
    if (result == pdTRUE)
    {
        return OS_ERR_OK;
    }
    else if (Timeout == OS_DELAY_IMMEDIATE)
    {
        return OS_ERR_FAIL;
    }
    else
    {
        return OS_ERR_TIMEOUT;
    }
}

/**
 * @brief 从中断从队列接收消息
 * @param QueueHandle 队列句柄
 * @param Buffer 接收缓冲区
 * @return OS错误码
 */
OS_Err_t OS_QueueReceiveFromISR(OS_QueueHandle_t QueueHandle,
                                void *Buffer)
{
    OS_ASSERT(QueueHandle);
    OS_ASSERT(Buffer);
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    BaseType_t result = xQueueReceiveFromISR(QueueHandle, Buffer, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    return (result == pdTRUE) ? OS_ERR_OK : OS_ERR_FAIL;
}

/**
 * @brief 删除队列
 * @param QueueHandle 队列句柄
 * @return OS错误码
 */
OS_Err_t OS_QueueDelete(OS_QueueHandle_t QueueHandle)
{
    OS_ASSERT(QueueHandle);
    vQueueDelete(QueueHandle);
    return OS_ERR_OK;
}

/**
 * @brief 创建事件组
 * @param EventHandle 事件组句柄指针
 * @return OS错误码
 */
OS_Err_t OS_EventGroupCreate(OS_EventHandle_t *EventHandle)
{
    OS_ASSERT(EventHandle);
    *EventHandle = xEventGroupCreate();
    return (*EventHandle != NULL) ? OS_ERR_OK : OS_ERR_MEMORY;
}

/**
 * @brief 设置事件位
 * @param EventHandle 事件组句柄
 * @param BitsToSet 要设置的位掩码
 * @return OS错误码
 */
OS_Err_t OS_EventGroupSetBits(OS_EventHandle_t EventHandle, uint32_t BitsToSet)
{
    OS_ASSERT(EventHandle);
    EventBits_t result = xEventGroupSetBits(EventHandle, BitsToSet);
    return (result != 0) ? OS_ERR_OK : OS_ERR_FAIL;
}

/**
 * @brief 清除事件位
 * @param EventHandle 事件组句柄
 * @param BitsToClear 要清除的位掩码
 * @return OS错误码
 */
OS_Err_t OS_EventGroupClearBits(OS_EventHandle_t EventHandle, uint32_t BitsToClear)
{
    OS_ASSERT(EventHandle);
    EventBits_t result = xEventGroupClearBits(EventHandle, BitsToClear);
    return (result != 0) ? OS_ERR_OK : OS_ERR_FAIL;
}

/**
 * @brief 等待事件位
 * @param EventHandle 事件组句柄
 * @param BitsToWaitFor 要等待的位掩码
 * @param ClearOnExit 退出时是否清除位
 * @param WaitForAllBits 是否等待所有位
 * @param Timeout 超时时间
 * @return 触发的事件位
 */
uint32_t OS_EventGroupWaitBits(OS_EventHandle_t EventHandle,
                               uint32_t BitsToWaitFor,
                               uint8_t ClearOnExit,
                               uint8_t WaitForAllBits,
                               OS_Tick_t Timeout)
{
    OS_ASSERT(EventHandle);
    return xEventGroupWaitBits(EventHandle,
                               BitsToWaitFor,
                               ClearOnExit ? pdTRUE : pdFALSE,
                               WaitForAllBits ? pdTRUE : pdFALSE,
                               Timeout);
}

/**
 * @brief 删除事件组
 * @param EventHandle 事件组句柄
 * @return OS错误码
 */
OS_Err_t OS_EventGroupDelete(OS_EventHandle_t EventHandle)
{
    OS_ASSERT(EventHandle);
    vEventGroupDelete(EventHandle);
    return OS_ERR_OK;
}

/**
 * @brief 创建软件定时器
 * @param TimerHandle 定时器句柄指针
 * @param TimerName 定时器名称
 * @param TimerPeriod 定时周期（节拍）
 * @param AutoReload 是否自动重载
 * @param TimerParam 定时器参数
 * @param CallbackFunction 回调函数
 * @return OS错误码
 */
OS_Err_t OS_TimerCreate(OS_TimerHandle_t *TimerHandle,
                        const char *TimerName,
                        OS_Tick_t TimerPeriod,
                        uint8_t AutoReload,
                        void *TimerParam,
                        OS_TimerCallback_t CallbackFunction)
{
    OS_ASSERT(TimerHandle);
    OS_ASSERT(CallbackFunction);
    *TimerHandle = xTimerCreate(TimerName,
                                TimerPeriod,
                                AutoReload ? pdTRUE : pdFALSE,
                                TimerParam,
                                (TimerCallbackFunction_t)CallbackFunction);

    return (*TimerHandle != NULL) ? OS_ERR_OK : OS_ERR_MEMORY;
}

/**
 * @brief 启动定时器
 * @param TimerHandle 定时器句柄
 * @param Timeout 启动超时时间
 * @return OS错误码
 */
OS_Err_t OS_TimerStart(OS_TimerHandle_t TimerHandle, OS_Tick_t Timeout)
{
    OS_ASSERT(TimerHandle);
    BaseType_t result = xTimerStart(TimerHandle, Timeout);
    return (result == pdPASS) ? OS_ERR_OK : OS_ERR_FAIL;
}

/**
 * @brief 停止定时器
 * @param TimerHandle 定时器句柄
 * @param Timeout 停止超时时间
 * @return OS错误码
 */
OS_Err_t OS_TimerStop(OS_TimerHandle_t TimerHandle, OS_Tick_t Timeout)
{
    OS_ASSERT(TimerHandle);
    BaseType_t result = xTimerStop(TimerHandle, Timeout);
    return (result == pdPASS) ? OS_ERR_OK : OS_ERR_FAIL;
}

/**
 * @brief 删除定时器
 * @param TimerHandle 定时器句柄
 * @param Timeout 删除超时时间
 * @return OS错误码
 */
OS_Err_t OS_TimerDelete(OS_TimerHandle_t TimerHandle, OS_Tick_t Timeout)
{
    OS_ASSERT(TimerHandle);
    BaseType_t result = xTimerDelete(TimerHandle, Timeout);
    return (result == pdPASS) ? OS_ERR_OK : OS_ERR_FAIL;
}