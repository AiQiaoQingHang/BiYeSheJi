#ifndef DRV_USART_H
#define DRV_USART_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "semphr.h"
/*
***********************************************************************************************************************************************
* 简介：      
*         (1)此模块做了简单的线程保护，运行线程保护需要提供部分函数的宏定义
*         (2)整体结构为一个多级FIFO形式，有几级FIFO由宏定义TX_BUFCNT、RX_BUFCNT决定，单级FIFO大小由宏定义TX_SINGLE_BUFSIZE、RX_SINGLE_BUFSIZE决定
*         (3)务必确保单次的数据传输不会超过TX_SINGLE_BUFSIZE、RX_SINGLE_BUFSIZE否则接收会回环覆盖头部，发送会溢出修改其他内存
***********************************************************************************************************************************************
* 接收方法：
*         (1)接收使用DMA循环模式 + 串口空闲中断，DMA的Count配置为RX_SINGLE_BUFSIZE
*         (2)在串口空闲中断中调用Hal_USART_RxProc打包【数据起始地址】和【数据长度】为USART_QMsg_t,并维护驱动实例
*         (3)打包完后，发送USART_QMsg_t到队列通知任务处理
*         (4)在任务中调用Hal_USART_GetRxData函数，得到数据
***********************************************************************************************************************************************
* 发送方法：
*         (1)发送使用DMA普通模式 + DMA传输完成中断
*         (2)调用Hal_USART_FilTxBuf函数填充缓存区,得到USART_QMsg_t结构体发送到队列通知任务启动DMA
*         (3)在任务中根据队列中的内容驱动DMA，注意需要自己先尝试获取DMA锁
*         (4)在DMA传输完成中断中调用Hal_USART_TxProcISR函数维护驱动实例
***********************************************************************************************************************************************
* 线程保护
* 需宏定义：
*                 宏   定   义                *                  简   要   说   明             *        FreeRTOS   举   例
*         (1) Lock_TYPE                       *   锁的类型                                     *   SemaphoreHandle_t
*         (2) LOCK_INIT(LockHandle)           *   初始化Rx锁与Tx锁，通常为互斥锁                 *   LockHandle = xSemaphoreCreateMutex()
*         (3) LOCK_DMA_INIT(LockHandle)       *   初始化DMA锁，互斥锁不能在中断中使用故单独创建   *   LockHandle = xSemaphoreCreateBinary()
*         (4) LOCK_TAKE(LockHandle, Timeout)  *   获取锁                                       *   xSemaphoreTake(LockHandle, pdMS_TO_TICKS(Timeout))
*         (5) LOCK_GIVE(LockHandle)           *   返还锁                                       *   xSemaphoreGive(LockHandle)
*         (6) LOCK_TAKE_FROMISR(LockHandle)   *   获取锁(ISR)，暂时未使用                       *   xSemaphoreTakeFromISR(LockHandle, NULL)
*         (7) LOCK_GIVE_FROMISR(LockHandle)   *   返还锁(ISR)                                  *   xSemaphoreGiveFromISR(LockHandle, NULL)
*         (8) LOCK_ENTERCRI()                 *   屏蔽中断，进临界区                            *   taskENTER_CRITICAL()
*         (9) LOCK_EXTICRI()                  *   恢复中断，退出临界区                          *   taskEXIT_CRITICAL()
***********************************************************************************************************************************************
*/

#define TX_BUFCNT 3           // 发送缓存区个数
#define RX_BUFCNT 3           // 接收缓存区个数
#define TX_SINGLE_BUFSIZE 128 // 单个发送缓存区大小【单位:字节】
#define RX_SINGLE_BUFSIZE 128 // 单个接收缓存区大小【单位:字节】

#define CONFIG_Thread_Protection 1 // 线程保护

#if CONFIG_Thread_Protection == 1
/*
 * 锁的类型
 * 决定USART_Driver_t结构体Tx锁，Rx锁，Tx_DMA锁类型
 */
#define Lock_TYPE SemaphoreHandle_t

/*
 * 获取锁超时时间
 * 所有获取锁的默认Timeout
 */
#define LOCK_TAKE_TIMEOUT 10

/*
 * 锁初始化
 * LOCK_INIT用于初始化Tx锁和Rx锁，通常为互斥锁
 * LOCK_DMA_INIT用于初始化Tx_DMA锁，由于DMA锁需要在中断中返还，而中断不允许使用互斥锁，所以需要单独创建
 */
#define LOCK_INIT(LockHandle)                 \
    do                                        \
    {                                         \
        LockHandle = xSemaphoreCreateMutex(); \
        LOCK_GIVE(LockHandle);                \
    } while (0)
#define LOCK_DMA_INIT(LockHandle)              \
    do                                         \
    {                                          \
        LockHandle = xSemaphoreCreateBinary(); \
        LOCK_GIVE(LockHandle);                 \
    } while (0)

/*
 * 获取锁
 * 内部填充获取锁的函数
 */
#define LOCK_TAKE(LockHandle, Timeout)                                    \
    do                                                                    \
    {                                                                     \
        if (xSemaphoreTake(LockHandle, pdMS_TO_TICKS(Timeout)) != pdTRUE) \
            return HAL_USART_LOCKTAKE_FAIL;                               \
    } while (0)

/*
 * 返还锁
 * 内部填充返还锁的函数
 */
#define LOCK_GIVE(LockHandle)       \
    do                              \
    {                               \
        xSemaphoreGive(LockHandle); \
    } while (0)

/*
 * ISR系列的获取及返还锁
 * LOCK_GIVE_FROMISR被用在DMA锁的返还，LOCK_TAKE_FROMISR没有作用
 */
#define LOCK_TAKE_FROMISR(LockHandle)            \
    do                                           \
    {                                            \
        xSemaphoreTakeFromISR(LockHandle, NULL); \
    } while (0)
#define LOCK_GIVE_FROMISR(LockHandle)            \
    do                                           \
    {                                            \
        xSemaphoreGiveFromISR(LockHandle, NULL); \
    } while (0)

/*
 * 进入及退出临界区
 * 部分变量会在中断中及任务中被修改，需暂时屏蔽中断
 */
#define LOCK_ENTERCRI()       \
    do                        \
    {                         \
        taskENTER_CRITICAL(); \
    } while (0)
#define LOCK_EXTICRI()       \
    do                       \
    {                        \
        taskEXIT_CRITICAL(); \
    } while (0)
#else
#define LOCK_INIT(LockHandle) (void *)0
#define LOCK_DMA_INIT(LockHandle) (void *)0
#define LOCK_TAKE(LockHandle, Timeout) (void *)0
#define LOCK_GIVE(LockHandle) (void *)0
#define LOCK_TAKE_FROMISR(LockHandle) (void *)0
#define LOCK_GIVE_FROMISR(LockHandle) (void *)0
#define LOCK_ENTERCRI() (void *)0
#define LOCK_EXTICRI() (void *)0

#endif
/*
 * 更新索引
 * 主要负责更新索引并维护驱动实例，TX_UPINDEX负责Tx部分，RX_UPINDEX负责Rx部分
 */
#define TX_UPINDEX(Drv_Ptr)                                      \
    do                                                           \
    {                                                            \
        Drv_Ptr->Tx_Index = (Drv_Ptr->Tx_Index + 1) % TX_BUFCNT; \
        LOCK_ENTERCRI();                                         \
        Drv_Ptr->Tx_FreeBufCnt--;                                \
        LOCK_EXTICRI();                                          \
    } while (0)
#define RX_UPINDEX(Drv_Ptr)                                      \
    do                                                           \
    {                                                            \
        Drv_Ptr->Rx_Index = (Drv_Ptr->Rx_Index + 1) % RX_BUFCNT; \
    } while (0)

/* 错误码 */
typedef enum
{
    HAL_USART_FAIL = 0,           // 失败
    HAL_USART_OK = 1,             // 成功
    HAL_USART_LOCKTAKE_FAIL = -1, // 获取锁失败
    HAL_USART_TX_OVER = -2,       // 写 TX 缓存区超限
    HAL_USART_TX_NOFREE = -3,     // 无空闲 TX 缓存区
    HAL_USART_RX_INVADDR = -4,    // 传入的接收缓存区地址无效
    HAL_USART_RX_INVLEN = -5,     // 传入的接收缓存区长度无效
} USART_Err;

/* 串口队列消息 */
typedef struct
{
    uint32_t Start_Addr; // 起始地址
    uint16_t Data_Len;   // 数据长度
} USART_QMsg_t;

/* 串口DMA缓存 */
typedef struct
{
    uint8_t *Tx_Buf[TX_BUFCNT];     // 发送缓存区指针数组
    uint8_t *Rx_Buf[RX_BUFCNT];     // 接收缓存区指针数组
    volatile uint8_t Rx_Index;      // 接收缓存区索引，指向当前空闲的缓存区
    volatile uint8_t Tx_Index;      // 发送缓存区索引，指向当前空闲的缓存区
    volatile uint8_t Tx_FreeBufCnt; // 发送缓存区剩余空闲缓存区
#if CONFIG_Thread_Protection == 1
    Lock_TYPE Tx_DMA_Lock; // 发送DMA锁
    Lock_TYPE Tx_Lock;     // 发送锁
    Lock_TYPE Rx_Lock;     // 接收锁
#endif
} USART_Driver_t;

void Hal_USART_DrvInit(USART_Driver_t *Drv);
USART_Err Hal_USART_FilTxBuf(USART_Driver_t *Drv, uint8_t *SendData, uint16_t DataLen, USART_QMsg_t *Output_QMsg);
USART_Err Hal_USART_GetRxData(USART_Driver_t *Drv, USART_QMsg_t Input_QMsg, uint8_t *Rece);
void Hal_USART_RxProcISR(USART_Driver_t *Drv, uint16_t Data_Len, USART_QMsg_t *Output_QMsg);
void Hal_USART_TxProcISR(USART_Driver_t *Drv);
#endif