#ifndef __DRV_IICBUS_H
#define __DRV_IICBUS_H

#include <stdbool.h>
#include <stdint.h>
#include "FreeRTOS.h"
#include "semphr.h"

#define RTOS_SUPPORT 1 // RTOS下需要总线锁

/* 错误检查 */
// 注意：这里的宏依赖于展开，传感器实例展开后必须是Driver
#define IIC_ERR_CHECK(Command, IIC_Err)                       \
    do                                                        \
    {                                                         \
        if (!(Command))                                       \
        {                                                     \
            Driver->IICBus->Err_Flag = (IIC_Err);             \
            Driver->IICBus->IIC_Generate_Stop();              \
            if (Driver->IICBus->Err_CallBack)                 \
            {                                                 \
                Driver->IICBus->Err_CallBack(Driver->IICBus); \
            }                                                 \
            return false;                                     \
        }                                                     \
    } while (0)

/* IIC错误枚举 */
typedef enum
{
    None_Err,              // 没有错误
    Generate_Start_Err,    // 起始位产生错误
    RE_Generate_Start_Err, // 重复发送起始位错误
    Send_Dev_Addr_Err,     // 设备地址发送错误
    RE_Send_Dev_Addr_Err,  // 第二次寻址错误
    Send_Reg_Addr_Err,     // 寄存器地址发送错误
    Send_Data_Err,         // 发送数据错误
    Rece_Data_Err,         // 接收数据错误
    Generate_Stop_Err,     // 停止位产生错误
} IIC_Err_Flag;
#if RTOS_SUPPORT == 1
/* IIC总线锁 */
typedef void *IICBusLock_t;
#endif

struct Drv_IICBus;
typedef struct Drv_IICBus Drv_IICBus_t;
struct Drv_IICBus
{
    IIC_Err_Flag Err_Flag; // 错误标志位
    uint16_t Err_Count;    // 错误计数
#if RTOS_SUPPORT == 1
    IICBusLock_t BusLock; // IIC总线锁
#endif
    /* 原子时序 */
    bool (*IIC_Generate_Start)(void);                       // 产生起始条件
    bool (*IIC_Send_Dev_Addr)(uint8_t Addr, bool IS_Write); // 发送设备地址
    bool (*IIC_Send_Data)(uint8_t Send_Data);               // 发送一字节数据
    bool (*IIC_Rece_Data)(uint8_t *Rece_Buf, bool IS_NACK); // 接收一字节数据
    bool (*IIC_Generate_Stop)(void);                        // 产生停止位
    void (*DMA_Start)(void);                                // DMA传输开始
    void (*Err_CallBack)(Drv_IICBus_t *Drv_IICBus);         // 错误回调函数
};

#endif