/* 官方库及驱动函数 */
#include "stm32f4xx.h"
#include "Drv_icm42688.h"
#include "Drv_AK09911C.h"
/* 个人库函数 */
#include "USER_Sensor.h"
#include "Periph_Init.h"
#include "USER_Delay.h"

static bool IIC_GenerateStart(void);                      // 发送起始位
static bool IIC_SendAddr(uint8_t Addr, bool IS_Write);    // 发送设备地址
static bool IIC_SendData(uint8_t Data_Buf);               // 发送【1字节】数据
static bool IIC_ReceData(uint8_t *Buf, bool IS_NACK);     // 接收数据
static bool IIC_GenerateStop(void);                       // 发送停止位
static void ICM_IIC_Err_CallBack(ICM42688_Driver_t *Drv); // ICM 错误处理
static void AK_IIC_Err_CallBack(AK09911C_Driver_t *Drv);  // AK 错误处理
static void USER_ICM_DMA_Start(void);                     // 启动DMA
static void USER_ICM_Delay_ms(uint32_t Time_ms);          // 毫秒延迟

//  ICM42688_Driver_t ICM_Drv = {
//     .IIC_Generate_Start = IIC_GenerateStart,
//     .IIC_Generate_Stop = IIC_GenerateStop,
//     .IIC_Rece_Data = IIC_ReceData,
//     .IIC_Send_Data = IIC_SendData,
//     .IIC_Send_Dev_Addr = IIC_SendAddr,
//     .Delay_ms = USER_ICM_Delay_ms,
//     .Err_CallBack = ICM_IIC_Err_CallBack,
//     .DMA_Start = USER_ICM_DMA_Start,
//     .ICM_Para.ACCEL_Alone_Fil = 0.8f,
//     .ICM_Para.Fil_Power = 0.5f,
//     .ICM_Para.GYRO_Alone_Fil = 0.8f,
//     .ICM_Para.Ts = 0.005f,
//     .ICM_Value = 0,
//     .Dev_Addr = ICM_Addr,
// #if (DYNAMIC_COMPLEMENTARY_FILTER_ENABLE == 1) && (BASE_VECTOR_RATE_OF_CHANGE_DYNA_MODE_ENABLE == 1)
//     .ICM_Dyna_Para.Dyna_DeadZone_Ratio = 0.03f,
//     .ICM_Dyna_Para.Dyna_Alpha_Max = 0.8f,
//     .ICM_Dyna_Para.Dyna_Alpha_Min = 0.5f,
//     .ICM_Dyna_Para.Dyna_Static_Mag_Ref = 8192.0f,
//     .ICM_Dyna_Para.Dyna_Max_Accel_Ratio = 0.4f,
// #endif
// #if (DYNAMIC_COMPLEMENTARY_FILTER_ENABLE == 1) && (BASE_STD_DEV_DYNA_MODE_ENABLE == 1)
//     .ICM_Dyna_Para.Dyna_Alpha_Max = 0.95f,
//     .ICM_Dyna_Para.Dyna_Alpha_Min = 0.6f,
//     .ICM_Dyna_Para.Oldest_Index = 0,
//     .ICM_Dyna_Para.Std_Dev_Max = 2000.0f,
//     .ICM_Dyna_Para.Std_Dev_Min = 100.0f
// #endif
// }; // 二级传感器

//  AK09911C_Driver_t AK_Drv = {
//     .IIC_Generate_Start = IIC_GenerateStart,
//     .IIC_Generate_Stop = IIC_GenerateStop,
//     .IIC_Rece_Data = IIC_ReceData,
//     .IIC_Send_Data = IIC_SendData,
//     .IIC_Send_Dev_Addr = IIC_SendAddr,
//     .Delay_ms = USER_ICM_Delay_ms,
//     .Err_CallBack = AK_IIC_Err_CallBack,
//     .Dev_Addr = AK_Addr,
// }; // 二级传感器
AK09911C_Driver_t AK_Drv = {0};
ICM42688_Driver_t ICM_Drv = {0};
Sensor_Drive_t Sensor_Drv = {0}; // 顶层传感器

/**
 * @brief 初始化传感器
 *
 */
void USER_Sensor_Init(void)
{
    ICM_Drv.IIC_Generate_Start = IIC_GenerateStart;
    ICM_Drv.IIC_Generate_Stop = IIC_GenerateStop;
    ICM_Drv.IIC_Rece_Data = IIC_ReceData;
    ICM_Drv.IIC_Send_Data = IIC_SendData;
    ICM_Drv.IIC_Send_Dev_Addr = IIC_SendAddr;
    ICM_Drv.Delay_ms = USER_ICM_Delay_ms;
    ICM_Drv.Err_CallBack = ICM_IIC_Err_CallBack;
    ICM_Drv.DMA_Start = USER_ICM_DMA_Start;
    ICM_Drv.ICM_Para.ACCEL_Alone_Fil = 0.8f;
    ICM_Drv.ICM_Para.Fil_Power = 0.5f;
    ICM_Drv.ICM_Para.GYRO_Alone_Fil = 0.8f;
    ICM_Drv.ICM_Para.Ts = 0.005f;
    ICM_Drv.Dev_Addr = ICM_Addr;
#if (DYNAMIC_COMPLEMENTARY_FILTER_ENABLE == 1) && (BASE_VECTOR_RATE_OF_CHANGE_DYNA_MODE_ENABLE == 1)
    ICM_Drv.ICM_Dyna_Para.Dyna_DeadZone_Ratio = 0.03f,
    ICM_Drv.ICM_Dyna_Para.Dyna_Alpha_Max = 0.8f,
    ICM_Drv.ICM_Dyna_Para.Dyna_Alpha_Min = 0.5f,
    ICM_Drv.ICM_Dyna_Para.Dyna_Static_Mag_Ref = 8192.0f,
    ICM_Drv.ICM_Dyna_Para.Dyna_Max_Accel_Ratio = 0.4f,
#endif
#if (DYNAMIC_COMPLEMENTARY_FILTER_ENABLE == 1) && (BASE_STD_DEV_DYNA_MODE_ENABLE == 1)
    ICM_Drv.ICM_Dyna_Para.Dyna_Alpha_Max = 0.95f;
    ICM_Drv.ICM_Dyna_Para.Dyna_Alpha_Min = 0.2f;
    ICM_Drv.ICM_Dyna_Para.Oldest_Index = 0;
    ICM_Drv.ICM_Dyna_Para.Std_Dev_Max = 2000.0f;
    ICM_Drv.ICM_Dyna_Para.Std_Dev_Min = 100.0f;
#endif

    AK_Drv.IIC_Generate_Start = IIC_GenerateStart;
    AK_Drv.IIC_Generate_Stop = IIC_GenerateStop;
    AK_Drv.IIC_Rece_Data = IIC_ReceData;
    AK_Drv.IIC_Send_Data = IIC_SendData;
    AK_Drv.IIC_Send_Dev_Addr = IIC_SendAddr;
    AK_Drv.Delay_ms = USER_ICM_Delay_ms;
    AK_Drv.Err_CallBack = AK_IIC_Err_CallBack;
    AK_Drv.Dev_Addr = AK_Addr;

    SENSOR_DRV.ICM = &ICM_Drv;
    SENSOR_DRV.AK = &AK_Drv;
    ICM_DMA_Init(); // DMA地址需在一级传感器内地址有效才能确保绑定地址成功
    icm42688_Default_Init(SENSOR_DRV.ICM);
    AK09911C_Default_Init(SENSOR_DRV.AK, Con_4_Mode);
}

/**
 * @brief 微秒延迟
 *
 * @param Time_ms 时间
 */
static void USER_ICM_Delay_ms(uint32_t Time_ms)
{
    USER_Delay_ms(Time_ms);
}
/**
 * @brief ICM启动DMA传输
 *
 */
static void USER_ICM_DMA_Start(void)
{
    I2C_AcknowledgeConfig(ICM_USE_IIC, ENABLE);
    I2C_DMALastTransferCmd(ICM_USE_IIC, ENABLE);
    DMA_Cmd(ICM_DMA_USE, ENABLE);
}

/**
 * @brief  产生IIC起始位（实现驱动的Generate_Start函数指针）
 * @return true：成功；false：失败
 */
static bool IIC_GenerateStart(void)
{
    uint32_t timeout = 10000; // 超时计数（防止死等）
    // 发送起始位
    I2C_GenerateSTART(ICM_USE_IIC, ENABLE);
    // 等待起始位发送完成（EV5：SB=1）
    while (!I2C_CheckEvent(ICM_USE_IIC, I2C_EVENT_MASTER_MODE_SELECT))
    {
        if (--timeout == 0)
            return false; // 超时失败
    }
    return true;
}

/**
 * @brief IIC发送设备地址
 *
 * @param Addr 设备地址
 * @param IS_Write 是否为读方向
 * @return true 成功
 * @return false 失败
 */
static bool IIC_SendAddr(uint8_t Addr, bool IS_Write)
{
    uint32_t timeout = 300000; // 延长超时，避免误判
    I2C_Send7bitAddress(ICM_USE_IIC, Addr, (IS_Write) ? I2C_Direction_Transmitter : I2C_Direction_Receiver);
    while (!I2C_CheckEvent(ICM_USE_IIC, (IS_Write) ? I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED : I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED))
    {
        if (--timeout == 0)
        {
            I2C_GenerateSTOP(ICM_USE_IIC, ENABLE); // 发送停止位
            return false;
        }
    }
    return true;
}

/**
 * @brief IIC发送【1字节】数据
 *
 * @param Data_Buf 数据
 * @return true 成功
 * @return false 失败
 */
static bool IIC_SendData(uint8_t Data_Buf)
{
    uint32_t timeout = 100000; // 延长超时，避免误判
    I2C_SendData(ICM_USE_IIC, Data_Buf);
    // 发送普通数据（寄存器地址/数据），检测“数据发送完成”事件（EV8_2）
    while (!I2C_CheckEvent(ICM_USE_IIC, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
    {
        if (--timeout == 0)
        {
            I2C_GenerateSTOP(ICM_USE_IIC, ENABLE); // 发送停止位
            return false;
        }
    }
    return true;
}

/**
 * @brief  接收1字节数据（实现驱动的Rece_Data函数指针）
 * @param  ACK：true=发送NACK；false=发送ACK
 * @return true 成功
 * @return false 失败
 */
static bool IIC_ReceData(uint8_t *Buf, bool IS_NACK)
{
    uint32_t timeout = 10000;
    // 配置应答位（接收最后1字节时发送NACK）
    if (IS_NACK)
    {
        I2C_AcknowledgeConfig(ICM_USE_IIC, DISABLE); // NACK
    }
    else
    {
        I2C_AcknowledgeConfig(ICM_USE_IIC, ENABLE); // ACK
    }
    // 等待数据接收完成（EV7：RxNE=1）
    while (!I2C_CheckEvent(ICM_USE_IIC, I2C_EVENT_MASTER_BYTE_RECEIVED))
    {
        if (--timeout == 0)
            return false; // 超时返回无效值
    }
    // 读取数据
    *Buf = I2C_ReceiveData(ICM_USE_IIC);
    return true;
}

/**
 * @brief  产生IIC停止位（实现驱动的Generate_Stop函数指针）
 * @return true 成功
 * @return false 失败
 */
static bool IIC_GenerateStop(void)
{
    I2C_GenerateSTOP(ICM_USE_IIC, ENABLE);      // 发送停止位
    I2C_AcknowledgeConfig(ICM_USE_IIC, ENABLE); // 重新配置ACK信号，保证每次传输开始时都是ACK
    return true;
}

/**
 * @brief ICM_IIC错误回调函数
 *
 * @param Err 错误标志位
 */
static void ICM_IIC_Err_CallBack(ICM42688_Driver_t *Drv)
{
    /* 配置为推挽输出，强制拉高总线 */
    GPIOB->BSRRL = (1 << 6) | (1 << 7);
    GPIOB->MODER &= ~((0x3 << 12) | (0x3 << 14)); // 清除PB6（bit12-13）和PB7（bit14-15）
    GPIOB->MODER |= (0x1 << 12) | (0x1 << 14);    // PB6=通用输出（01），PB7=通用输出（01）
    // 配置为推挽输出（OTYPER位6和7=0）
    GPIOB->OTYPER &= ~((1 << 6) | (1 << 7)); // 清除两位，确保推挽
    // 延迟（确保总线稳定拉高）
    for (uint16_t i = 0; i < 500; i++)
    {
        __nop(); // 防止编译器优化
    }
    /* 恢复为复用开漏模式 */
    // 清除PB6和PB7的MODER位，配置为复用功能模式（10）
    GPIOB->MODER &= ~((0x3 << 12) | (0x3 << 14)); // 再次清除，避免残留
    GPIOB->MODER |= ((0x2 << 12) | (0x2 << 14));  // PB6=复用（10），PB7=复用（10）
    // 配置为开漏输出（OTYPER位6和7=1，符合IIC协议）
    GPIOB->OTYPER |= (1 << 6) | (1 << 7); // 开漏输出
    Drv->Err_Count++;
    Drv->Err_Flag = None_Err;
}

/**
 * @brief AK_IIC错误回调函数
 *
 * @param Err 错误标志位
 */
static void AK_IIC_Err_CallBack(AK09911C_Driver_t *Drv)
{
    /* 配置为推挽输出，强制拉高总线 */
    GPIOB->BSRRL = (1 << 6) | (1 << 7);
    GPIOB->MODER &= ~((0x3 << 12) | (0x3 << 14)); // 清除PB6（bit12-13）和PB7（bit14-15）
    GPIOB->MODER |= (0x1 << 12) | (0x1 << 14);    // PB6=通用输出（01），PB7=通用输出（01）
    // 配置为推挽输出（OTYPER位6和7=0）
    GPIOB->OTYPER &= ~((1 << 6) | (1 << 7)); // 清除两位，确保推挽
    // 延迟（确保总线稳定拉高）
    for (uint16_t i = 0; i < 500; i++)
    {
        __nop(); // 防止编译器优化
    }
    /* 恢复为复用开漏模式 */
    // 清除PB6和PB7的MODER位，配置为复用功能模式（10）
    GPIOB->MODER &= ~((0x3 << 12) | (0x3 << 14)); // 再次清除，避免残留
    GPIOB->MODER |= ((0x2 << 12) | (0x2 << 14));  // PB6=复用（10），PB7=复用（10）
    // 配置为开漏输出（OTYPER位6和7=1，符合IIC协议）
    GPIOB->OTYPER |= (1 << 6) | (1 << 7); // 开漏输出
    Drv->Err_Count++;
    Drv->Err_Flag = None_Err;
}