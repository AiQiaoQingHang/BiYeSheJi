/* 官方库及驱动函数 */
#include "stm32f4xx.h"
#include "NRF24L01_Drv.h"
#include <string.h>
/* FreeRTOS库函数 */
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
/* 个人库函数 */
#include "NRF24L01_USER.h"
#include "Delay_USER.h"
#include "Periph_Init.h"
#include "Sensor_USER.h"
#include "Task_USER.h"

static void USER_NRF_W_CE(GPIO_Status Status);
static void USER_NRF_W_CS(GPIO_Status Status);
static uint8_t USER_NRF_Swap_Byte(uint8_t Data);
static void USER_NRF_Delay_us(uint32_t Time_us);

NRF24L01_Driver_t NRF_Drv = {
    .Delay_us = USER_NRF_Delay_us,
    .NRF24L01_W_CE = USER_NRF_W_CE,
    .NRF24L01_W_CS = USER_NRF_W_CS,
    .SPI_SwapByte_MODE0 = USER_NRF_Swap_Byte,
};

/**
 * @brief 初始化NRF芯片
 *
 */
void USER_NRF_Init(void)
{
    NRF24L01_EnterStandby_1(&NRF_DRV);
    NRF24L01_SyncStruct_All(&NRF_DRV);

    NRF24L01_EN_Interrupt(&NRF_DRV, MASK_RX_DR, NRF24L01_ENABLE);   // 接收数据中断使能
    NRF24L01_EN_Interrupt(&NRF_DRV, MASK_MAX_RT, NRF24L01_DISABLE); // 最大重传中断失能
    NRF24L01_EN_Interrupt(&NRF_DRV, MASK_TX_DS, NRF24L01_DISABLE);  // 发送数据中断失能
    NRF24L01_ClearITFLAG(&NRF_DRV,RX_DR);

    NRF24L01_Set_CRCByte(&NRF_DRV, CRC_2_byte);                     // 8位CRC
    NRF24L01_SetAir_Data_Rate(&NRF_DRV, RF_DR_2Mbps);               // 速率2M
    NRF24L01_PA_Control(&NRF_DRV, RF_PWR_0dBm);                     // 发送功率
    NRF24L01_SetFrequencyMHz(&NRF_DRV, 2400);                       // 频道

    NRF24L01_Set_Addr_Width(&NRF_DRV, Address_Width_5);             // 地址长度
    uint8_t Tx_Rx_Addr[5] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    NRF24L01_Set_TxAddr(&NRF_DRV, Tx_Rx_Addr, 5);
    NRF24L01_Set_RxAddr(&NRF_DRV, RX_ADDR_P0, Tx_Rx_Addr, 5);

    NRF24L01_EN_RxAddr(&NRF_DRV,ERX_P0,NRF24L01_ENABLE);
    NRF24L01_Set_RxNum(&NRF_DRV, RX_PW_P0, NRF_DATA_SIZE_BYTE);
    NRF24L01_EN_AutoACK(&NRF_DRV,EN_AA_P0,NRF24L01_ENABLE);
    NRF24L01_EN_DPL(&NRF_DRV,EN_DPL_P0,NRF24L01_ENABLE);

    NRF24L01_EN_FEATURE(&NRF_DRV,EN_ACK_PAY_ENABLE,NRF24L01_ENABLE);
    NRF24L01_EN_FEATURE(&NRF_DRV,EN_DPL_ENABLE,NRF24L01_ENABLE);

    NRF24L01_ClearFIFORx(&NRF_DRV); // 清空三级RXFIFO
    NRF24L01_ClearFIFOTx(&NRF_DRV); // 清空三级TXFIFO
    NRF24L01_EnterRx(&NRF_DRV);     // 进入接收模式
}

/**
 * @brief 写CE
 *
 * @param Status CE状态
 */
static void USER_NRF_W_CE(GPIO_Status Status)
{
    GPIO_WriteBit(GPIOE, GPIO_Pin_2, (BitAction)Status);
}

/**
 * @brief 写CS
 *
 * @param Status CS状态
 */
static void USER_NRF_W_CS(GPIO_Status Status)
{
    GPIO_WriteBit(GPIOE, GPIO_Pin_3, (BitAction)Status);
}

/**
 * @brief SPI交换单字节
 *
 * @param Data 发生的数据
 * @return uint8_t 接收的数据
 */
static uint8_t USER_NRF_Swap_Byte(uint8_t Data)
{
    uint16_t Timeout = 3000;
    SPI_I2S_SendData(NRF_USE_SPI, (uint16_t)Data);
    while (SPI_I2S_GetFlagStatus(NRF_USE_SPI, SPI_I2S_FLAG_TXE) == RESET) // 等待发送缓冲区空
    {
        Timeout--;
        if (!Timeout)
        {
            return 0xFF;
        }
    }
    Timeout = 3000;
    while (SPI_I2S_GetFlagStatus(NRF_USE_SPI, SPI_I2S_FLAG_BSY) == SET) // 等待传输完成
    {
        Timeout--;
        if (!Timeout)
        {
            return 0xFF;
        }
    }
    return SPI_I2S_ReceiveData(NRF_USE_SPI);
}

/**
 * @brief 微秒延迟
 *
 * @param Time_us 时间
 */
static void USER_NRF_Delay_us(uint32_t Time_us)
{
    USER_Delay_us(Time_us);
}