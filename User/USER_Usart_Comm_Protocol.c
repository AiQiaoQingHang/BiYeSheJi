/* 官方库及驱动函数 */
#include "stdbool.h"
#include "stdint.h"
#include "string.h"
/* FreeRTOS库函数 */
#include "FreeRTOS.h"
#include "semphr.h"
/* 个人库函数 */
#include "USER_Usart_Comm_Protocol.h"

/**
 * @brief 检查串口数据检验和
 *
 * @param Data 整包数据指针
 * @param DataLen 整包数据长度
 * @return true 校验成功
 * @return false 校验失败
 */
bool USER_Check_DataVal(uint8_t *Data, uint16_t DataLen)
{
    /* 帧头校验 */
    if ((Data[0] != U_FRAME_HEADER1) || (Data[1] != U_FRAME_HEADER2))
        return false;
    /* 校验和 */
    uint16_t CheckSumLen = DataLen - 4; // 校验长度 = 整包长度 - 包头(2字节) - 校验和(2字节)
    uint16_t MsgSum = (Data[DataLen - 1] << 8) | Data[DataLen - 2];
    uint16_t ActSum = 0;
    for (uint16_t i = 0; i < CheckSumLen; i++)
    {
        ActSum += Data[U_FUN_OF + i];
    }
    return (ActSum == MsgSum) ? true : false;
}

/**
 * @brief 生成校验和
 *
 * @param StartAddr 起始地址
 * @param Len 长度
 * @return uint16_t 校验和
 */
uint16_t USER_Generate_CheckSum(uint8_t *StartAddr, uint16_t Len)
{
    uint16_t Check_Sum = 0;
    for (uint16_t i = 0; i < Len; i++)
    {
        Check_Sum += StartAddr[i];
    }
    return Check_Sum;
}

/**
 * @brief 填充心跳包【STM32 -> ESP32】
 *
 * @param Input 数据缓存区指针
 * @param Pitch 俯仰角
 * @param Roll 翻滚角
 * @param Yaw 偏航角
 * @param Bat 电池电压
 * @return uint16_t 整包数据长度
 */
uint16_t USER_S2E_Fil_HeartBeatMsg(uint8_t *Input,uint32_t TickCount, float Pitch, float Roll, float Yaw, uint8_t Bat)
{
    FrameHeader_t *Header = (FrameHeader_t *)Input;
    S2E_HeartBeatPayLoad_t *PayLoad = (S2E_HeartBeatPayLoad_t *)(Input + sizeof(FrameHeader_t));
    uint16_t Check_Sum = 0;
    Header->Header1 = U_FRAME_HEADER1;
    Header->Header2 = U_FRAME_HEADER2;
    Header->FunCode = U_FUN_HEARTBEAT;
    Header->DataLen = sizeof(S2E_HeartBeatPayLoad_t);

    PayLoad->TickCount = TickCount;
    PayLoad->Pitch = (int16_t)(Pitch * 100.0f);
    PayLoad->Roll = (int16_t)(Roll * 100.0f);
    PayLoad->Yaw = (int16_t)(Yaw * 100.0f);
    PayLoad->Bat = Bat;

    Check_Sum = USER_Generate_CheckSum((uint8_t *)&Input[U_FUN_OF], U_S2E_HEARTBEAT_LEN - 4);

    uint8_t *Check_Sum_ptr = Input + sizeof(FrameHeader_t) + Header->DataLen;
    Check_Sum_ptr[1] = (uint8_t)(Check_Sum >> 8);   // 高8位
    Check_Sum_ptr[0] = (uint8_t)(Check_Sum & 0xFF); // 低8位
    return U_S2E_HEARTBEAT_LEN;
}

/**
 * @brief 提取心跳包【STM32 -> ESP32】
 *
 * @param Input 输入缓存
 * @param Output 输出缓存
 * @return uint16_t 整包数据长度
 */
uint16_t USER_S2E_GetHeartBeatData(uint8_t *Input, S2E_HeartBeatPayLoad_t *Output)
{
    S2E_HeartBeatPayLoad_t *PayLoad = (S2E_HeartBeatPayLoad_t *)(Input + sizeof(FrameHeader_t));
    memcpy((uint8_t *)Output, (uint8_t *)PayLoad, sizeof(S2E_HeartBeatPayLoad_t));
    return U_S2E_HEARTBEAT_LEN;
}

/**
 * @brief 填充心跳包【ESP32 -> STM32】
 *
 * @param Input 数据缓存区指针
 * @param TickCount 时间戳
 * @param StreamStatus 数据推流状态
 * @return uint16_t 整包数据长度
 */
uint16_t USER_E2S_Fil_HeartBeatMsg(uint8_t *Input, uint32_t TickCount, uint8_t StreamStatus)
{
    FrameHeader_t *Header = (FrameHeader_t *)Input;
    E2S_HeartBeatPayLoad_t *PayLoad = (E2S_HeartBeatPayLoad_t *)(Input + sizeof(FrameHeader_t));
    uint16_t Check_Sum = 0;
    Header->Header1 = U_FRAME_HEADER1;
    Header->Header2 = U_FRAME_HEADER2;
    Header->FunCode = U_FUN_HEARTBEAT;
    Header->DataLen = sizeof(E2S_HeartBeatPayLoad_t);

    PayLoad->TickCount = TickCount;
    PayLoad->StreamStatus = StreamStatus;

    Check_Sum = USER_Generate_CheckSum((uint8_t *)&Input[U_FUN_OF],U_E2S_HEARTBEAT_LEN - 4);

    uint8_t *Check_Sum_ptr = Input + sizeof(FrameHeader_t) + Header->DataLen;
    Check_Sum_ptr[1] = (uint8_t)(Check_Sum >> 8);   // 高8位
    Check_Sum_ptr[0] = (uint8_t)(Check_Sum & 0xFF); // 低8位
    return U_E2S_HEARTBEAT_LEN;
}

/**
 * @brief 提取心跳包【ESP32 -> STM32】
 *
 * @param Input 数据包数组
 * @param Output 提取数据结构体
 * @return uint16_t 整包数据长度
 */
uint16_t USER_E2S_GetHeartBeatData(uint8_t *Input, E2S_HeartBeatPayLoad_t *Output)
{
    E2S_HeartBeatPayLoad_t *PayLoad = (E2S_HeartBeatPayLoad_t *)(Input + sizeof(FrameHeader_t));
    memcpy((uint8_t *)Output, (uint8_t *)PayLoad, sizeof(E2S_HeartBeatPayLoad_t));
    return U_E2S_HEARTBEAT_LEN;
}

/**
 * @brief 填充GPS数据【ESP32 -> STM32】
 * 
 * @param Input 数据缓存区指针
 * @param Latitude 纬度，比例尺100000
 * @param Longitude 经度，比例尺100000
 * @param Magnetic_Variation 磁偏角，比例尺100
 * @param Speed_Kmh 地面速度，单位Km/h，比例尺100
 * @param Nshemi 南北半球(N/S)
 * @param Ewhemi 东西半球(E/W)
 * @param Magnetic_Dir 磁偏角方向(E/W)
 * @return uint16_t 整包数据长度
 */
uint16_t USER_E2S_Fil_GPSMsg(uint8_t *Input, uint32_t Latitude, uint32_t Longitude, uint32_t Magnetic_Variation,
                             uint32_t Speed_Kmh, uint8_t Nshemi, uint8_t Ewhemi, uint8_t Magnetic_Dir)
{
    FrameHeader_t *Header = (FrameHeader_t *)Input;
    E2S_GPSPayLoad_t *PayLoad = (E2S_GPSPayLoad_t *)(Input + sizeof(FrameHeader_t));
    uint16_t Check_Sum = 0;
    Header->Header1 = U_FRAME_HEADER1;
    Header->Header2 = U_FRAME_HEADER2;
    Header->FunCode = U_FUN_GPS;
    Header->DataLen = sizeof(E2S_GPSPayLoad_t);

    PayLoad->Latitude = Latitude;
    PayLoad->Longitude = Longitude;
    PayLoad->Magnetic_Variation = Magnetic_Variation;
    PayLoad->Speed_Kmh = Speed_Kmh;
    PayLoad->Nshemi = Nshemi;
    PayLoad->Ewhemi = Ewhemi;
    PayLoad->Magnetic_Dir = Magnetic_Dir;

    Check_Sum = USER_Generate_CheckSum((uint8_t *)&Input[U_FUN_OF], U_E2S_GPSDATA_LEN - 4);

    uint8_t *Check_Sum_ptr = Input + sizeof(FrameHeader_t) + Header->DataLen;
    Check_Sum_ptr[1] = (uint8_t)(Check_Sum >> 8);   // 高8位
    Check_Sum_ptr[0] = (uint8_t)(Check_Sum & 0xFF); // 低8位
    return U_E2S_GPSDATA_LEN;
}
/**
 * @brief 提取GPS包【ESP32 -> STM32】
 *
 * @param Input 数据包数组
 * @param Output 提取数据结构体
 * @return uint16_t 整包数据长度
 */
uint16_t USER_E2S_GetGPSData(uint8_t *Input, E2S_GPSPayLoad_t *Output)
{
    E2S_GPSPayLoad_t *PayLoad = (E2S_GPSPayLoad_t *)(Input + sizeof(FrameHeader_t));
    memcpy((uint8_t *)Output, (uint8_t *)PayLoad, sizeof(E2S_GPSPayLoad_t));
    return U_E2S_GPSDATA_LEN;
}