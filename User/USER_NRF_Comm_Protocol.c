/* 官方库及驱动函数 */
#include "stdbool.h"
#include "stdint.h"
#include "string.h"
/* 个人库函数 */
#include "USER_NRF_Comm_Protocol.h"

/**
 * @brief 检查NRF数据包有效性（帧头、校验和）
 *
 * @param Data 整包数据指针
 * @param DataLen 整包数据长度
 * @return true 校验成功
 * @return false 校验失败
 */
bool USER_NRF_Check_DataVal(uint8_t *Data, uint16_t DataLen)
{
    /* 帧头校验 */
    if (Data[0] != NRF_FRAME_HEADER)
        return false;
    /* 计算校验和长度 = 功能码 + 数据长度 + 有效载荷 */
    uint16_t CheckSumLen = DataLen - 3; // 整包长度 - 帧头(1) - 校验和(2)
    uint16_t MsgSum = (Data[DataLen - 1] << 8) | Data[DataLen - 2];
    uint16_t ActSum = 0;
    for (uint16_t i = 0; i < CheckSumLen; i++)
    {
        ActSum += Data[NRF_FUN_OF + i];
    }
    return (ActSum == MsgSum) ? true : false;
}

/**
 * @brief 生成校验和（对指定起始地址的连续字节求和）
 *
 * @param StartAddr 起始地址
 * @param Len 长度
 * @return uint16_t 校验和
 */
uint16_t USER_NRF_Generate_CheckSum(uint8_t *StartAddr, uint16_t Len)
{
    uint16_t Check_Sum = 0;
    for (uint16_t i = 0; i < Len; i++)
    {
        Check_Sum += StartAddr[i];
    }
    return Check_Sum;
}

/**************************************************************************************************
 *                                          控 制 数 据
 *************************************************************************************************/

/**
 * @brief 填充控制数据包（飞控接收控制端数据）
 *
 * @param Input 数据缓存区指针
 * @param Throttle 油门值（比例尺100）
 * @param Pitch 俯仰角（比例尺100）
 * @param Roll 翻滚角（比例尺100）
 * @return uint16_t 整包数据长度
 */
uint16_t USER_NRF_Fil_RemoteCtrlMsg(uint8_t *Input, float Throttle, float Pitch, float Roll)
{
    NRF_FrameHeader_t *Header = (NRF_FrameHeader_t *)Input;
    NRF_RemoteCtrlPayLoad_t *PayLoad = (NRF_RemoteCtrlPayLoad_t *)(Input + sizeof(NRF_FrameHeader_t));
    uint16_t Check_Sum = 0;

    Header->Header = NRF_FRAME_HEADER;
    Header->FunCode = NRF_FUN_REMOTECTRL;
    Header->DataLen = sizeof(NRF_RemoteCtrlPayLoad_t);

    PayLoad->Throttle = (uint16_t)(Throttle * 100.0f);
    PayLoad->Pitch = (int16_t)(Pitch * 100.0f);
    PayLoad->Roll = (int16_t)(Roll * 100.0f);

    /* 计算校验和：功能码 + 数据长度 + 有效载荷 */
    Check_Sum = USER_NRF_Generate_CheckSum(&Input[NRF_FUN_OF], Header->DataLen + 2);

    /* 填充校验和（小端模式：低字节在前） */
    uint8_t *Check_Sum_ptr = Input + sizeof(NRF_FrameHeader_t) + Header->DataLen;
    Check_Sum_ptr[0] = (uint8_t)(Check_Sum & 0xFF);
    Check_Sum_ptr[1] = (uint8_t)(Check_Sum >> 8);

    return NRF_REMOTECTRL_LEN;
}

/**
 * @brief 提取控制数据（飞控接收端使用）
 *
 * @param Input 数据包指针
 * @param Output 提取结果存放结构体
 * @return uint16_t 整包数据长度
 */
uint16_t USER_NRF_GetRemoteCtrlData(uint8_t *Input, NRF_RemoteCtrlPayLoad_t *Output)
{
    NRF_RemoteCtrlPayLoad_t *PayLoad = (NRF_RemoteCtrlPayLoad_t *)(Input + sizeof(NRF_FrameHeader_t));
    memcpy((uint8_t *)Output, (uint8_t *)PayLoad, sizeof(NRF_RemoteCtrlPayLoad_t));
    return NRF_REMOTECTRL_LEN;
}

/**************************************************************************************************
 *                                          姿 态 状 态
 *************************************************************************************************/

/**
 * @brief 填充姿态状态包（飞控发送给控制端）
 *
 * @param Input 数据缓存区指针
 * @param Pitch 俯仰角（比例尺100）
 * @param Roll 翻滚角（比例尺100）
 * @param Yaw 偏航角（比例尺100）
 * @return uint16_t 整包数据长度
 */
uint16_t USER_NRF_Fil_PostureStatusMsg(uint8_t *Input, float Pitch, float Roll, float Yaw)
{
    NRF_FrameHeader_t *Header = (NRF_FrameHeader_t *)Input;
    NRF_PostureStatusPayLoad_t *PayLoad = (NRF_PostureStatusPayLoad_t *)(Input + sizeof(NRF_FrameHeader_t));
    uint16_t Check_Sum = 0;

    Header->Header = NRF_FRAME_HEADER;
    Header->FunCode = NRF_FUN_POSTURESTATUS;
    Header->DataLen = sizeof(NRF_PostureStatusPayLoad_t);

    PayLoad->Pitch = (int16_t)(Pitch * 100.0f);
    PayLoad->Roll  = (int16_t)(Roll * 100.0f);
    PayLoad->Yaw   = (int16_t)(Yaw * 100.0f);

    Check_Sum = USER_NRF_Generate_CheckSum(&Input[NRF_FUN_OF], Header->DataLen + 2);

    uint8_t *Check_Sum_ptr = Input + sizeof(NRF_FrameHeader_t) + Header->DataLen;
    Check_Sum_ptr[0] = (uint8_t)(Check_Sum & 0xFF);
    Check_Sum_ptr[1] = (uint8_t)(Check_Sum >> 8);

    return NRF_POSTURESTATUS_LEN;
}

/**
 * @brief 提取姿态状态（控制端使用）
 *
 * @param Input 数据包指针
 * @param Output 提取结果存放结构体
 * @return uint16_t 整包数据长度
 */
uint16_t USER_NRF_GetPostureStatusData(uint8_t *Input, NRF_PostureStatusPayLoad_t *Output)
{
    NRF_PostureStatusPayLoad_t *PayLoad = (NRF_PostureStatusPayLoad_t *)(Input + sizeof(NRF_FrameHeader_t));
    memcpy((uint8_t *)Output, (uint8_t *)PayLoad, sizeof(NRF_PostureStatusPayLoad_t));
    return NRF_POSTURESTATUS_LEN;
}

/**************************************************************************************************
 *                                          飞 行 状 态
 *************************************************************************************************/

/**
 * @brief 填充飞行状态包（飞控发送给控制端）
 *
 * @param Input 数据缓存区指针
 * @param Throttle 当前油门百分比（比例尺100）
 * @param LF_MotorDuty 左前电机占空比（比例尺100）
 * @param LB_MotorDuty 左后电机占空比（比例尺100）
 * @param RF_MotorDuty 右前电机占空比（比例尺100）
 * @param RB_MotorDuty 右后电机占空比（比例尺100）
 * @param Bat 电池电压（比例尺100）
 * @return uint16_t 整包数据长度
 */
uint16_t USER_NRF_Fil_FlightStatusMsg(uint8_t *Input, float Throttle, float LF_MotorDuty, float LB_MotorDuty,
                                      float RF_MotorDuty, float RB_MotorDuty, float Bat)
{
    NRF_FrameHeader_t *Header = (NRF_FrameHeader_t *)Input;
    NRF_FlightStatusPayLoad_t *PayLoad = (NRF_FlightStatusPayLoad_t *)(Input + sizeof(NRF_FrameHeader_t));
    uint16_t Check_Sum = 0;

    Header->Header = NRF_FRAME_HEADER;
    Header->FunCode = NRF_FUN_FLIGHTSTATUS;
    Header->DataLen = sizeof(NRF_FlightStatusPayLoad_t);

    PayLoad->Throttle     = (uint16_t)(Throttle * 100.0f);
    PayLoad->LF_MotorDuty = (uint16_t)(LF_MotorDuty * 100.0f);
    PayLoad->LB_MotorDuty = (uint16_t)(LB_MotorDuty * 100.0f);
    PayLoad->RF_MotorDuty = (uint16_t)(RF_MotorDuty * 100.0f);
    PayLoad->RB_MotorDuty = (uint16_t)(RB_MotorDuty * 100.0f);
    PayLoad->Bat          = (uint16_t)(Bat * 100.0f);

    Check_Sum = USER_NRF_Generate_CheckSum(&Input[NRF_FUN_OF], Header->DataLen + 2);

    uint8_t *Check_Sum_ptr = Input + sizeof(NRF_FrameHeader_t) + Header->DataLen;
    Check_Sum_ptr[0] = (uint8_t)(Check_Sum & 0xFF);
    Check_Sum_ptr[1] = (uint8_t)(Check_Sum >> 8);

    return NRF_FLIGHTSTATUS_LEN;
}

/**
 * @brief 提取飞行状态（控制端使用）
 *
 * @param Input 数据包指针
 * @param Output 提取结果存放结构体
 * @return uint16_t 整包数据长度
 */
uint16_t USER_NRF_GetFlightStatusData(uint8_t *Input, NRF_FlightStatusPayLoad_t *Output)
{
    NRF_FlightStatusPayLoad_t *PayLoad = (NRF_FlightStatusPayLoad_t *)(Input + sizeof(NRF_FrameHeader_t));
    memcpy((uint8_t *)Output, (uint8_t *)PayLoad, sizeof(NRF_FlightStatusPayLoad_t));
    return NRF_FLIGHTSTATUS_LEN;
}

/**************************************************************************************************
 *                                         G P S
 *************************************************************************************************/

/**
 * @brief 填充GPS数据包（飞控发送给控制端）
 *
 * @param Input 数据缓存区指针
 * @param Latitude 纬度（比例尺100000）
 * @param Longitude 经度（比例尺100000）
 * @param Nshemi 南北半球(N/S)
 * @param Ewhemi 东西半球(E/W)
 * @return uint16_t 整包数据长度
 */
uint16_t USER_NRF_Fil_GPSMsg(uint8_t *Input, uint32_t Latitude, uint32_t Longitude, uint8_t Nshemi, uint8_t Ewhemi)
{
    NRF_FrameHeader_t *Header = (NRF_FrameHeader_t *)Input;
    NRF_GPSPayLoad_t *PayLoad = (NRF_GPSPayLoad_t *)(Input + sizeof(NRF_FrameHeader_t));
    uint16_t Check_Sum = 0;

    Header->Header = NRF_FRAME_HEADER;
    Header->FunCode = NRF_FUN_GPS;
    Header->DataLen = sizeof(NRF_GPSPayLoad_t);

    PayLoad->Latitude  = Latitude;
    PayLoad->Longitude = Longitude;
    PayLoad->Nshemi    = Nshemi;
    PayLoad->Ewhemi    = Ewhemi;

    Check_Sum = USER_NRF_Generate_CheckSum(&Input[NRF_FUN_OF], Header->DataLen + 2);

    uint8_t *Check_Sum_ptr = Input + sizeof(NRF_FrameHeader_t) + Header->DataLen;
    Check_Sum_ptr[0] = (uint8_t)(Check_Sum & 0xFF);
    Check_Sum_ptr[1] = (uint8_t)(Check_Sum >> 8);

    return NRF_GPS_LEN;
}

/**
 * @brief 提取GPS数据（控制端使用）
 *
 * @param Input 数据包指针
 * @param Output 提取结果存放结构体
 * @return uint16_t 整包数据长度
 */
uint16_t USER_NRF_GetGPSData(uint8_t *Input, NRF_GPSPayLoad_t *Output)
{
    NRF_GPSPayLoad_t *PayLoad = (NRF_GPSPayLoad_t *)(Input + sizeof(NRF_FrameHeader_t));
    memcpy((uint8_t *)Output, (uint8_t *)PayLoad, sizeof(NRF_GPSPayLoad_t));
    return NRF_GPS_LEN;
}