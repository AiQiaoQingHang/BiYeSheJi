#ifndef USER_NRF_COMM_PROTOCOL
#define USER_NRF_COMM_PROTOCOL

/**************************************************************************************************
 *                                          N R F 通信协议
 **************************************************************************************************
 * 注:
 *      (1)必须保证结构体没有字节填充
 */
/* 基础帧固定字段 */
#define NRF_FRAME_HEADER 0xAA // 帧头
/* 开关量定义 */
#define NRF_ENABLE 0x01  // 使能
#define NRF_DISABLE 0x00 // 失能
/* 功能码 */
#define NRF_FUN_REMOTECTRL 0x01    // 控制数据  【控制端>>飞控】
#define NRF_FUN_POSTURESTATUS 0x02 // 姿态状态  【飞控>>控制端】
#define NRF_FUN_FLIGHTSTATUS 0x03  // 飞行状态  【飞控>>控制端】
#define NRF_FUN_GPS 0x04           // GPS数据  【飞控>>控制端】
/* 基础帧偏移量 */
#define NRF_FUN_OF 1     // 功能码偏移
#define NRF_DATALEN_OF 2 // 数据长度偏移
#define NRF_PAYLOAD_OF 3 // 有效载荷偏移

/**************************************************************************************************
 *                                 N R F 通信协议通用部分
 *************************************************************************************************/
// 协议通用头部
typedef struct __attribute__((packed))
{
    uint8_t Header;
    uint8_t FunCode;
    uint8_t DataLen;
} NRF_FrameHeader_t;
bool USER_NRF_Check_DataVal(uint8_t *Data, uint16_t DataLen);          // 检查数据有效
uint16_t USER_NRF_Generate_CheckSum(uint8_t *StartAddr, uint16_t Len); // 生成校验和

#define NRF_FRAMEHEADER_LEN (sizeof(NRF_FrameHeader_t)) // 帧头长度
#define NRF_CHECKSUM_LEN (2)                            // 检验和长度

/**************************************************************************************************
 *                                          控 制 数 据
 *************************************************************************************************/
// 控制数据结构体
typedef struct __attribute__((packed))
{
    uint16_t Throttle; // 控制油门百分比，比例尺100
    int16_t Pitch;     // 控制俯仰角，比例尺100
    int16_t Roll;      // 控制翻滚角，比例尺100
} NRF_RemoteCtrlPayLoad_t;

uint16_t USER_NRF_Fil_RemoteCtrlMsg(uint8_t *Input, float Throttle, float Pitch, float Roll); // 填充控制数据结构体
uint16_t USER_NRF_GetRemoteCtrlData(uint8_t *Input, NRF_RemoteCtrlPayLoad_t *Output);         // 提取控制数据

#define NRF_REMOTECTRL_LEN (NRF_FRAMEHEADER_LEN + NRF_CHECKSUM_LEN + sizeof(NRF_RemoteCtrlPayLoad_t)) // 整个姿态数据包长度

/**************************************************************************************************
 *                                          姿 态 状 态
 *************************************************************************************************/
// 姿态状态结构体
typedef struct __attribute__((packed))
{
    int16_t Pitch; // 俯仰角，比例尺100
    int16_t Roll;  // 翻滚角，比例尺100
    int16_t Yaw;   // 偏航角，比例尺100
} NRF_PostureStatusPayLoad_t;

uint16_t USER_NRF_Fil_PostureStatusMsg(uint8_t *Input, float Pitch, float Roll, float Yaw); // 填充姿态数据结构体
uint16_t USER_NRF_GetPostureStatusData(uint8_t *Input, NRF_PostureStatusPayLoad_t *Output); // 提取姿态数据

#define NRF_POSTURESTATUS_LEN (NRF_FRAMEHEADER_LEN + NRF_CHECKSUM_LEN + sizeof(NRF_PostureStatusPayLoad_t)) // 整个姿态数据包长度

/**************************************************************************************************
 *                                          飞 行 状 态
 *************************************************************************************************/
// 飞行状态结构体
typedef struct __attribute__((packed))
{
    uint16_t Throttle;     // 当前油门百分比，比例尺100
    uint16_t LF_MotorDuty; // 左前电机占空比，比例尺100
    uint16_t LB_MotorDuty; // 左后电机占空比，比例尺100
    uint16_t RF_MotorDuty; // 右前电机占空比，比例尺100
    uint16_t RB_MotorDuty; // 右后电机占空比，比例尺100
    uint16_t Bat;           // 电池电压，比例尺100
} NRF_FlightStatusPayLoad_t;

uint16_t USER_NRF_Fil_FlightStatusMsg(uint8_t *Input, float Throttle, float LF_MotorDuty, float LB_MotorDuty,
                                      float RF_MotorDuty, float RB_MotorDuty, float Bat); // 填充飞行状态结构体
uint16_t USER_NRF_GetFlightStatusData(uint8_t *Input, NRF_FlightStatusPayLoad_t *Output); // 提取飞行状态

#define NRF_FLIGHTSTATUS_LEN (NRF_FRAMEHEADER_LEN + NRF_CHECKSUM_LEN + sizeof(NRF_FlightStatusPayLoad_t)) // 整个飞行状态包长度

/**************************************************************************************************
 *                                         G P S
 *************************************************************************************************/
// GPS结构体
typedef struct __attribute__((packed))
{
    uint32_t Latitude;  // 纬度，比例尺100000
    uint32_t Longitude; // 经度，比例尺100000
    uint8_t Nshemi;     // 南北半球(N/S)
    uint8_t Ewhemi;     // 东西半球(E/W)
} NRF_GPSPayLoad_t;

uint16_t USER_NRF_Fil_GPSMsg(uint8_t *Input, uint32_t Latitude, uint32_t Longitude, uint8_t Nshemi, uint8_t Ewhemi); // 填充GPS结构体
uint16_t USER_NRF_GetGPSData(uint8_t *Input, NRF_GPSPayLoad_t *Output);                                              // 提取GPS

#define NRF_GPS_LEN (NRF_FRAMEHEADER_LEN + NRF_CHECKSUM_LEN + sizeof(NRF_GPSPayLoad_t)) // 整个GPS包长度

#endif