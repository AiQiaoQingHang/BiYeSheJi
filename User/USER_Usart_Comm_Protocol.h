#ifndef USER_USART_COMM_PROTOCOL
#define USER_USART_COMM_PROTOCOL

/**************************************************************************************************
 *                                STM32 <-> ESP32 串口通信协议
 **************************************************************************************************
 * 注:
 *      (1)必须保证结构体没有字节填充
 */
/* 基础帧固定字段 */
#define U_FRAME_HEADER1 0xAA // 帧头 1
#define U_FRAME_HEADER2 0x55 // 帧头 2
/* 开关量定义 */
#define U_ENABLE 0x01  // 使能
#define U_DISABLE 0x00 // 失能
/* 功能码 */
#define U_FUN_HEARTBEAT 0x01 // 心跳包(ESP32 <-> STM32)
#define U_FUN_GPS 0x02       // GPS数据(ESP32 -> STM32)
/* 基础帧偏移量 */
#define U_FUN_OF 2     // 功能码偏移
#define U_DATALEN_OF 3 // 数据长度偏移
#define U_PAYLOAD_OF 5 // 有效载荷偏移

/**************************************************************************************************
 *                                 串口通信协议通用部分
 *************************************************************************************************/
// 协议通用头部
typedef struct __attribute__((packed))
{
    uint8_t Header1;
    uint8_t Header2;
    uint8_t FunCode;
    uint16_t DataLen;
} FrameHeader_t;
bool USER_Check_DataVal(uint8_t *Data, uint16_t DataLen);          // 检查数据有效
uint16_t USER_Generate_CheckSum(uint8_t *StartAddr, uint16_t Len); // 生成校验和

#define U_FRAMEHEADER_LEN (sizeof(FrameHeader_t))                  // 帧头长度
#define U_CHECKSUM_LEN (2)                                         // 检验和长度

/**************************************************************************************************
 *                                 STM32 -> ESP32 心跳包
 *************************************************************************************************/
// STM >> ESP 心跳包有效载荷
typedef struct __attribute__((packed))
{
    uint32_t TickCount; // 时间戳
    int16_t Pitch;      // 俯仰角，比例尺100
    int16_t Roll;       // 翻滚角，比例尺100
    int16_t Yaw;        // 偏航角，比例尺100
    uint8_t Bat;        // 电池电量，比例尺100
} S2E_HeartBeatPayLoad_t;

uint16_t USER_S2E_Fil_HeartBeatMsg(uint8_t *Input, uint32_t TickCount, float Pitch, float Roll, float Yaw, uint8_t Bat); // 填充STM32心跳包
uint16_t USER_S2E_GetHeartBeatData(uint8_t *Input, S2E_HeartBeatPayLoad_t *Output);                                      // 提取心跳包数据

#define U_S2E_HEARTBEAT_LEN (U_FRAMEHEADER_LEN + U_CHECKSUM_LEN + sizeof(S2E_HeartBeatPayLoad_t)) // STM32 -> ESP32 整个心跳包长度

/**************************************************************************************************
 *                                 ESP32 -> STM32 心跳包
 *************************************************************************************************/
// ESP >> STM 心跳包有效载荷
typedef struct __attribute__((packed))
{
    uint32_t TickCount;   // 时间戳
    uint8_t StreamStatus; // 推流状态
} E2S_HeartBeatPayLoad_t;

uint16_t USER_E2S_Fil_HeartBeatMsg(uint8_t *Input, uint32_t TickCount, uint8_t StreamStatus); // 填充ESP32心跳包
uint16_t USER_E2S_GetHeartBeatData(uint8_t *Input, E2S_HeartBeatPayLoad_t *Output);           // 提取心跳包数据

#define U_E2S_HEARTBEAT_LEN (U_FRAMEHEADER_LEN + U_CHECKSUM_LEN + sizeof(E2S_HeartBeatPayLoad_t)) // ESP32 -> STM32 整个心跳包长度

/**************************************************************************************************
 *                                 ESP32 -> STM32 GPS包
 *************************************************************************************************/
// STM << ESP GPS数据有效载荷
typedef struct __attribute__((packed))
{
    uint32_t Latitude;           // 纬度，比例尺100000
    uint32_t Longitude;          // 经度，比例尺100000
    uint32_t Magnetic_Variation; // 磁偏角，比例尺100
    uint32_t Speed_Kmh;          // 地面速度，单位Km/h，比例尺100
    uint8_t Nshemi;              // 南北半球(N/S)
    uint8_t Ewhemi;              // 东西半球(E/W)
    uint8_t Magnetic_Dir;        // 磁偏角方向(E/W)
} E2S_GPSPayLoad_t;
uint16_t USER_E2S_Fil_GPSMsg(uint8_t *Input, uint32_t Latitude, uint32_t Longitude, uint32_t Magnetic_Variation,
                             uint32_t Speed_Kmh, uint8_t Nshemi, uint8_t Ewhemi, uint8_t Magnetic_Dir); // 填充GPS数据
uint16_t USER_E2S_GetGPSData(uint8_t *Input, E2S_GPSPayLoad_t *Output);                                 // 提取GPS数据
#define U_E2S_GPSDATA_LEN (U_FRAMEHEADER_LEN + U_CHECKSUM_LEN + sizeof(E2S_GPSPayLoad_t))               // ESP32 -> STM32 整个GPS数据包长度

#endif