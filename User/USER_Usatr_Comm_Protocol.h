#ifndef USER_USART_COMM_PROCOTOL
#define USER_USART_COMM_PROCOTOL

/*********************************************
 *         STM32 <-> ESP32 串口通信协议
 *********************************************
 * 注:
 *      (1)必须保证结构体没有字节填充
 */
/* 基础帧固定字段 */
#define U_FRAME_HEADER1 0xAA
#define U_FRAME_HEADER2 0x55
/* 开关量定义 */
#define U_ENABLE 0x01
#define U_DISABLE 0x00
/* 功能码 */
#define U_FUN_HEARTBEAT 0x01 // 心跳包(ESP32 <-> STM32)
#define U_FUN_GPS 0x02       // GPS数据(ESP32 -> STM32)
/* 基础帧偏移量 */
#define U_FUN_OF 2     // 功能码偏移
#define U_DATALEN_OF 3 // 数据长度偏移
#define U_PAYLOAD_OF 5 // 有效载荷偏移

/**
 * 协议通用头部
 */
typedef struct __attribute__((packed))
{
    uint8_t Header1;
    uint8_t Header2;
    uint8_t FunCode;
    uint16_t DataLen;
} FrameHeader_t;

/*
* STM >> ESP心跳包有效载荷
*/
typedef struct __attribute__((packed))
{
    uint32_t TickCount; // 时间戳
    int16_t Pitch;      // 俯仰角，比例尺100
    int16_t Roll;       // 翻滚角，比例尺100
    int16_t Yaw;        // 偏航角，比例尺100
    uint8_t Bat;        // 电池电量，比例尺100
} S2E_HeartBeatPayLoad_t;

/*
* STM << ESP心跳包有效载荷
*/
typedef struct __attribute__((packed))
{
    uint32_t TickCount;   // 时间戳
    uint8_t StreamStatus; // 推流状态
}E2S_HeartBeatPayLoad_t;

/*
* STM << ESP GPS数据有效载荷
*/
typedef struct __attribute__((packed))
{
    uint32_t Latitude;  // 纬度，比例尺100000
    uint32_t Longitude; // 经度，比例尺100000
    uint32_t Magnetic_Variation;    // 磁偏角，比例尺100
    uint32_t Speed_Kmh; // 地面速度，单位Km/h，比例尺100
    uint8_t Nshemi; // 南北半球(N/S)
    uint8_t Ewhemi; // 东西半球(E/W)
    uint8_t Magnetic_Dir;   // 磁偏角方向(E/W)
}E2S_GPSPayLoad_t;

#define U_S2E_HEARTBEAT_LEN (sizeof(FrameHeader_t) + sizeof(S2E_HeartBeatPayLoad_t) + 2)    // STM32 -> ESP32 整个心跳包长度
#define U_E2S_HEARTBEAT_LEN (sizeof(FrameHeader_t) + sizeof(E2S_HeartBeatPayLoad_t) + 2)    // ESP32 -> STM32 整个心跳包长度

#endif