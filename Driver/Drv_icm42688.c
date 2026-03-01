#include <stdint.h>
#include <math.h>
#include <string.h>
#include "Drv_icm42688.h"

/**
 * @brief ICM默认初始化
 *
 * @param Driver 驱动结构体
 */
void icm42688_Default_Init(ICM42688_Driver_t *Driver)
{
    /*icm42688初始化*/
    icm42688_W_Reg(Driver, REG_BANK_SEL, 0x00);        // 寄存器组 0
    icm42688_W_Reg(Driver, GYRO_CONFIG_0, 0x06);       // 陀螺仪量程1000dbs，数据输出1Khz
    icm42688_W_Reg(Driver, ACCEL_CONFIG_0, 0x46);      // 加速度计量程+-4g，数据输出1Khz，更改量程需要更改宏定义加速度量程
    icm42688_W_Reg(Driver, GYRO_ACCEL_CONFIG_0, 0x33); // 设置芯片内数字滤波器
    icm42688_W_Reg(Driver, icm42688_PWR, 0x0F);        // 开启温度计，陀螺仪和加速度计低噪声模式
    Driver->Delay_ms(100);                             // 切换工作模式延迟
    icm42688_Cal(Driver, 20, 20);                      // 校准，只能调用一次，后面调用数据会出错
}

/**
 * @brief 写ICM寄存器
 *
 * @param Driver 驱动结构体
 * @param reg_adress 寄存器地址
 * @param Data 要写入的数据
 * @return true 成功
 * @return false 失败
 */
bool icm42688_W_Reg(ICM42688_Driver_t *Driver, uint8_t reg_adress, uint8_t Data)
{
    /*发送起始位*/
    ERR_CHECK(Driver->IIC_Generate_Start(), Generate_Start_Err);
    /*发送七位地址+写*/
    ERR_CHECK((Driver->IIC_Send_Dev_Addr((uint8_t)(Driver->Dev_Addr << 1), true)), Send_Dev_Addr_Err); // 自动补零
    // 发送寄存器地址
    ERR_CHECK(Driver->IIC_Send_Data(reg_adress), Send_Reg_Addr_Err);
    /*发送要写入的数据*/
    ERR_CHECK(Driver->IIC_Send_Data(Data), Send_Data_Err);
    /*发送停止位*/
    ERR_CHECK(Driver->IIC_Generate_Stop(), Generate_Stop_Err);
    return true;
}

/**
 * @brief 读ICM寄存器
 *
 * @param Driver 驱动结构体
 * @param reg_adress 寄存器地址
 * @param Rece 接收缓存区
 * @param size 读取字节数
 * @return true 成功
 * @return false 错误
 */
bool icm42688_R_Regs(ICM42688_Driver_t *Driver, uint8_t reg_adress, uint8_t *Rece, uint8_t size)
{
    /*发送起始位*/
    ERR_CHECK(Driver->IIC_Generate_Start(), Generate_Start_Err);
    /*发送七位地址+写*/
    ERR_CHECK((Driver->IIC_Send_Dev_Addr((uint8_t)(Driver->Dev_Addr << 1), true)), Send_Dev_Addr_Err); // 自动补零
    /*发送寄存器地址*/
    ERR_CHECK(Driver->IIC_Send_Data(reg_adress), Send_Reg_Addr_Err);
    /*重复发送起始位*/
    ERR_CHECK(Driver->IIC_Generate_Start(), RE_Generate_Start_Err);
    /*发送七位地址+读*/
    ERR_CHECK(Driver->IIC_Send_Dev_Addr((uint8_t)((Driver->Dev_Addr << 1) | 0x01), false), RE_Send_Dev_Addr_Err);
    /*循环接收数据*/
    for (uint8_t i = 0; i < size - 1; i++) // 空出最后一字节
    {
        ERR_CHECK(Driver->IIC_Rece_Data(&Rece[i], false), Rece_Data_Err);
    }
    ERR_CHECK(Driver->IIC_Rece_Data(&Rece[size - 1], true), Rece_Data_Err); // 最后一字节单独处理
    /*发送停止位*/
    ERR_CHECK(Driver->IIC_Generate_Stop(), Generate_Stop_Err);
    return true;
}

/**
 * @brief 陀螺仪数据滤波
 *
 * @param Driver 驱动结构体
 * @param New_Data 新数据，使用DMA更新数据的话一般为结构体内DMA缓存区
 */
static void icm42688_GYRO_Fil(ICM42688_Driver_t *Driver, int16_t *New_Data)
{
    for (uint8_t i = 0; i < ICM_GYRO_DATA_SIZE_16BIT; i++)
    {
        New_Data[i] -= Driver->ICM_Value.GYRO_Bias[i]; // 减去零偏
        New_Data[i] = (New_Data[i] * Driver->ICM_Para.GYRO_Alone_Fil) +
                      ((1 - Driver->ICM_Para.GYRO_Alone_Fil) * Driver->ICM_Value.Pre_GYRO[i]);
        Driver->ICM_Value.Pre_GYRO[i] = New_Data[i]; // 保存滤波后的值
    }
}

/**
 * @brief 加速度计滤波
 *
 * @param Driver 驱动结构体
 * @param New_Data 新数据，使用DMA更新数据的话一般为结构体内DMA缓存区
 */
static void icm42688_ACCEL_Fil(ICM42688_Driver_t *Driver, int16_t *New_Data)
{
    for (uint8_t i = 0; i < ICM_ACCEL_DATA_SIZE_16BIT; i++)
    {
        New_Data[i] = (New_Data[i] * Driver->ICM_Para.ACCEL_Alone_Fil) +
                      ((1 - Driver->ICM_Para.ACCEL_Alone_Fil) * Driver->ICM_Value.Pre_ACCEL[i]);
        Driver->ICM_Value.Pre_ACCEL[i] = New_Data[i]; // 保存本次滤波后的值
    }
}

/**
 * @brief 陀螺仪和加速度计数据滤波
 *
 * @param Driver 驱动结构体
 */
void icm42688_ACCEL_GYRO_Fil(ICM42688_Driver_t *Driver)
{
    icm42688_ACCEL_Fil(Driver, (int16_t *)&Driver->ICM_Data_Buf[ICM_ACCEL_DATA_OFFSET_8BIT]);
    icm42688_GYRO_Fil(Driver, (int16_t *)&Driver->ICM_Data_Buf[ICM_GYRO_DATA_OFFSET_8BIT]);
}

/**
 * @brief 读取芯片ID
 *
 * @param Driver 驱动结构体
 * @param ID 接收ID缓存区
 * @return true 成功
 * @return false 错误
 */
bool icm42688_GetID(ICM42688_Driver_t *Driver, uint8_t *ID_Buf)
{
    if (!icm42688_R_Regs(Driver, WHO_AM_I, ID_Buf, 1))
    {
        return false;
    }
    return true;
}

/**
 * @brief 更新温度计数据
 *
 * @param Driver 驱动结构体
 * @return true 成功
 * @return false 错误
 */
bool icm42688_UpTEMP(ICM42688_Driver_t *Driver)
{
    /* 从温度起始地址连续读2字节，读出全部温度数据 */
    if (!icm42688_R_Regs(Driver, icm42688_TEMP_OUT_H, (uint8_t *)&Driver->ICM_Data_Buf[ICM_TEMP_DATA_OFFSET_8BIT], ICM_TEMP_DATA_SIZE_8BIT))
    {
        return false;
    }
    /* 切换字节序 */
    BYTESWAP_ARRAY_16BIT((int16_t *)&Driver->ICM_Data_Buf[ICM_TEMP_DATA_OFFSET_8BIT], ICM_TEMP_DATA_SIZE_16BIT);
    return true;
}

/**
 * @brief 更新加速度计数据
 *
 * @param Driver 驱动结构体
 * @param Fil_EN 滤波需求
 * @return true 成功
 * @return false 错误
 */
bool icm42688_UpACCEL(ICM42688_Driver_t *Driver, bool Fil_EN)
{
    // 从加速度计起始地址连续读6字节，读出全部加速度数据
    if (!icm42688_R_Regs(Driver, icm42688_ACCEL_XOUT_H, (uint8_t *)&Driver->ICM_Data_Buf[ICM_ACCEL_DATA_OFFSET_8BIT], ICM_ACCEL_DATA_SIZE_8BIT))
    {
        return false;
    }
    /* 切换字节序 */
    BYTESWAP_ARRAY_16BIT((int16_t *)&Driver->ICM_Data_Buf[ICM_ACCEL_DATA_OFFSET_8BIT], ICM_ACCEL_DATA_SIZE_16BIT);
    if (Fil_EN)
    {
        icm42688_ACCEL_Fil(Driver, (int16_t *)&Driver->ICM_Data_Buf[ICM_ACCEL_DATA_OFFSET_8BIT]);
    }
    else
    {
        for (uint8_t i = 0; i < ICM_ACCEL_DATA_SIZE_16BIT; i++)
        {
            Driver->ICM_Value.Pre_ACCEL[i] = *((int16_t *)&Driver->ICM_Data_Buf[ICM_ACCEL_DATA_OFFSET_8BIT] + i); // 保存值
        }
    }
    return true;
}

/**
 * @brief 更新陀螺仪数据
 *
 * @param Driver 驱动结构体
 * @param Fil_EN 滤波需求
 * @return true 成功
 * @return false 错误
 */
bool icm42688_UpGYRO(ICM42688_Driver_t *Driver, bool Fil_EN)
{
    /* 从陀螺仪起始地址连续读6字节，读出全部陀螺仪数据 */
    if (!icm42688_R_Regs(Driver, icm42688_GYRO_XOUT_H, (uint8_t *)&Driver->ICM_Data_Buf[ICM_GYRO_DATA_OFFSET_8BIT], ICM_GYRO_DATA_SIZE_8BIT))
    {
        return false;
    }
    /* 切换字节序 */
    BYTESWAP_ARRAY_16BIT((int16_t *)&Driver->ICM_Data_Buf[ICM_GYRO_DATA_OFFSET_8BIT], ICM_GYRO_DATA_SIZE_16BIT);
    if (Fil_EN)
    {
        icm42688_GYRO_Fil(Driver, (int16_t *)&Driver->ICM_Data_Buf[ICM_GYRO_DATA_OFFSET_8BIT]);
    }
    else
    {
        for (uint8_t i = 0; i < ICM_GYRO_DATA_SIZE_16BIT; i++)
        {
            *((int16_t *)&Driver->ICM_Data_Buf[ICM_GYRO_DATA_OFFSET_8BIT] + i) -= Driver->ICM_Value.GYRO_Bias[i]; // 减去零偏
            Driver->ICM_Value.Pre_GYRO[i] = *((int16_t *)&Driver->ICM_Data_Buf[ICM_GYRO_DATA_OFFSET_8BIT] + i);   // 保存值
        }
    }
    return true;
}

/**
 * @brief 更新全部数据
 *
 * @param Driver 驱动结构体
 * @param Fil_EN 滤波需求
 * @return true 成功
 * @return false 失败
 */
bool icm42688_UpAllData(ICM42688_Driver_t *Driver, bool Fil_EN)
{
    /* 从温度计起始地址连续读14字节，读出全部数据 */
    if (!icm42688_R_Regs(Driver, icm42688_TEMP_OUT_H, (uint8_t *)&Driver->ICM_Data_Buf[ICM_TEMP_DATA_OFFSET_8BIT], ICM_ALL_DATA_SIZE_8BIT))
    {
        return false;
    }
    /* 切换字节序 */
    BYTESWAP_ARRAY_16BIT((int16_t *)&Driver->ICM_Data_Buf[ICM_TEMP_DATA_OFFSET_8BIT], ICM_ALL_DATA_SIZE_16BIT);
    if (Fil_EN)
    {
        /* 【 0 温度】【 1 ~ 3 加速度计】【 4 ~ 6 陀螺仪】*/
        /* 加速度计滤波 */
        icm42688_ACCEL_Fil(Driver, (int16_t *)&Driver->ICM_Data_Buf[ICM_ACCEL_DATA_OFFSET_8BIT]);
        /* 陀螺仪滤波 */
        icm42688_GYRO_Fil(Driver, (int16_t *)&Driver->ICM_Data_Buf[ICM_GYRO_DATA_OFFSET_8BIT]);
    }
    else
    {
        /* 加速度计保存值 */
        for (uint8_t i = 0; i < ICM_ACCEL_DATA_SIZE_16BIT; i++)
        {
            Driver->ICM_Value.Pre_ACCEL[i] = *((int16_t *)&Driver->ICM_Data_Buf[ICM_ACCEL_DATA_OFFSET_8BIT] + i); // 保存本次滤波后的值
        }
        /* 陀螺仪保存值 */
        for (uint8_t i = 0; i < ICM_GYRO_DATA_SIZE_16BIT; i++)
        {
            *((int16_t *)&Driver->ICM_Data_Buf[ICM_GYRO_DATA_OFFSET_8BIT] + i) -= Driver->ICM_Value.GYRO_Bias[i]; // 减去零偏
            Driver->ICM_Value.Pre_GYRO[i] = *((int16_t *)&Driver->ICM_Data_Buf[ICM_GYRO_DATA_OFFSET_8BIT] + i);   // 保存去除零偏后的值
        }
    }
    return true;
}

/**
 * @brief 使用DMA更新数据
 *
 * @param Driver 驱动结构体
 * @return true 成功
 * @return false 错误
 * @note 注意数据的互斥，防止DMA没有搬运完就直接启动下一次,搬运完之后需要交换字节序
 */
bool icm42688_DMA_UPData(ICM42688_Driver_t *Driver)
{
    /*发送起始位*/
    ERR_CHECK(Driver->IIC_Generate_Start(), Generate_Start_Err);
    /*发送七位地址+写*/
    ERR_CHECK((Driver->IIC_Send_Dev_Addr((uint8_t)(Driver->Dev_Addr << 1), true)), Send_Dev_Addr_Err); // 自动补零
    /*发送寄存器地址*/
    ERR_CHECK(Driver->IIC_Send_Data(icm42688_TEMP_OUT_H), Send_Reg_Addr_Err);
    /*重复发送起始位*/
    ERR_CHECK(Driver->IIC_Generate_Start(), RE_Generate_Start_Err);
    /*发送七位地址+读*/
    ERR_CHECK(Driver->IIC_Send_Dev_Addr((uint8_t)((Driver->Dev_Addr << 1) | 0x01), false), RE_Send_Dev_Addr_Err);
    /*启动DMA接收数据*/
    Driver->DMA_Start();
    return true;
}

/**
 * @brief 平均值校准
 *
 * @param Driver 驱动结构体
 * @param num_samples 采样次数
 * @param Delay_time_ms 采样间隔
 * @return 实际采样数
 */
uint16_t icm42688_Cal(ICM42688_Driver_t *Driver, uint16_t num_samples, uint16_t Delay_time_ms)
{
    int32_t Sum_GYRO_Bias[3] = {0}; // 陀螺仪误差,【X】【Y】【Z】
    int16_t GYRO_Buf[3] = {0};      // 缓存区
    uint16_t Count = 0;             // 采样计数
    /*------------------ 零 偏 补 偿 ---------------------*/
    /*对原始数据求和*/
    for (uint16_t i = 0; i < num_samples; i++)
    {
        /* 更新数据 */
        if (icm42688_UpGYRO(Driver, false)) // 陀螺仪数据更新
        {
            memcpy((uint8_t *)GYRO_Buf, (uint8_t *)&Driver->ICM_Data_Buf[ICM_GYRO_DATA_OFFSET_8BIT], sizeof(GYRO_Buf));
            /*求和*/
            Sum_GYRO_Bias[0] += GYRO_Buf[0]; // 【X】
            Sum_GYRO_Bias[1] += GYRO_Buf[1]; // 【Y】
            Sum_GYRO_Bias[2] += GYRO_Buf[2]; // 【Z】
            Count++;
            Driver->Delay_ms(Delay_time_ms);
        }
    }
    /*求均值*/
    Driver->ICM_Value.GYRO_Bias[0] = (int16_t)((float)Sum_GYRO_Bias[0] / (float)Count); // 【X】
    Driver->ICM_Value.GYRO_Bias[1] = (int16_t)((float)Sum_GYRO_Bias[1] / (float)Count); // 【Y】
    Driver->ICM_Value.GYRO_Bias[2] = (int16_t)((float)Sum_GYRO_Bias[2] / (float)Count); // 【Z】
    return Count;
}

/**
 * @brief 解算欧拉角
 *
 * @param Driver 驱动结构体
 * @note 【东北天坐标系】【绕 X 轴 俯仰角】【绕 Y 轴 翻滚角】【绕 Z 轴 偏航角】【机头为 Y 正方向】
 */
void icm42688_Slove_Eular(ICM42688_Driver_t *Driver)
{
    int16_t ACCEL_Buf[3] = {0};
    int16_t GYRO_Buf[3] = {0};
    /* 从缓存区获取数据 */
    memcpy((uint8_t *)ACCEL_Buf, (uint8_t *)&Driver->ICM_Data_Buf[ICM_ACCEL_DATA_OFFSET_8BIT], sizeof(ACCEL_Buf));
    memcpy((uint8_t *)GYRO_Buf, (uint8_t *)&Driver->ICM_Data_Buf[ICM_GYRO_DATA_OFFSET_8BIT], sizeof(GYRO_Buf));
    /*计算【陀螺仪】欧拉角，【Y】轴正方向为前进*/
    float G_Roll = Driver->ICM_Value.Roll + GYRO_Buf[1] * Driver->ICM_Para.Ts;   // 陀螺仪翻滚角    Y
    float G_Pitch = Driver->ICM_Value.Pitch + GYRO_Buf[0] * Driver->ICM_Para.Ts; // 陀螺仪俯仰角    X
    float G_Yaw = Driver->ICM_Value.Yaw + GYRO_Buf[2] * Driver->ICM_Para.Ts;     // 陀螺仪偏航角    Z
    /*计算【加速度计】欧拉角，重力方向为参考*/
    float A_Pitch = (atan2f(ACCEL_Buf[1], ACCEL_Buf[2]) * RAD_TO_DEG); // 加速度计俯仰角   X       y/z     180/pi=57.2958弧度到角度
    float A_Roll = (-atan2f(ACCEL_Buf[0], ACCEL_Buf[2]) * RAD_TO_DEG); // 加速度计翻滚角   Y       x/z     为保证正方向与芯片一样注意取反
    /*互补滤波*/
#if BASE_VECTOR_RATE_OF_CHANGE_DYNA_MODE_ENABLE && BASE_STD_DEV_DYNA_MODE_ENABLE // 预编译防止同时开启
#error "ERROR: BASE_VECTOR_RATE_OF_CHANGE_DYNA_MODE_ENABLE and BASE_STD_DEV_DYNA_MODE_ENABLE cannot both be Enable!"
#endif

#if (DYNAMIC_COMPLEMENTARY_FILTER_ENABLE == 1) && (BASE_VECTOR_RATE_OF_CHANGE_DYNA_MODE_ENABLE == 1)                          // 基于三轴矢量和自适应互补滤波
    float Cur_Magn = THREE_AXIS_VECTOR_SUM(ACCEL_Buf[0], ACCEL_Buf[1], ACCEL_Buf[2]);                                         // 当前三轴矢量和
    float Cur_Ratio = fabs(Cur_Magn - Driver->ICM_Dyna_Para.Dyna_Static_Mag_Ref) / Driver->ICM_Dyna_Para.Dyna_Static_Mag_Ref; // 当前变化率   （当前模长 - 参考模长）/ 参考模长
    if (Cur_Ratio < Driver->ICM_Dyna_Para.Dyna_DeadZone_Ratio)
    {
        Driver->ICM_Para.Fil_Power = Driver->ICM_Dyna_Para.Dyna_Alpha_Min; // 当前变化率处于死区内，更相信加速度计
    }
    else // 变化率大，动态调整系数，使其更相信陀螺仪
    {
        Cur_Ratio = fminf(Cur_Ratio, Driver->ICM_Dyna_Para.Dyna_Max_Accel_Ratio); // 限制最大变化率
        // 将 [0 + Dyna_DeadZone_Ratio, Dyna_Max_Accel_Ratio] 映射到 [Dyna_Alpha_Min, Dyna_Alpha_Max]
        Driver->ICM_Para.Fil_Power = LINEAR_MAP(0.0f,
                                                Driver->ICM_Dyna_Para.Dyna_Max_Accel_Ratio,
                                                Cur_Ratio,
                                                Driver->ICM_Dyna_Para.Dyna_Alpha_Min,
                                                Driver->ICM_Dyna_Para.Dyna_Alpha_Max);
    }
#endif

#if (DYNAMIC_COMPLEMENTARY_FILTER_ENABLE == 1) && (BASE_STD_DEV_DYNA_MODE_ENABLE == 1) // 基于标准差滑动窗口自适应互补滤波
    /* 标准差计算 */
    float Cur_Magn = THREE_AXIS_VECTOR_SUM(ACCEL_Buf[0], ACCEL_Buf[1], ACCEL_Buf[2]); // 当前三轴矢量和平方
    REMOVE_OLDEST_VALUE(Driver, Cur_Magn);                                            // 去除最旧值并更新索引
    float Window_Sum = 0.0f;
    for (uint8_t i = 0; i < VARIANCE_BUFFER_SIZE; i++)
    {
        Window_Sum += Driver->ICM_Dyna_Para.Var_Buf[i]; // 求窗口和
    }
    float Window_Average = (Window_Sum / VARIANCE_BUFFER_SIZE); // 求平均值
    float Var_Sum = 0.0f;
    for (uint8_t i = 0; i < VARIANCE_BUFFER_SIZE; i++)
    {
        float Diff_Temp = (Driver->ICM_Dyna_Para.Var_Buf[i] - Window_Average);
        Var_Sum += Diff_Temp * Diff_Temp; // 求误差和
    }
    float Std_Dev = sqrtf((Var_Sum / VARIANCE_BUFFER_SIZE)); // 标准差
    Driver->ICM_Para.Fil_Power = LINEAR_MAP(Driver->ICM_Dyna_Para.Std_Dev_Min,
                                            Driver->ICM_Dyna_Para.Std_Dev_Max,
                                            Std_Dev,
                                            Driver->ICM_Dyna_Para.Dyna_Alpha_Min,
                                            Driver->ICM_Dyna_Para.Dyna_Alpha_Max);
    Driver->ICM_Para.Fil_Power = fmaxf(fminf(Driver->ICM_Para.Fil_Power, Driver->ICM_Dyna_Para.Dyna_Alpha_Max),
                                       Driver->ICM_Dyna_Para.Dyna_Alpha_Min); // 限制大小
#endif

    Driver->ICM_Value.Pitch = (G_Pitch * (Driver->ICM_Para.Fil_Power) + (1 - (Driver->ICM_Para.Fil_Power)) * A_Pitch);
    Driver->ICM_Value.Roll = (G_Roll * (Driver->ICM_Para.Fil_Power) + (1 - (Driver->ICM_Para.Fil_Power)) * A_Roll);
    Driver->ICM_Value.Yaw = G_Yaw;
    // printf("%f,%f\r\n",Driver->ICM_Value.Pitch,Driver->ICM_Para.Fil_Power);
}

// void Quaternion_Slove_Eular(Quaternion_t *Quat, float Half_T,
//                                    float Ax, float Ay, float Az,
//                                    float Gx, float Gy, float Gz,
//                                    float *Roll_Buf, float *Pitch_Buf, float *Yaw_Buf)
// {
//     float norm;                         // 归一化
//     float Theor_Vx, Theor_Vy, Theor_Vz; // 理论加速度重力向量
//     float Err_Vx, Err_Vy, Err_Vz;       // 误差向量
//     /* 加速度计数据归一化 */
//     norm = THREE_AXIS_VECTOR_SUM(Ax, Ay, Az);
//     // norm = sqrtf(ax * ax + ay * ay + az * az);
//     // if (norm < 1e-6)
//     //     return;
//     Ax /= norm;
//     Ay /= norm;
//     Az /= norm;
//     /* 计算理论重力向量 */
//     Theor_Vx = 2.0f * (Quat->Q2 * Quat->Q4 - Quat->Q1 * Quat->Q3);
//     Theor_Vy = 2.0f * (Quat->Q1 * Quat->Q2 + Quat->Q3 * Quat->Q4);
//     Theor_Vz = Quat->Q1 * Quat->Q1 - Quat->Q2 * Quat->Q2 - Quat->Q3 * Quat->Q3 + Quat->Q4 * Quat->Q4;
//     /* 叉乘得到误差向量 */
//     Err_Vx = Ay * Theor_Vz - Az * Theor_Vy;
//     Err_Vy = Az * Theor_Vx - Ax * Theor_Vz;
//     Err_Vz = Ax * Theor_Vy - Ay * Theor_Vx;
//     // 若实际测试中仍有方向错误，可替换为：
//     // Err_Vx = az * vy - ay * vz;
//     // Err_Vy = ax * vz - az * vx;
//     // Err_Vz = ay * vx - ax * vy;
//     /* PI控制器修正 */
//     Quat->Err_Vx_Int += Err_Vx * Quat->Ki;
//     Quat->Err_Vy_Int += Err_Vy * Quat->Ki;
//     Quat->Err_Vz_Int += Err_Vz * Quat->Ki;
//     /* PI控制器积分限幅 */
//     Quat->Err_Vx_Int = fminf(fmaxf(Quat->Err_Vx_Int, -1.0f), 1.0f);
//     Quat->Err_Vy_Int = fminf(fmaxf(Quat->Err_Vy_Int, -1.0f), 1.0f);
//     Quat->Err_Vz_Int = fminf(fmaxf(Quat->Err_Vz_Int, -1.0f), 1.0f);
//     /* 将修正量叠加到PI控制器输入 */
//     Gx += Quat->Kp * Err_Vx + Quat->Err_Vx_Int;
//     Gy += Quat->Kp * Err_Vy + Quat->Err_Vy_Int;
//     Gz += Quat->Kp * Err_Vz + Quat->Err_Vz_Int;
//     /*一阶龙格-库塔法更新四元数 */
//     Quat->Q1 += (-Quat->Q2 * Gx - Quat->Q3 * Gy - Quat->Q4 * Gz) * Half_T;
//     Quat->Q2 += (Quat->Q1 * Gx + Quat->Q3 * Gz - Quat->Q4 * Gy) * Half_T;
//     Quat->Q3 += (Quat->Q1 * Gy - Quat->Q2 * Gz + Quat->Q4 * Gx) * Half_T;
//     Quat->Q4 += (Quat->Q1 * Gz + Quat->Q2 * Gy - Quat->Q3 * Gx) * Half_T;
//     /* 四元数归一化 */
//     norm = sqrtf(Quat->Q1 * Quat->Q1 + Quat->Q2 * Quat->Q2 + Quat->Q3 * Quat->Q3 + Quat->Q4 * Quat->Q4);
//     // if (norm < 1e-6)
//     //     return;
//     Quat->Q1 /= norm;
//     Quat->Q2 /= norm;
//     Quat->Q3 /= norm;
//     Quat->Q4 /= norm;
//     /* 四元数转欧拉角Z-Y-X */
//     // 旋转次序不一样公式不一样
//     // 横滚角（Roll）：X轴旋转
//     *Roll_Buf = atan2f(2.0f * (Quat->Q1 * Quat->Q2 + Quat->Q3 * Quat->Q4), 1.0f - 2.0f * (Quat->Q2 * Quat->Q2 + Quat->Q3 * Quat->Q3));
//     // 俯仰角（Pitch）：Y轴旋转（限幅asinf输入，避免NaN）
//     float pitch_val = 2.0f * (Quat->Q1 * Quat->Q3 - Quat->Q4 * Quat->Q2);
//     pitch_val = fminf(fmaxf(pitch_val, -0.99f), 0.99f); // asin输入范围为(-1,1)
//     *Pitch_Buf = asinf(pitch_val);
//     // 偏航角（Yaw）：Z轴旋转
//     *Yaw_Buf = atan2f(2.0f * (Quat->Q1 * Quat->Q4 + Quat->Q2 * Quat->Q3), 1.0f - 2.0f * (Quat->Q3 * Quat->Q3 + Quat->Q4 * Quat->Q4));
// }