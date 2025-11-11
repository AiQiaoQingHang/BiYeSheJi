/* 官方库及驱动函数 */
#include "PID_Drv.h"
#include "stm32f4xx.h"
/* FreeRTOS库函数 */

/* 个人库函数 */
#include "Motor_USER.h"
#include "Periph_Init.h"

static PID_Typedef P_Angle_Drv = {0};       // Pitch外环：角度环
static PID_Typedef R_Angle_Drv = {0};       // Roll外环：角度环
static PID_Typedef P_Angle_Acce_Drv = {0}; // Pitch内环：角速度环
static PID_Typedef R_Angle_Acce_Drv = {0}; // Roll内环：角速度环
/**
 * @brief 电机控制
 *
 * @param Motor 电机X
 * @param TIM_CCR PWM占空比(定时器CCR)
 */
void USER_Motor_Control(MOTOR_t Motor, uint16_t TIM_CCR)
{
    if (TIM_CCR > PWM_MAX_COUNT)
        TIM_CCR = PWM_MAX_COUNT;
    switch (Motor)
    {
    case MOTOR_LF:
        MOTOR_LF_CTRL(PWM_USE_TIM, TIM_CCR);
        break;
    case MOTOR_RF:
        MOTOR_RF_CTRL(PWM_USE_TIM, TIM_CCR);
        break;
    case MOTOR_LB:
        MOTOR_LB_CTRL(PWM_USE_TIM, TIM_CCR);
        break;
    case MOTOR_RB:
        MOTOR_RB_CTRL(PWM_USE_TIM, TIM_CCR);
        break;
    }
}

/**
 * @brief 通用PID计算
 * 
 * @param Ctrl_Loop 控制环选择
 * @param Feedback 反馈值
 * @param Set_Value 设定值
 * @return float PID控制器输出
 */
float General_PID_Compute(uint8_t Ctrl_Loop, float Feedback, float Set_Value)
{
    switch(Ctrl_Loop)
    {
        case P_ANGLE_LOOP :
            P_Angle_Drv.Sp = Set_Value;
            return PID_Compute(&P_Angle_Drv,Feedback);
        case R_ANGLE_LOOP :
            R_Angle_Drv.Sp = Set_Value;
            return PID_Compute(&R_Angle_Drv,Feedback);
        case P_ANGLE_ACCE_LOOP :
            P_Angle_Acce_Drv.Sp = Set_Value;
            return PID_Compute(&P_Angle_Acce_Drv,Feedback);
        case R_ANGLE_ACCE_LOOP :
            R_Angle_Acce_Drv.Sp = Set_Value;
            return PID_Compute(&R_Angle_Acce_Drv,Feedback);
        default :
        return 0;
    }
}