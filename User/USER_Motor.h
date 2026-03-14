#ifndef MOTOR_USER_H
#define MOTOR_USER_H
#include "Drv_PID.h"
#include "Periph_Init.h"

#define MOTOR_LF_CTRL TIM_SetCompare1
#define MOTOR_RF_CTRL TIM_SetCompare2
#define MOTOR_LB_CTRL TIM_SetCompare3
#define MOTOR_RB_CTRL TIM_SetCompare4

#define PWM_MAX_FREQ PWM_MAX_COUNT
#define TIM_COUNT_TO_PERCENT(CNT) ((float)(CNT) * 100.0f / (float)(PWM_MAX_FREQ))
#define PERCENT_TO_TIM_COUNT(Percent) ((uint16_t)(((float)(Percent) * PWM_MAX_FREQ) / 100.0f))

#define MOTOR_GET_LF_PERCENT() TIM_COUNT_TO_PERCENT(TIM_GetCapture1(PWM_USE_TIM))
#define MOTOR_GET_RF_PERCENT() TIM_COUNT_TO_PERCENT(TIM_GetCapture2(PWM_USE_TIM))
#define MOTOR_GET_LB_PERCENT() TIM_COUNT_TO_PERCENT(TIM_GetCapture3(PWM_USE_TIM))
#define MOTOR_GET_RB_PERCENT() TIM_COUNT_TO_PERCENT(TIM_GetCapture4(PWM_USE_TIM))

typedef enum
{
    MOTOR_LF = 1, // 左前电机
    MOTOR_RF = 2, // 右前电机
    MOTOR_LB = 3, // 左后电机
    MOTOR_RB = 4, // 右后电机
} MOTOR_t;
void USER_Motor_Control(MOTOR_t Motor, uint16_t TIM_CCR);

#define P_ANGLE_LOOP 1
#define R_ANGLE_LOOP 2
#define P_ANGLE_ACCE_LOOP 3
#define R_ANGLE_ACCE_LOOP 4
float General_PID_Compute(uint8_t Ctrl_Loop, float Feedback, float Set_Value);
#define USER_P_ANGLE_PID_Compute(Feedback, Set_Value) General_PID_Compute(P_ANGLE_LOOP, (Feedback), (Set_Value))           // 外环 Pitch 角度环
#define USER_R_ANGLE_PID_Compute(Feedback, Set_Value) General_PID_Compute(R_ANGLE_LOOP, (Feedback), (Set_Value))           // 外环 Roll  角度环
#define USER_P_ANGLE_ACCE_PID_Compute(Feedback, Set_Value) General_PID_Compute(P_ANGLE_ACCE_LOOP, (Feedback), (Set_Value)) // 内环 Pitch 角速度环
#define USER_R_ANGLE_ACCE_PID_Compute(Feedback, Set_Value) General_PID_Compute(R_ANGLE_ACCE_LOOP, (Feedback), (Set_Value)) // 内环 Roll  角速度环

#endif
