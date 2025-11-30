#ifndef ADC_USER_H
#define ADC_USER_H
#include "Periph_Init.h"

#define VREF 3.3f                  // 参考电压
#define VOLTAGE_DIVIDER_RATIO 2.0f // 分压比
#define ADC_RESOLUTION 4096.0f     // 12位ADC

#define USER_ADC_TO_VOLTAGE(ADC_Value) (((float)(ADC_Value) * VREF) / ADC_RESOLUTION) * VOLTAGE_DIVIDER_RATIO

#define USER_GET_ADC_VALUE(ADCx) (ADCx)->DR

#endif