#ifndef DELAY_USE_H
#define DELAY_USE_H
#include <stdint.h>

void USER_Delay_us(uint32_t time_us);    // 微秒延时
void USER_Delay_ms(uint32_t time_ms);    // 毫秒延时
void USER_Delay_s(uint32_t time_s);      // 秒延时

#endif