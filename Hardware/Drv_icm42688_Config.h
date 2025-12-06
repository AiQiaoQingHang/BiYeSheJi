#ifndef DRV_ICM42688_CONFIG_H
#define DRV_ICM42688_CONFIG_H

#define DYNAMIC_COMPLEMENTARY_FILTER_ENABLE 1 // 动态互补滤波开关

#if DYNAMIC_COMPLEMENTARY_FILTER_ENABLE == 1
// 自适应互补滤波模式选择
#define BASE_VECTOR_RATE_OF_CHANGE_DYNA_MODE_ENABLE 0 // 基于三轴矢量和自适应互补滤波
#define BASE_STD_DEV_DYNA_MODE_ENABLE 1               // 基于标准差滑动窗口自适应互补滤波
#endif

// 标准差滑动窗口自适应互补滤波
#if BASE_STD_DEV_DYNA_MODE_ENABLE == 1
#define VARIANCE_BUFFER_SIZE 7 // 滑动窗口大小（方差缓存区大小）
#endif

#endif