#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include <Arduino.h>

/*
 * @description         : 初始化左右轮 AB 相编码器 GPIO 和外部中断
 * @return              : true 表示初始化成功
 */
bool bspEncoderInit();

/*
 * @description         : 获取指定电机累计编码器计数
 * @param - motor       : 0 为 M1 右轮，1 为 M2 左轮
 * @return              : 累计编码器计数
 */
int32_t bspEncoderGetCount(uint8_t motor);

/*
 * @description         : 清零指定电机编码器计数
 * @param - motor       : 0 为 M1 右轮，1 为 M2 左轮
 * @return              : void，无返回值
 */
void bspEncoderResetCount(uint8_t motor);

/*
 * @description         : 清零左右两个电机编码器计数
 * @return              : void，无返回值
 */
void bspEncoderResetAll();

/*
 * @description         : 在同一个临界区内读取左右轮计数
 * @param - m1Count     : M1 右轮累计计数
 * @param - m2Count     : M2 左轮累计计数
 * @return              : true 表示读取成功
 */
bool bspEncoderGetCounts(
    int32_t &m1Count,
    int32_t &m2Count
);

#endif