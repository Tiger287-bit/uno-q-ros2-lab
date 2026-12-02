#ifndef APP_SPEED_PID_H
#define APP_SPEED_PID_H

#include <Arduino.h>

// =====================================================
// 1. 速度控制模式
// =====================================================

enum class SpeedControlMode : uint8_t
{
    STOP = 0,
    PWM = 1,
    PID = 2
};

// =====================================================
// 2. 电机速度状态
// =====================================================

struct MotorSpeedState
{
    SpeedControlMode mode;

    // 线速度，单位 mm/s
    float targetMmps;
    float actualMmps;
    float errorMmps;

    // 辅助转速指标，单位 RPM
    float targetRpm;
    float actualRpm;
    float errorRpm;

    // 有符号 PWM
    int16_t pwm;

    // PID 参数
    float kp;
    float ki;
    float kd;
};

// =====================================================
// 3. 模块接口
// =====================================================

/*
 * @description : 初始化双轮速度 PID 控制模块
 * @return      : true 表示初始化成功
 */
bool appSpeedPidInit();

/*
 * @description : 周期性更新双轮速度及 PID 控制
 */
void appSpeedPidUpdate();

/*
 * @description : 设置指定电机目标线速度
 * @param motor : 0 为 M1 右轮，1 为 M2 左轮
 * @param targetMmps : 目标线速度，单位 mm/s
 * @return      : true 表示设置成功
 */
bool appSpeedPidSetTargetMMPS(
    uint8_t motor,
    float targetMmps
);

/*
 * @description : 设置指定电机目标转速
 * @param motor : 电机编号
 * @param targetRpm : 目标转速，单位 RPM
 * @return      : true 表示设置成功
 */
bool appSpeedPidSetTargetRPM(
    uint8_t motor,
    float targetRpm
);

/*
 * @description : 设置指定电机 PID 参数
 * @param motor : 电机编号
 * @param kp    : 比例系数
 * @param ki    : 积分系数
 * @param kd    : 微分系数
 * @return      : true 表示设置成功
 */
bool appSpeedPidSetGains(
    uint8_t motor,
    float kp,
    float ki,
    float kd
);

/*
 * @description : 设置指定电机开环 PWM
 * @param motor : 电机编号
 * @param pwm   : 有符号 PWM
 * @return      : true 表示设置成功
 */
bool appSpeedPidSetOpenLoopPWM(
    uint8_t motor,
    int16_t pwm
);

/*
 * @description : 停止指定电机并清除 PID 状态
 * @param motor : 电机编号
 */
void appSpeedPidStop(uint8_t motor);

/*
 * @description : 停止全部电机
 */
void appSpeedPidStopAll();

/*
 * @description : 获取指定电机实时速度状态
 * @param motor : 电机编号
 * @param state : 输出状态结构体
 * @return      : true 表示读取成功
 */
bool appSpeedPidGetState(
    uint8_t motor,
    MotorSpeedState &state
);

/*
 * @description : 获取双轮速度状态
 *                RPC V4，包含 mm/s 与 RPM
 * @return      : 23 字段 CSV 字符串
 */
String appSpeedPidGetSnapshot();

/*
 * @description : 查询速度 PID 模块是否就绪
 * @return      : true 表示已经就绪
 */
bool appSpeedPidIsReady();

#endif