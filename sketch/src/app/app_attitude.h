#ifndef APP_ATTITUDE_H
#define APP_ATTITUDE_H

#include <Arduino.h>

#include "../bsp/bsp_imu.h"


// =====================================================
// 1. 航向解算配置
// =====================================================

constexpr uint16_t ATTITUDE_CALIBRATION_SAMPLES = 300;

constexpr uint32_t ATTITUDE_CALIBRATION_TIMEOUT_MS = 15000UL;

constexpr uint32_t ATTITUDE_MAX_INTERVAL_US = 50000UL;

constexpr float ATTITUDE_MAX_CALIBRATION_GYRO = 0.12f;

constexpr float ATTITUDE_MAX_CALIBRATION_STD = 0.003f;

constexpr float ATTITUDE_MIN_ACCEL_NORM = 8.8f;

constexpr float ATTITUDE_MAX_ACCEL_NORM = 10.8f;

// 暂定芯片 Z 轴与车体 Z 轴方向一致
constexpr float ATTITUDE_YAW_SIGN = 1.0f;


// =====================================================
// 2. 航向解算状态
// =====================================================

enum class AttitudeStatus : uint8_t
{
    CALIBRATING = 0,

    READY = 1,

    ERROR = 2
};


// =====================================================
// 3. 航向数据结构
// =====================================================

struct AttitudeState
{
    AttitudeStatus status;

    bool calibrated;

    bool valid;

    uint16_t calibrationCount;

    // 陀螺仪零偏，rad/s
    float gyroBiasX;
    float gyroBiasY;
    float gyroBiasZ;

    // 校准样本标准差，rad/s
    float gyroStdX;
    float gyroStdY;
    float gyroStdZ;

    // 补偿后的芯片坐标系角速度，rad/s
    float gyroX;
    float gyroY;
    float gyroZ;

    // 航向角，范围 [-PI, PI)
    float yawRad;

    // 连续累计航向角
    float continuousYawRad;

    // 实际积分周期，秒
    float sampleInterval;

    uint32_t timestampUs;
};


// =====================================================
// 4. 公共接口
// =====================================================

/*
 * @description : 初始化航向模块并开始零偏校准
 */
void appAttitudeInit();


/*
 * @description : 使用最新 IMU 数据更新航向状态
 * @param data  : IMU 最新有效采样
 */
void appAttitudeUpdate(const ImuData &data);


/*
 * @description : 检查校准和采样超时
 */
void appAttitudeCheckTimeout();


/*
 * @description : 获取当前航向状态
 * @param state : 输出航向状态
 */
void appAttitudeGetState(AttitudeState &state);


/*
 * @description : 检查航向解算是否就绪
 * @return      : true 表示航向数据有效
 */
bool appAttitudeIsReady();


#endif