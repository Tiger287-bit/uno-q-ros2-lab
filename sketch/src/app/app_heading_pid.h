#ifndef APP_HEADING_PID_H
#define APP_HEADING_PID_H

#include <stdint.h>


// =====================================================
// 1. 航向 PID 配置
// =====================================================

constexpr uint32_t HEADING_PID_INTERVAL_US = 20000UL;

constexpr uint32_t HEADING_PID_MAX_INTERVAL_US = 50000UL;

constexpr float HEADING_PID_DEFAULT_KP = 1.0f;

constexpr float HEADING_PID_DEFAULT_KI = 0.0f;

constexpr float HEADING_PID_DEFAULT_KD = 0.8f;

constexpr float HEADING_PID_MAX_CORRECTION_RADPS = 0.5f;


// =====================================================
// 2. 航向 PID 参数
// =====================================================

struct HeadingPidGains
{
    float kp;
    float ki;
    float kd;
};


// =====================================================
// 3. 航向 PID 状态
// =====================================================

struct HeadingPidState
{
    bool active;

    float targetYawRad;

    float actualYawRad;

    float errorRad;

    float actualAngularRadps;

    float integralRadps;

    float correctionRadps;

    float sampleIntervalMs;
};


// =====================================================
// 4. 公共接口
// =====================================================

/*
 * @description : 初始化航向 PID
 */
void appHeadingPidInit();


/*
 * @description : 设置航向 PID 参数
 * @param kp    : 比例增益
 * @param ki    : 积分增益
 * @param kd    : 微分增益
 * @return      : true 表示设置成功
 */
bool appHeadingPidSetGains(
    float kp,
    float ki,
    float kd
);


/*
 * @description : 捕获当前航向并开始航向保持
 * @param imuValid : IMU 数据是否有效
 * @param yawRad   : 当前航向角，rad
 * @param nowUs    : 当前 MCU 时间，us
 * @return         : true 表示启动成功
 */
bool appHeadingPidStart(
    bool imuValid,
    float yawRad,
    uint32_t nowUs
);


/*
 * @description : 更新航向 PID 控制器
 * @param imuValid : IMU 数据是否有效
 * @param yawRad   : 实际航向角，rad
 * @param yawRateRadps : 车体实际角速度，rad/s
 * @param angularLimitRadps : 当前允许补偿的角速度
 * @param nowUs : 当前 MCU 时间，us
 * @return      : true 表示控制器仍然有效
 */
bool appHeadingPidUpdate(
    bool imuValid,
    float yawRad,
    float yawRateRadps,
    float angularLimitRadps,
    uint32_t nowUs
);


/*
 * @description : 停止航向 PID 并清除控制状态
 */
void appHeadingPidStop();


/*
 * @description : 获取航向 PID 状态
 * @param state : 输出控制器状态
 */
void appHeadingPidGetState(
    HeadingPidState &state
);


/*
 * @description : 获取航向 PID 参数
 * @param gains : 输出 PID 参数
 */
void appHeadingPidGetGains(
    HeadingPidGains &gains
);


/*
 * @description : 计算当前线速度允许的角速度补偿
 * @param linearMmps : 目标线速度
 * @param wheelBaseMm : 轮距
 * @param maxWheelMmps : 最大轮速
 * @return : 角速度补偿上限，rad/s
 */
float appHeadingPidCalculateLimit(
    float linearMmps,
    float wheelBaseMm,
    float maxWheelMmps
);


#endif