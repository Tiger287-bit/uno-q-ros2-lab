#ifndef MOTOR_PID_LAB_WHEEL_ODOM_H
#define MOTOR_PID_LAB_WHEEL_ODOM_H

#include <stdint.h>

// =====================================================
// 1. 轮式里程计状态
// =====================================================

struct WheelOdomState
{
    bool valid;

    // 机器人位姿
    float xM;
    float yM;
    float yawRad;

    // 运动速度
    float linearMps;
    float angularRadps;

    // 左右轮累计有符号位移
    float rightDistanceM;
    float leftDistanceM;

    // 累计行驶路程
    float totalDistanceM;

    // 最近一次采样周期
    float sampleIntervalMs;
};


// =====================================================
// 2. 模块接口
// =====================================================

/*
 * @description : 初始化轮式里程计
 * @param wheelDiameterM : 车轮直径，单位 m
 * @param wheelBaseM : 轮距，单位 m
 * @param encoderCPR : 编码器每圈计数
 * @return : true 表示初始化成功
 */
bool appWheelOdomInit(
    float wheelDiameterM,
    float wheelBaseM,
    uint32_t encoderCPR
);


/*
 * @description : 根据双轮编码器增量更新里程计
 * @param rightDelta : M1 右轮编码器增量
 * @param leftDelta : M2 左轮编码器增量
 * @param dt : 实际采样周期，单位 s
 * @return : true 表示更新成功
 */
bool appWheelOdomUpdate(
    int32_t rightDelta,
    int32_t leftDelta,
    float dt
);


/*
 * @description : 标记里程计数据失效
 */
void appWheelOdomInvalidate();


/*
 * @description : 重置里程计位姿及累计距离
 */
void appWheelOdomReset();


/*
 * @description : 获取当前里程计状态
 * @param state : 输出状态
 * @return : true 表示状态有效
 */
bool appWheelOdomGetState(
    WheelOdomState &state
);

#endif