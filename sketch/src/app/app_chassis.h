#ifndef APP_CHASSIS_H
#define APP_CHASSIS_H

#include <Arduino.h>

#include "app_heading_pid.h"


// =====================================================
// 1. 航向保持配置
// =====================================================

// 第一阶段航向闭环调试速度上限
constexpr float HEADING_HOLD_MAX_LINEAR_MMPS = 200.0f;

// 允许航向保持介入的最低请求速度
constexpr float HEADING_HOLD_MIN_LINEAR_MMPS = 50.0f;

// 直行角速度判断阈值
constexpr float HEADING_HOLD_ANGULAR_EPSILON = 0.00001f;


// =====================================================
// 2. 底盘运动状态
// =====================================================

struct ChassisState
{
    bool active;

    bool limited;

    bool waitingForStop;

    float requestedLinearMmps;
    float requestedAngularRadps;

    float targetLinearMmps;
    float targetAngularRadps;

    float targetRightMmps;
    float targetLeftMmps;

    float rampedRightMmps;
    float rampedLeftMmps;

    float actualRightMmps;
    float actualLeftMmps;

    float actualLinearMmps;
    float actualAngularRadps;
};


// =====================================================
// 3. 公共接口
// =====================================================

/*
 * @description : 初始化差速底盘控制模块
 * @return      : true 表示初始化成功
 */
bool appChassisInit();


/*
 * @description : 周期性更新底盘状态及航向外环
 */
void appChassisUpdate();


/*
 * @description : 根据车体速度计算双轮目标速度
 * @param linearMmps   : 车体线速度
 * @param angularRadps : 车体角速度
 * @param rightMmps    : 输出右轮目标速度
 * @param leftMmps     : 输出左轮目标速度
 * @param limited      : 是否发生速度限幅
 * @return             : true 表示解算成功
 */
bool appChassisCalculateWheelTargets(
    float linearMmps,
    float angularRadps,
    float &rightMmps,
    float &leftMmps,
    bool &limited
);


/*
 * @description : 设置底盘目标运动速度
 * @param linearMmps   : 目标线速度，mm/s
 * @param angularRadps : 目标角速度，rad/s
 * @param headingHold  : 是否请求直行航向保持
 * @return             : true 表示指令执行成功
 */
bool appChassisSetVelocity(
    float linearMmps,
    float angularRadps,
    bool headingHold = false
);


/*
 * @description : 停止底盘及航向外环
 */
void appChassisStop();


/*
 * @description : 获取底盘实时状态
 * @param state : 输出底盘状态
 * @return      : true 表示读取成功
 */
bool appChassisGetState(
    ChassisState &state
);


/*
 * @description : 检查底盘模块是否就绪
 * @return      : true 表示已经就绪
 */
bool appChassisIsReady();


#endif