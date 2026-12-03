#include "mcu_rpc.h"

#include <Arduino_RouterBridge.h>
#include <Arduino_RPClite.h>
#include <math.h>

#include "../config.h"

#include "../bsp/bsp_motor.h"
#include "../bsp/bsp_encoder.h"

#include "../app/app_speed_pid.h"
#include "../app/app_chassis.h"
#include "../app/app_imu.h"
#include "../app/app_lidar.h"
#include "../app/lidar_wire.h"
#include "../app/app_heading_pid.h"
#include "../app/app_wheel_odom.h"


// =====================================================
// 1. RPC 方法及运行状态
// =====================================================

namespace
{

constexpr char RPC_PROTOCOL_VERSION[] =
    "motor_pid_lab_protocol_version";

constexpr char RPC_ENCODER_COUNTS[] =
    "motor_pid_lab_get_encoder_counts";

constexpr char RPC_ENCODER_SNAPSHOT[] =
    "motor_pid_lab_get_encoder_snapshot";

constexpr char RPC_MOTOR_STATE[] =
    "motor_pid_lab_motor_state";

constexpr char RPC_MOTOR_ENABLE[] =
    "motor_pid_lab_motor_enable";

constexpr char RPC_MOTOR_DISABLE[] =
    "motor_pid_lab_motor_disable";

constexpr char RPC_MOTOR_SET_PWM[] =
    "motor_pid_lab_motor_set_pwm";

constexpr char RPC_MOTOR_STOP[] =
    "motor_pid_lab_motor_stop";

constexpr char RPC_MOTOR_STOP_ALL[] =
    "motor_pid_lab_motor_stop_all";

constexpr char RPC_SPEED_SET_TARGET[] =
    "motor_pid_lab_set_speed_target";

constexpr char RPC_SPEED_SET_TARGET_MMPS[] =
    "motor_pid_lab_set_speed_target_mmps";

constexpr char RPC_SPEED_SET_TARGETS_MMPS[] =
    "motor_pid_lab_set_speed_targets_mmps";

constexpr char RPC_SPEED_SET_PID[] =
    "motor_pid_lab_set_speed_pid";

constexpr char RPC_SPEED_SNAPSHOT[] =
    "motor_pid_lab_get_speed_snapshot_v4";

constexpr char RPC_DEADZONE_GET[] =
    "motor_pid_lab_get_deadzone_feedforward";

constexpr char RPC_DEADZONE_SET[] =
    "motor_pid_lab_set_deadzone_feedforward";

constexpr char RPC_KEEPALIVE[] =
    "motor_pid_lab_keepalive";

// 底盘 RPC 接口
constexpr char RPC_CHASSIS_SET_VELOCITY[] =
    "motor_pid_lab_chassis_set_velocity";

constexpr char RPC_CHASSIS_STOP[] =
    "motor_pid_lab_chassis_stop";

constexpr char RPC_CHASSIS_GET_STATE[] =
    "motor_pid_lab_chassis_get_state";

constexpr char RPC_CHASSIS_SET_HEADING_PID[] =
    "motor_pid_lab_chassis_set_heading_pid";

bool rpcInitialized = false;

bool controlActive = false;

uint32_t lastHeartbeatTime = 0;

uint32_t lastChassisCommandTime = 0;

MotionControlMode controlMode =
    MotionControlMode::NONE;

}


// =====================================================
// 2. 安全控制
// =====================================================

/*
 * @description : 停止全部运动并清除控制模式
 */
static void stopAllMotion()
{
    ChassisState state = {};

    const bool ready =
        appChassisGetState(state);

    if (!ready)
    {
        appChassisStop();
    }
    else if (
        !state.waitingForStop &&
        (
            controlMode != MotionControlMode::NONE ||
            state.active
        )
    )
    {
        // 进入协调停止及换向等待状态
        appChassisStop();
    }
    else
    {
        // 避免重复停止指令重置停止等待计时
        appSpeedPidStopAll();
    }

    controlMode = MotionControlMode::NONE;

    lastChassisCommandTime = 0;
}


/*
 * @description : 停止全部运动并关闭驱动器
 */
static void emergencyStop()
{
    controlActive = false;

    stopAllMotion();

    bspMotorDisable();
}


/*
 * @description : 检查当前运动控制是否有效
 * @return      : true 表示允许运动
 */
static bool motionAllowed()
{
    if (
        !rpcInitialized ||
        !appSpeedPidIsReady() ||
        !appChassisIsReady() ||
        !controlActive ||
        !bspMotorIsEnabled()
    )
    {
        return false;
    }

    if (bspMotorFaultActive())
    {
        emergencyStop();

        return false;
    }

    const uint32_t now = millis();

    // 通用 MCU 心跳保护
    if (
        now - lastHeartbeatTime >=
        MCU_CONTROL_TIMEOUT_MS
    )
    {
        emergencyStop();

        return false;
    }

    // 底盘速度指令独立超时保护
    if (
        controlMode == MotionControlMode::CHASSIS &&
        now - lastChassisCommandTime >=
        CHASSIS_COMMAND_TIMEOUT_MS
    )
    {
        emergencyStop();

        return false;
    }

    return true;
}


/*
 * @description : 检查是否允许进入单轮控制模式
 * @return      : true 表示允许单轮控制
 */
static bool individualMotionAllowed()
{
    if (!motionAllowed())
    {
        return false;
    }

    if (controlMode == MotionControlMode::CHASSIS)
    {
        return false;
    }

    ChassisState state = {};

    if (!appChassisGetState(state))
    {
        return false;
    }

    return !state.active &&
           !state.waitingForStop;
}


// =====================================================
// 3. 协议版本
// =====================================================

/*
 * @description : 获取 MCU RPC 协议版本
 * @return      : 当前协议版本
 */
/*
 * @description : Bridge 后台线程存活检测
 * @return      : 固定诊断值 101
 */
static uint32_t rpcDiagnosticFast()
{
    return 101;
}


/*
 * @description : MCU 主循环线程存活检测
 * @return      : 固定诊断值 102
 */
static uint32_t rpcDiagnosticSafe()
{
    return 102;
}


static uint32_t rpcGetProtocolVersion()
{
    return MCU_RPC_VERSION;
}


// =====================================================
// 4. 编码器及电机状态
// =====================================================

/*
 * @description : 获取双轮累计编码器计数
 * @return      : ready、M1、M2
 */
static MsgPack::arr_t<int32_t> rpcGetEncoderCounts()
{
    int32_t m1Count = 0;
    int32_t m2Count = 0;

    const bool ready =
        bspEncoderGetCounts(m1Count, m2Count);

    MsgPack::arr_t<int32_t> result;

    result.push_back(ready ? 1 : 0);
    result.push_back(m1Count);
    result.push_back(m2Count);

    return result;
}


/*
 * @description : 获取驱动器及双轮 PWM 状态
 * @return      : enabled、fault、M1 PWM、M2 PWM
 */
static MsgPack::arr_t<int32_t> rpcGetMotorState()
{
    MotorSpeedState m1State = {};
    MotorSpeedState m2State = {};

    appSpeedPidGetState(0, m1State);
    appSpeedPidGetState(1, m2State);

    MsgPack::arr_t<int32_t> result;

    result.push_back(
        bspMotorIsEnabled() ? 1 : 0
    );

    result.push_back(
        bspMotorFaultActive() ? 1 : 0
    );

    result.push_back(m1State.pwm);
    result.push_back(m2State.pwm);

    return result;
}


/*
 * @description : 获取编码器及驱动器完整状态
 * @return      : 6 字段 CSV 字符串
 */
static String rpcGetEncoderSnapshot()
{
    int32_t m1Count = 0;
    int32_t m2Count = 0;

    if (!bspEncoderGetCounts(m1Count, m2Count))
    {
        return "";
    }

    MotorSpeedState m1State = {};
    MotorSpeedState m2State = {};

    if (
        !appSpeedPidGetState(0, m1State) ||
        !appSpeedPidGetState(1, m2State)
    )
    {
        return "";
    }

    String payload;

    payload.reserve(96);

    payload += String(static_cast<long>(m1Count));

    payload += ",";
    payload += String(static_cast<long>(m2Count));

    payload += ",";
    payload += String(
        static_cast<int>(bspMotorIsEnabled())
    );

    payload += ",";
    payload += String(
        static_cast<int>(bspMotorFaultActive())
    );

    payload += ",";
    payload += String(m1State.pwm);

    payload += ",";
    payload += String(m2State.pwm);

    return payload;
}


// =====================================================
// 5. 驱动器控制
// =====================================================

/*
 * @description : 使能驱动器并启动心跳保护
 * @return      : 1 表示成功，0 表示失败
 */
static uint8_t rpcMotorEnable()
{
    if (
        !rpcInitialized ||
        !appSpeedPidIsReady() ||
        !appChassisIsReady()
    )
    {
        return 0;
    }

    controlActive = false;

    stopAllMotion();

    if (!bspMotorEnable())
    {
        emergencyStop();

        return 0;
    }

    lastHeartbeatTime = millis();

    controlActive = true;

    return 1;
}


/*
 * @description : 关闭驱动器
 * @return      : 1 表示成功
 */
static uint8_t rpcMotorDisable()
{
    emergencyStop();

    return 1;
}


// =====================================================
// 6. 控制心跳
// =====================================================

/*
 * @description : 刷新运动控制心跳
 * @return      : 1 表示成功，0 表示失败
 */
static uint8_t rpcKeepalive()
{
    if (!motionAllowed())
    {
        return 0;
    }

    lastHeartbeatTime = millis();

    return 1;
}


// =====================================================
// 7. 开环 PWM 控制
// =====================================================

/*
 * @description : 设置指定电机开环 PWM
 * @param motor : 电机编号
 * @param pwm   : 有符号 PWM
 * @return      : 1 表示成功，0 表示失败
 */
static uint8_t rpcMotorSetPWM(
    uint8_t motor,
    int16_t pwm
)
{
    if (
        motor >= MOTOR_COUNT ||
        pwm < -MOTOR_PWM_MAX ||
        pwm > MOTOR_PWM_MAX
    )
    {
        return 0;
    }

    if (pwm == 0)
    {
        if (controlMode == MotionControlMode::CHASSIS)
        {
            stopAllMotion();
        }
        else
        {
            appSpeedPidStop(motor);
        }

        return 1;
    }

    if (!individualMotionAllowed())
    {
        return 0;
    }

    if (!appSpeedPidSetOpenLoopPWM(motor, pwm))
    {
        return 0;
    }

    controlMode = MotionControlMode::INDIVIDUAL;

    return 1;
}


// =====================================================
// 8. 电机停止
// =====================================================

/*
 * @description : 停止指定电机
 *                底盘模式下自动停止全部电机
 * @param motor : 电机编号
 * @return      : 1 表示成功，0 表示失败
 */
static uint8_t rpcMotorStop(uint8_t motor)
{
    if (motor >= MOTOR_COUNT)
    {
        return 0;
    }

    if (controlMode == MotionControlMode::CHASSIS)
    {
        stopAllMotion();
    }
    else
    {
        appSpeedPidStop(motor);
    }

    return 1;
}


/*
 * @description : 停止全部电机
 * @return      : 1 表示成功
 */
static uint8_t rpcMotorStopAll()
{
    stopAllMotion();

    return 1;
}


// =====================================================
// 9. 单轮速度闭环控制
// =====================================================

/*
 * @description : 设置指定电机目标线速度
 * @param motor : 电机编号
 * @param targetMmps : 目标速度，单位 mm/s
 * @return : 1 表示成功，0 表示失败
 */
static uint8_t rpcSetSpeedTargetMMPS(
    uint8_t motor,
    float targetMmps
)
{
    if (
        motor >= MOTOR_COUNT ||
        !isfinite(targetMmps) ||
        fabsf(targetMmps) > SPEED_PID_MAX_TARGET_MMPS
    )
    {
        return 0;
    }

    if (fabsf(targetMmps) < 0.001f)
    {
        return rpcMotorStop(motor);
    }

    if (!individualMotionAllowed())
    {
        return 0;
    }

    if (
        !appSpeedPidSetTargetMMPS(
            motor,
            targetMmps
        )
    )
    {
        return 0;
    }

    controlMode = MotionControlMode::INDIVIDUAL;

    return 1;
}



/*
 * @description : 同步设置双轮目标线速度
 * @param m1TargetMmps : M1 右轮目标速度
 * @param m2TargetMmps : M2 左轮目标速度
 * @return : 1 表示成功，0 表示失败
 */
static uint8_t rpcSetSpeedTargetsMMPS(
    float m1TargetMmps,
    float m2TargetMmps
)
{
    // -------------------------------------
    // 1. 检查目标速度
    // -------------------------------------

    if (
        !isfinite(m1TargetMmps) ||
        !isfinite(m2TargetMmps) ||

        fabsf(m1TargetMmps) < 0.001f ||
        fabsf(m2TargetMmps) < 0.001f ||

        fabsf(m1TargetMmps) >
            SPEED_PID_MAX_TARGET_MMPS ||

        fabsf(m2TargetMmps) >
            SPEED_PID_MAX_TARGET_MMPS ||

        m1TargetMmps * m2TargetMmps < 0.0f
    )
    {
        return 0;
    }

    // -------------------------------------
    // 2. 检查运动控制权限
    // -------------------------------------

    if (!individualMotionAllowed())
    {
        return 0;
    }

    // -------------------------------------
    // 3. 确认双轮均已停止
    // -------------------------------------

    MotorSpeedState m1 = {};

    MotorSpeedState m2 = {};

    if (
        !appSpeedPidGetState(0, m1) ||
        !appSpeedPidGetState(1, m2)
    )
    {
        emergencyStop();

        return 0;
    }

    constexpr float STOP_SPEED_MMPS = 15.0f;

    if (
        m1.mode != SpeedControlMode::STOP ||
        m2.mode != SpeedControlMode::STOP ||

        m1.pwm != 0 ||
        m2.pwm != 0 ||

        !isfinite(m1.actualMmps) ||
        !isfinite(m2.actualMmps) ||

        fabsf(m1.actualMmps) > STOP_SPEED_MMPS ||
        fabsf(m2.actualMmps) > STOP_SPEED_MMPS
    )
    {
        return 0;
    }

    // -------------------------------------
    // 4. 在同一次 RPC 回调中下发目标
    // -------------------------------------

    const bool m1Accepted =
        appSpeedPidSetTargetMMPS(
            0,
            m1TargetMmps
        );

    if (!m1Accepted)
    {
        emergencyStop();

        return 0;
    }

    const bool m2Accepted =
        appSpeedPidSetTargetMMPS(
            1,
            m2TargetMmps
        );

    if (
        !m2Accepted ||
        !bspMotorIsEnabled() ||
        bspMotorFaultActive()
    )
    {
        // 禁止出现只有一侧电机启动的情况
        emergencyStop();

        return 0;
    }

    // 使用轮速内环，不进入底盘航向模式
    controlMode =
        MotionControlMode::INDIVIDUAL;

    return 1;
}


/*
 * @description : 设置目标转速，兼容 RPM 接口
 * @param motor : 电机编号
 * @param targetRpm : 目标转速，单位 RPM
 * @return : 1 表示成功，0 表示失败
 */
static uint8_t rpcSetSpeedTarget(
    uint8_t motor,
    float targetRpm
)
{
    if (
        !isfinite(targetRpm) ||
        fabsf(targetRpm) > SPEED_PID_MAX_TARGET_RPM
    )
    {
        return 0;
    }

    return rpcSetSpeedTargetMMPS(
        motor,
        targetRpm * RPM_TO_MMPS
    );
}


/*
 * @description : 设置指定电机 PID 参数
 * @param motor : 电机编号
 * @param kp : 比例系数
 * @param ki : 积分系数
 * @param kd : 微分系数
 * @return : 1 表示成功，0 表示失败
 */
static uint8_t rpcSetSpeedPID(
    uint8_t motor,
    float kp,
    float ki,
    float kd
)
{
    if (
        !rpcInitialized ||
        !appSpeedPidIsReady() ||
        controlMode == MotionControlMode::CHASSIS
    )
    {
        return 0;
    }

    return appSpeedPidSetGains(
        motor,
        kp,
        ki,
        kd
    ) ? 1 : 0;
}


/*
 * @description : 获取双轮速度状态
 * @return      : 23 字段 CSV 快照
 */
static String rpcGetSpeedSnapshot()
{
    if (!appSpeedPidIsReady())
    {
        return "";
    }

    return appSpeedPidGetSnapshot();
}


// =====================================================
// 10. 死区前馈参数
// =====================================================

/*
 * @description : 获取双轮死区前馈参数
 * @return      : M1、M2 前馈 PWM 的 CSV 字符串
 */
static String rpcGetDeadzoneFeedforward()
{
    if (
        !rpcInitialized ||
        !appSpeedPidIsReady()
    )
    {
        return "";
    }

    String payload;

    payload.reserve(16);

    payload += String(
        bspMotorGetDeadzonePWM(0)
    );

    payload += ",";

    payload += String(
        bspMotorGetDeadzonePWM(1)
    );

    return payload;
}


/*
 * @description : 设置双轮死区前馈参数
 * @param m1PWM : M1 右轮前馈 PWM
 * @param m2PWM : M2 左轮前馈 PWM
 * @return      : 1 表示成功，0 表示失败
 */
static uint8_t rpcSetDeadzoneFeedforward(
    int16_t m1PWM,
    int16_t m2PWM
)
{
    if (
        !rpcInitialized ||
        !appSpeedPidIsReady() ||
        bspMotorIsEnabled()
    )
    {
        return 0;
    }

    return bspMotorSetDeadzonePWM(
        m1PWM,
        m2PWM
    ) ? 1 : 0;
}


// =====================================================
// 11. 差速底盘运动控制
// =====================================================

/*
 * @description : 设置底盘目标线速度及角速度
 * @param linearMmps : 车体线速度，单位 mm/s
 * @param angularRadps : 车体角速度，单位 rad/s
 * @return : 1 表示成功，0 表示拒绝
 */
static uint8_t rpcChassisSetVelocity(
    float linearMmps,
    float angularRadps,
    uint8_t headingHold
)
{
    if (
        headingHold > 1 ||
        !isfinite(linearMmps) ||
        !isfinite(angularRadps) ||
        fabsf(linearMmps) > CHASSIS_MAX_LINEAR_MMPS ||
        fabsf(angularRadps) > CHASSIS_MAX_ANGULAR_RADPS
    )
    {
        return 0;
    }

    // 零速度指令始终允许停止
    if (
        fabsf(linearMmps) < 0.001f &&
        fabsf(angularRadps) < 0.00001f
    )
    {
        stopAllMotion();

        return 1;
    }

    if (!motionAllowed())
    {
        return 0;
    }

    // 必须先结束单轮控制模式
    if (controlMode == MotionControlMode::INDIVIDUAL)
    {
        return 0;
    }

    if (
        !appChassisSetVelocity(
            linearMmps,
            angularRadps,
            headingHold == 1
        )
    )
    {
        // 换向保护触发时停止双轮，
        // 等待下一次有效速度指令
        ChassisState state = {};

        if (
            !appChassisGetState(state) ||
            !state.active
        )
        {
            stopAllMotion();
        }

        return 0;
    }

    controlMode = MotionControlMode::CHASSIS;

    lastChassisCommandTime = millis();

    return 1;
}


/*
 * @description : 停止差速底盘运动
 * @return      : 1 表示成功
 */
static uint8_t rpcChassisStop()
{
    stopAllMotion();

    return 1;
}


// =====================================================
// 12. 底盘实时状态
// =====================================================


/*
 * @description : 设置航向外环 PID 参数
 * @param kp : 比例增益
 * @param ki : 积分增益
 * @param kd : 微分增益
 * @return   : 1 成功，0 拒绝
 */
static uint8_t rpcChassisSetHeadingPid(
    float kp,
    float ki,
    float kd
)
{
    // 参数设置只能在驱动器关闭时进行
    if (
        !rpcInitialized ||
        bspMotorIsEnabled() ||
        controlMode != MotionControlMode::NONE
    )
    {
        return 0;
    }

    if (
        !isfinite(kp) ||
        !isfinite(ki) ||
        !isfinite(kd) ||
        kp < 0.0f || kp > 5.0f ||
        ki < 0.0f || ki > 2.0f ||
        kd < 0.0f || kd > 1.0f
    )
    {
        return 0;
    }

    return appHeadingPidSetGains(
        kp, ki, kd
    ) ? 1 : 0;
}


/*
 * @description : 追加航向 PID 状态字段
 * @param payload : RPC 字符串
 */
static void appendHeadingSnapshot(String &payload)
{
    HeadingPidState state = {};

    HeadingPidGains gains = {};

    appHeadingPidGetState(state);

    appHeadingPidGetGains(gains);

    payload += ",";
    payload += String(state.active ? 1 : 0);

    payload += ",";
    payload += String(state.targetYawRad, 6);

    payload += ",";
    payload += String(state.actualYawRad, 6);

    payload += ",";
    payload += String(state.errorRad, 6);

    payload += ",";
    payload += String(state.actualAngularRadps, 6);

    payload += ",";
    payload += String(state.integralRadps, 6);

    payload += ",";
    payload += String(state.correctionRadps, 6);

    payload += ",";
    payload += String(state.sampleIntervalMs, 3);

    payload += ",";
    payload += String(gains.kp, 4);

    payload += ",";
    payload += String(gains.ki, 4);

    payload += ",";
    payload += String(gains.kd, 4);
}



/*
 * @description : 追加轮式里程计状态
 * @param payload : 底盘 RPC 快照
 */
static void appendWheelOdomSnapshot(String &payload)
{
    WheelOdomState state = {};

    const bool valid =
        appWheelOdomGetState(state);

    payload += ",";
    payload += String(valid ? 1 : 0);

    payload += ",";
    payload += String(state.xM, 6);

    payload += ",";
    payload += String(state.yM, 6);

    payload += ",";
    payload += String(state.yawRad, 6);

    payload += ",";
    payload += String(state.linearMps, 6);

    payload += ",";
    payload += String(state.angularRadps, 6);

    payload += ",";
    payload += String(state.rightDistanceM, 6);

    payload += ",";
    payload += String(state.leftDistanceM, 6);

    payload += ",";
    payload += String(state.totalDistanceM, 6);

    payload += ",";
    payload += String(state.sampleIntervalMs, 3);
}


/*
 * @description : 获取底盘及轮式里程计状态
 * @return      : 58 字段 CSV 字符串
 */
static String rpcChassisGetState()
{
    if (!rpcInitialized)
    {
        return "";
    }

    ChassisState state = {};

    if (!appChassisGetState(state))
    {
        return "";
    }

    String payload;

    payload.reserve(1024);

    // 1. 当前控制模式
    payload += String(
        static_cast<uint8_t>(controlMode)
    );

    // 2. 底盘控制是否激活
    payload += ",";
    payload += String(state.active ? 1 : 0);

    // 3. 是否发生速度限幅
    payload += ",";
    payload += String(state.limited ? 1 : 0);

    // 4. 是否等待双轮停止
    payload += ",";
    payload += String(state.waitingForStop ? 1 : 0);

    // 5～6. 用户请求速度
    payload += ",";
    payload += String(state.requestedLinearMmps, 3);

    payload += ",";
    payload += String(state.requestedAngularRadps, 5);

    // 7～8. 限幅后的车体目标速度
    payload += ",";
    payload += String(state.targetLinearMmps, 3);

    payload += ",";
    payload += String(state.targetAngularRadps, 5);

    // 9～10. 双轮最终目标速度
    payload += ",";
    payload += String(state.targetRightMmps, 3);

    payload += ",";
    payload += String(state.targetLeftMmps, 3);

    // 11～12. 双轮斜坡目标速度
    payload += ",";
    payload += String(state.rampedRightMmps, 3);

    payload += ",";
    payload += String(state.rampedLeftMmps, 3);

    // 13～14. 双轮实际速度
    payload += ",";
    payload += String(state.actualRightMmps, 3);

    payload += ",";
    payload += String(state.actualLeftMmps, 3);

    // 15～16. 车体实际速度
    payload += ",";
    payload += String(state.actualLinearMmps, 3);

    payload += ",";
    payload += String(state.actualAngularRadps, 5);

    // 17～37. IMU 航向及六轴数据
    appImuAppendSnapshot(payload);

    // 38～48. 航向 PID 状态
    appendHeadingSnapshot(payload);

    // 49～58. 轮式里程计状态
    appendWheelOdomSnapshot(payload);

    return payload;
}


// =====================================================
// 13. Router Bridge 初始化
// =====================================================

/*
 * @description : 注册全部 RPC 方法
 * @return      : true 表示注册成功
 */
// Read-only callback.
// Runs in the Bridge background thread.
// No UART access and no motion state changes.
/*
 * @description : 获取最近一次有效雷达二进制扫描帧
 * @return      : 793字节二进制帧，无有效帧时返回空数据
 */
static MsgPack::bin_t<uint8_t> rpcLidarGetFrame()
{
    MsgPack::bin_t<uint8_t> packet;

    // Allocate before entering the frame lock.
    packet.resize(LidarWire::PACKET_SIZE);

    uint32_t ageMs = 0;

    if (!appLidarCopyFrame(
        packet.data(),
        LidarWire::BODY_SIZE,
        ageMs
    ))
    {
        // Empty binary response means no fresh frame.
        packet.clear();

        return packet;
    }

    LidarWire::writeU32(
        packet.data() + 8,
        ageMs
    );

    const uint32_t checksum =
        LidarWire::crc32(
            packet.data(),
            LidarWire::BODY_SIZE
        );

    LidarWire::writeU32(
        packet.data() + LidarWire::BODY_SIZE,
        checksum
    );

    return packet;
}


/*
 * @description : 获取编码器、轮速PID及底盘统一遥测快照
 * @return      : 版本1统一快照，失败时返回空字符串
 */
static String rpcGetUnifiedTelemetry()
{
    // 复用已经验证的三个快照生成接口。
    // 本接口运行于MCU主控制线程。

    if (!rpcInitialized)
    {
        return "";
    }

    const String encoder =
        rpcGetEncoderSnapshot();

    if (encoder.length() == 0)
    {
        return "";
    }

    const String speed =
        rpcGetSpeedSnapshot();

    if (speed.length() == 0)
    {
        return "";
    }

    const String chassis =
        rpcChassisGetState();

    if (chassis.length() == 0)
    {
        return "";
    }

    // 独立协议：
    // 1|编码器6字段|轮速23字段|底盘58字段
    //
    // 保留原始CSV字段及精度。
    // 不修改现有RPC V11快照格式。

    const size_t length =
        encoder.length() +
        speed.length() +
        chassis.length() + 4;

    // 初始工程限制，避免异常超长报文。
    if (length > 1024)
    {
        return "";
    }

    String payload;

    if (!payload.reserve(length + 1))
    {
        return "";
    }

    payload += "1|";

    payload += encoder;

    payload += "|";

    payload += speed;

    payload += "|";

    payload += chassis;

    if (payload.length() != length)
    {
        return "";
    }

    return payload;
}


/*
 * @description : 初始化并注册Arduino Bridge RPC接口
 * @return      : true表示底盘必需接口注册成功
 */
bool mcuRpcInit()
{
    if (rpcInitialized)
    {
        return true;
    }

    // Bridge已在setup中完成初始化。
    // 此处仅检查通信是否就绪。
    if (!Bridge)
    {
        return false;
    }

    // 后台线程诊断接口
    // 不读取共享状态，不访问外设，不执行 Bridge.call
    Bridge.provide(
        "motor_pid_lab_diag_fast",
        rpcDiagnosticFast
    );

    // 主循环线程诊断接口
    Bridge.provide_safe(
        "motor_pid_lab_diag_safe",
        rpcDiagnosticSafe
    );

    bool registered = true;

    registered &= Bridge.provide_safe(
        RPC_PROTOCOL_VERSION,
        rpcGetProtocolVersion
    );

    registered &= Bridge.provide_safe(
        RPC_ENCODER_COUNTS,
        rpcGetEncoderCounts
    );

    registered &= Bridge.provide_safe(
        RPC_ENCODER_SNAPSHOT,
        rpcGetEncoderSnapshot
    );

    registered &= Bridge.provide_safe(
        RPC_MOTOR_STATE,
        rpcGetMotorState
    );

    registered &= Bridge.provide_safe(
        RPC_MOTOR_ENABLE,
        rpcMotorEnable
    );

    registered &= Bridge.provide_safe(
        RPC_MOTOR_DISABLE,
        rpcMotorDisable
    );

    registered &= Bridge.provide_safe(
        RPC_MOTOR_SET_PWM,
        rpcMotorSetPWM
    );

    registered &= Bridge.provide_safe(
        RPC_MOTOR_STOP,
        rpcMotorStop
    );

    registered &= Bridge.provide_safe(
        RPC_MOTOR_STOP_ALL,
        rpcMotorStopAll
    );

    registered &= Bridge.provide_safe(
        RPC_SPEED_SET_TARGET,
        rpcSetSpeedTarget
    );

    registered &= Bridge.provide_safe(
        RPC_SPEED_SET_TARGET_MMPS,
        rpcSetSpeedTargetMMPS
    );

    registered &= Bridge.provide_safe(
        RPC_SPEED_SET_TARGETS_MMPS,
        rpcSetSpeedTargetsMMPS
    );

    registered &= Bridge.provide_safe(
        RPC_SPEED_SET_PID,
        rpcSetSpeedPID
    );

    registered &= Bridge.provide_safe(
        RPC_SPEED_SNAPSHOT,
        rpcGetSpeedSnapshot
    );

    registered &= Bridge.provide_safe(
        RPC_DEADZONE_GET,
        rpcGetDeadzoneFeedforward
    );

    registered &= Bridge.provide_safe(
        RPC_DEADZONE_SET,
        rpcSetDeadzoneFeedforward
    );

    registered &= Bridge.provide_safe(
        RPC_KEEPALIVE,
        rpcKeepalive
    );

    registered &= Bridge.provide_safe(
        RPC_CHASSIS_SET_VELOCITY,
        rpcChassisSetVelocity
    );

    registered &= Bridge.provide_safe(
        RPC_CHASSIS_STOP,
        rpcChassisStop
    );

    registered &= Bridge.provide_safe(
        RPC_CHASSIS_GET_STATE,
        rpcChassisGetState
    );

    registered &= Bridge.provide_safe(
        RPC_CHASSIS_SET_HEADING_PID,
        rpcChassisSetHeadingPid
    );

    // Optional read-only LiDAR diagnostics.
    // Do not change the mandatory chassis RPC contract.

    const bool lidarRegistered =
        Bridge.provide_safe(
            "uno_q_lidar_get_status",
            appLidarStatusSnapshot
        );

    if (!lidarRegistered)
    {
        Serial.println(
            "[LiDAR] Diagnostic RPC registration failed."
        );
    }

    // Optional binary LiDAR frame endpoint.
    // Do not place encoding on the control loop.
    const bool lidarFrameRegistered =
        Bridge.provide(
            "uno_q_lidar_get_frame",
            rpcLidarGetFrame
        );

    if (!lidarFrameRegistered)
    {
        Serial.println(
            "[LiDAR] Frame RPC registration failed."
        );
    }

    // 新增统一底盘遥测接口。
    // 性能验收阶段不替换原有接口。

    const bool telemetryRegistered =
        Bridge.provide_safe(
            "uno_q_get_telemetry_v1",
            rpcGetUnifiedTelemetry
        );

    if (!telemetryRegistered)
    {
        Serial.println(
            "[Telemetry] Unified RPC registration failed."
        );
    }
    else
    {
        Serial.println(
            "[Telemetry] Unified RPC registered."
        );
    }

    rpcInitialized = registered;

    if (!rpcInitialized)
    {
        emergencyStop();
    }

    return rpcInitialized;
}


// =====================================================
// 14. MCU 本地安全检查
// =====================================================

/*
 * @description : 检查控制超时及驱动器故障
 */
void mcuRpcUpdate()
{
    if (!bspMotorIsEnabled())
    {
        if (
            controlActive ||
            controlMode != MotionControlMode::NONE
        )
        {
            emergencyStop();
        }

        return;
    }

    if (!motionAllowed())
    {
        emergencyStop();

        return;
    }

    // 底盘模块意外退出时结束底盘控制
    if (controlMode == MotionControlMode::CHASSIS)
    {
        ChassisState state = {};

        if (!appChassisGetState(state))
        {
            emergencyStop();

            return;
        }

        if (!state.active)
        {
            stopAllMotion();
        }
    }
}