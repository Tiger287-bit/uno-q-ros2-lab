#include "app_speed_pid.h"
#include "app_wheel_odom.h"

#include "../config.h"
#include "../bsp/bsp_motor.h"
#include "../bsp/bsp_encoder.h"

#include <math.h>

// =====================================================
// 1. PID 内部状态
// =====================================================

namespace
{

struct MotorPidInternal
{
    MotorSpeedState state;

    // 用户请求的最终目标速度
    float requestedTargetMmps;

    // PID 历史状态
    float previousError;
    float previousActual;
    float filteredDerivative;

    // 不包含前馈的 PID 累计输出
    float pwmOutput;
};

MotorPidInternal motorPid[MOTOR_COUNT] = {};

int32_t previousEncoderCount[MOTOR_COUNT] = {};

uint32_t lastUpdateTime = 0;

float lastSampleIntervalMs = 0.0f;

bool encoderBaselineValid = false;

// 里程计在第一次成功采样时建立原点
bool wheelOdomStarted = false;

bool initialized = false;

// =====================================================
// 2. 数值处理
// =====================================================

/*
 * @description : 浮点数限幅
 * @param value   : 输入数值
 * @param minimum : 最小值
 * @param maximum : 最大值
 * @return        : 限幅后的数值
 */
float clampFloat(
    float value,
    float minimum,
    float maximum
)
{
    if (value < minimum)
    {
        return minimum;
    }

    if (value > maximum)
    {
        return maximum;
    }

    return value;
}

/*
 * @description : RPM 转换为 mm/s
 * @param rpm   : 电机转速
 * @return      : 车轮线速度
 */
float rpmToMmps(float rpm)
{
    return rpm * RPM_TO_MMPS;
}

/*
 * @description : mm/s 转换为 RPM
 * @param mmps  : 车轮线速度
 * @return      : 电机转速
 */
float mmpsToRpm(float mmps)
{
    return mmps / RPM_TO_MMPS;
}

/*
 * @description : 计算编码器增量并处理计数回绕
 * @param current  : 当前累计计数
 * @param previous : 上一次累计计数
 * @return         : 有符号计数增量
 */
int32_t calculateEncoderDelta(
    int32_t current,
    int32_t previous
)
{
    const uint32_t delta =
        static_cast<uint32_t>(current) -
        static_cast<uint32_t>(previous);

    int64_t signedDelta = delta;

    if (delta > 0x7FFFFFFFUL)
    {
        signedDelta -= 0x100000000LL;
    }

    return static_cast<int32_t>(signedDelta);
}

// =====================================================
// 3. PID 状态管理
// =====================================================

/*
 * @description : 清除指定电机 PID 历史状态
 * @param motor : 电机编号
 */
void resetController(uint8_t motor)
{
    MotorPidInternal &pid = motorPid[motor];

    pid.requestedTargetMmps = 0.0f;

    pid.state.targetMmps = 0.0f;

    pid.previousError = 0.0f;

    pid.previousActual = pid.state.actualMmps;

    pid.filteredDerivative = 0.0f;

    pid.pwmOutput = 0.0f;
}

/*
 * @description : 同步 mm/s 与 RPM 速度状态
 * @param state : 电机速度状态
 */
void synchronizeSpeedState(MotorSpeedState &state)
{
    state.targetRpm =
        mmpsToRpm(state.targetMmps);

    state.actualRpm =
        mmpsToRpm(state.actualMmps);

    state.errorMmps =
        state.mode == SpeedControlMode::PID
        ? state.targetMmps - state.actualMmps
        : 0.0f;

    state.errorRpm =
        mmpsToRpm(state.errorMmps);
}

/*
 * @description : 停止双轮并关闭驱动器
 */
void safetyStop()
{
    appSpeedPidStopAll();

    bspMotorDisable();
}

}

// =====================================================
// 4. 模块初始化
// =====================================================

/*
 * @description : 初始化编码器采样和双轮 PID
 * @return      : true 表示初始化成功
 */
bool appSpeedPidInit()
{
    int32_t m1Count = 0;
    int32_t m2Count = 0;

    if (!bspEncoderGetCounts(m1Count, m2Count))
    {
        return false;
    }

    previousEncoderCount[0] = m1Count;
    previousEncoderCount[1] = m2Count;

    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        MotorPidInternal &pid = motorPid[i];

        pid.state = {};

        pid.state.mode = SpeedControlMode::STOP;

        pid.state.kp = SPEED_PID_DEFAULT_KP;
        pid.state.ki = SPEED_PID_DEFAULT_KI;
        pid.state.kd = SPEED_PID_DEFAULT_KD;

        resetController(i);
    }

    lastUpdateTime = micros();

    wheelOdomStarted = false;

    lastSampleIntervalMs = 0.0f;

    encoderBaselineValid = true;

    initialized = true;

    return true;
}

// =====================================================
// 5. 设置目标线速度
// =====================================================

/*
 * @description : 设置指定电机最终目标线速度
 * @param motor      : 电机编号
 * @param targetMmps : 目标速度，单位 mm/s
 * @return           : true 表示设置成功
 */
bool appSpeedPidSetTargetMMPS(
    uint8_t motor,
    float targetMmps
)
{
    if (!initialized || motor >= MOTOR_COUNT)
    {
        return false;
    }

    if (
        !isfinite(targetMmps) ||
        fabsf(targetMmps) > SPEED_PID_MAX_TARGET_MMPS
    )
    {
        return false;
    }

    // 零目标直接停止，不经过速度斜坡
    if (fabsf(targetMmps) < 0.001f)
    {
        appSpeedPidStop(motor);

        return true;
    }

    if (
        !bspMotorIsEnabled() ||
        bspMotorFaultActive() ||
        !encoderBaselineValid
    )
    {
        return false;
    }

    MotorPidInternal &pid = motorPid[motor];

    // 闭环运行时禁止直接反向
    if (
        pid.state.mode == SpeedControlMode::PID &&
        pid.requestedTargetMmps * targetMmps < 0.0f
    )
    {
        return false;
    }

    // 切换控制模式时重新初始化控制器
    if (pid.state.mode != SpeedControlMode::PID)
    {
        resetController(motor);

        pid.state.pwm = 0;

        bspMotorSetPWM(motor, 0);

        // 初始化误差，避免已有转速产生比例冲击
        pid.previousError = -pid.state.actualMmps;
    }

    pid.state.mode = SpeedControlMode::PID;

    // 最终目标由速度斜坡逐渐到达
    pid.requestedTargetMmps = targetMmps;

    synchronizeSpeedState(pid.state);

    return true;
}

// =====================================================
// 6. RPM 兼容接口
// =====================================================

/*
 * @description : 设置指定电机目标转速
 * @param motor     : 电机编号
 * @param targetRpm : 目标转速
 * @return          : true 表示设置成功
 */
bool appSpeedPidSetTargetRPM(
    uint8_t motor,
    float targetRpm
)
{
    if (
        !isfinite(targetRpm) ||
        fabsf(targetRpm) > SPEED_PID_MAX_TARGET_RPM
    )
    {
        return false;
    }

    return appSpeedPidSetTargetMMPS(
        motor,
        rpmToMmps(targetRpm)
    );
}

// =====================================================
// 7. PID 参数设置
// =====================================================

/*
 * @description : 更新指定电机 PID 参数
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
)
{
    if (!initialized || motor >= MOTOR_COUNT)
    {
        return false;
    }

    if (
        !isfinite(kp) ||
        !isfinite(ki) ||
        !isfinite(kd)
    )
    {
        return false;
    }

    if (
        kp < 0.0f || kp > SPEED_PID_MAX_KP ||
        ki < 0.0f || ki > SPEED_PID_MAX_KI ||
        kd < 0.0f || kd > SPEED_PID_MAX_KD
    )
    {
        return false;
    }

    MotorPidInternal &pid = motorPid[motor];

    pid.state.kp = kp;
    pid.state.ki = ki;
    pid.state.kd = kd;

    pid.previousError = pid.state.errorMmps;

    pid.previousActual = pid.state.actualMmps;

    pid.filteredDerivative = 0.0f;

    return true;
}

// =====================================================
// 8. 开环 PWM 控制
// =====================================================

/*
 * @description : 设置电机开环 PWM
 * @param motor : 电机编号
 * @param pwm   : 有符号 PWM
 * @return      : true 表示设置成功
 */
bool appSpeedPidSetOpenLoopPWM(
    uint8_t motor,
    int16_t pwm
)
{
    if (!initialized || motor >= MOTOR_COUNT)
    {
        return false;
    }

    if (
        pwm < -MOTOR_PWM_MAX ||
        pwm > MOTOR_PWM_MAX
    )
    {
        return false;
    }

    if (pwm == 0)
    {
        appSpeedPidStop(motor);

        return true;
    }

    if (
        !bspMotorIsEnabled() ||
        bspMotorFaultActive() ||
        !encoderBaselineValid
    )
    {
        return false;
    }

    MotorPidInternal &pid = motorPid[motor];

    resetController(motor);

    pid.state.mode = SpeedControlMode::PWM;

    pid.state.targetMmps = 0.0f;

    pid.state.pwm = pwm;

    synchronizeSpeedState(pid.state);

    // 开环模式不进行死区前馈
    bspMotorSetPWM(motor, pwm);

    if (!bspMotorIsEnabled())
    {
        safetyStop();

        return false;
    }

    return true;
}

// =====================================================
// 9. 电机停止
// =====================================================

/*
 * @description : 停止指定电机
 * @param motor : 电机编号
 */
void appSpeedPidStop(uint8_t motor)
{
    if (motor >= MOTOR_COUNT)
    {
        return;
    }

    MotorPidInternal &pid = motorPid[motor];

    pid.state.mode = SpeedControlMode::STOP;

    pid.state.targetMmps = 0.0f;

    pid.state.pwm = 0;

    resetController(motor);

    synchronizeSpeedState(pid.state);

    bspMotorSetPWM(motor, 0);
}

/*
 * @description : 停止全部电机
 */
void appSpeedPidStopAll()
{
    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        appSpeedPidStop(i);
    }
}

// =====================================================
// 10. 编码器速度计算
// =====================================================

/*
 * @description : 根据编码器增量计算车轮速度
 * @param motor      : 电机编号
 * @param deltaCount : 编码器增量
 * @param dt         : 实际采样间隔，单位 s
 */
static void updateMotorSpeed(
    uint8_t motor,
    int32_t deltaCount,
    float dt
)
{
    MotorSpeedState &state = motorPid[motor].state;

    const float rawSpeed =
        static_cast<float>(deltaCount) *
        ENCODER_DISTANCE_MM / dt;

    // 一阶低通滤波
    state.actualMmps +=
        SPEED_PID_FILTER_ALPHA *
        (rawSpeed - state.actualMmps);

    synchronizeSpeedState(state);
}

// =====================================================
// 11. 目标速度斜坡
// =====================================================

/*
 * @description : 限制目标速度变化率
 * @param motor : 电机编号
 * @param dt    : 实际控制周期，单位 s
 */
static void updateTargetRamp(
    uint8_t motor,
    float dt
)
{
    MotorPidInternal &pid = motorPid[motor];

    if (pid.state.mode != SpeedControlMode::PID)
    {
        return;
    }

    const float maxStep =
        SPEED_PID_ACCELERATION_MMPS2 * dt;

    const float difference =
        pid.requestedTargetMmps -
        pid.state.targetMmps;

    pid.state.targetMmps += clampFloat(
        difference,
        -maxStep,
        maxStep
    );

    synchronizeSpeedState(pid.state);
}

// =====================================================
// 12. 死区前馈计算
// =====================================================

/*
 * @description : 根据斜坡目标计算有符号死区前馈
 * @param motor      : 电机编号
 * @param targetMmps : 当前斜坡目标速度
 * @return           : 死区前馈 PWM
 */
static float calculateFeedforward(
    uint8_t motor,
    float targetMmps
)
{
    if (fabsf(targetMmps) < 0.001f)
    {
        return 0.0f;
    }

    const float deadzonePWM =
        static_cast<float>(
            bspMotorGetDeadzonePWM(motor)
        );

    // 随目标速度逐渐投入前馈
    const float ratio = clampFloat(
        fabsf(targetMmps) /
        SPEED_PID_FEEDFORWARD_RAMP_MMPS,
        0.0f,
        1.0f
    );

    const float feedforward =
        deadzonePWM * ratio;

    return targetMmps > 0.0f
        ? feedforward
        : -feedforward;
}

// =====================================================
// 13. 增量式 PID
// =====================================================

/*
 * @description : 执行指定电机增量式速度 PID
 * @param motor : 电机编号
 * @param dt    : 实际控制周期，单位 s
 */
static void calculateIncrementalPID(
    uint8_t motor,
    float dt
)
{
    MotorPidInternal &pid = motorPid[motor];

    MotorSpeedState &state = pid.state;

    if (state.mode != SpeedControlMode::PID)
    {
        return;
    }

    const float error = state.errorMmps;

    // 保留现有 PID 参数的 RPM 量纲
    const float deltaP =
        state.kp *
        (error - pid.previousError) /
        RPM_TO_MMPS;

    const float deltaI =
        state.ki *
        error *
        dt /
        RPM_TO_MMPS;

    // 测量值微分
    const float derivative =
        (state.actualMmps - pid.previousActual) / dt;

    const float previousDerivative =
        pid.filteredDerivative;

    pid.filteredDerivative +=
        SPEED_PID_DERIVATIVE_ALPHA *
        (derivative - pid.filteredDerivative);

    const float deltaD =
        -state.kd *
        (pid.filteredDerivative - previousDerivative) /
        RPM_TO_MMPS;

    // PID 累计值不包含死区前馈
    const float output =
        pid.pwmOutput +
        deltaP +
        deltaI +
        deltaD;

    const float feedforwardPWM =
        calculateFeedforward(
            motor,
            state.targetMmps
        );

    // 允许 PID 抵消前馈
    // 但最终输出不允许与目标方向相反
    const float minimum =
        state.targetMmps > 0.0f
        ? -feedforwardPWM
        : -SPEED_PID_PWM_LIMIT - feedforwardPWM;

    const float maximum =
        state.targetMmps > 0.0f
        ? SPEED_PID_PWM_LIMIT - feedforwardPWM
        : -feedforwardPWM;

    pid.pwmOutput = clampFloat(
        output,
        minimum,
        maximum
    );

    // 最终 PWM = PID 调节量 + 死区前馈
    const float appliedPWM = clampFloat(
        pid.pwmOutput + feedforwardPWM,
        -SPEED_PID_PWM_LIMIT,
        SPEED_PID_PWM_LIMIT
    );

    state.pwm = static_cast<int16_t>(
        lroundf(appliedPWM)
    );

    pid.previousError = error;

    pid.previousActual = state.actualMmps;

    bspMotorSetPWM(motor, state.pwm);

    if (!bspMotorIsEnabled())
    {
        state.pwm = 0;
    }
}

// =====================================================
// 14. 周期性速度控制
// =====================================================

/*
 * @description : 更新编码器、速度斜坡及 PID 控制
 */
void appSpeedPidUpdate()
{
    if (!initialized)
    {
        return;
    }

    const uint32_t currentTime = micros();

    const uint32_t elapsedUs =
        currentTime - lastUpdateTime;

    if (elapsedUs < SPEED_PID_INTERVAL_US)
    {
        return;
    }

    lastUpdateTime = currentTime;

    const float dt = elapsedUs / 1000000.0f;

    lastSampleIntervalMs = dt * 1000.0f;

    int32_t currentCount[MOTOR_COUNT] = {};

    if (!bspEncoderGetCounts(
        currentCount[0],
        currentCount[1]
    ))
    {
        encoderBaselineValid = false;

        // 里程计失去连续采样基准
        appWheelOdomInvalidate();

        safetyStop();

        return;
    }

    // 首次成功采样时建立里程计原点
    // 不积分 MCU 初始化阶段的编码器变化
    const bool odomHadBaseline = wheelOdomStarted;

    if (!wheelOdomStarted)
    {
        appWheelOdomInit(
            WHEEL_DIAMETER,
            WHEEL_BASE,
            ENCODER_CPR
        );

        wheelOdomStarted = true;
    }

    // 编码器异常恢复后重新建立基准
    if (!encoderBaselineValid)
    {
        for (uint8_t i = 0; i < MOTOR_COUNT; i++)
        {
            previousEncoderCount[i] = currentCount[i];

            motorPid[i].state.actualMmps = 0.0f;

            synchronizeSpeedState(motorPid[i].state);
        }

        encoderBaselineValid = true;

        return;
    }

    // 速度环和里程计共享编码器增量
    int32_t deltaCounts[MOTOR_COUNT] = {};

    // 更新双轮速度反馈
    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        deltaCounts[i] =
            calculateEncoderDelta(
                currentCount[i],
                previousEncoderCount[i]
            );

        previousEncoderCount[i] = currentCount[i];

        updateMotorSpeed(
            i,
            deltaCounts[i],
            dt
        );
    }

    // 更新轮式里程计
    // M1 为右轮，M2 为左轮
    // 驱动器关闭时也必须计算位姿
    if (odomHadBaseline)
    {
        appWheelOdomUpdate(
            deltaCounts[0],
            deltaCounts[1],
            dt
        );
    }

    // 控制周期异常或驱动器故障
    if (
        elapsedUs > SPEED_PID_MAX_INTERVAL_US ||
        bspMotorFaultActive()
    )
    {
        safetyStop();

        return;
    }

    if (!bspMotorIsEnabled())
    {
        appSpeedPidStopAll();

        return;
    }

    // 更新双轮速度闭环
    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        updateTargetRamp(i, dt);

        calculateIncrementalPID(i, dt);

        if (!bspMotorIsEnabled())
        {
            safetyStop();

            return;
        }
    }
}

// =====================================================
// 15. 状态读取
// =====================================================

/*
 * @description : 获取指定电机实时状态
 * @param motor : 电机编号
 * @param state : 输出状态
 * @return      : true 表示读取成功
 */
bool appSpeedPidGetState(
    uint8_t motor,
    MotorSpeedState &state
)
{
    if (!initialized || motor >= MOTOR_COUNT)
    {
        return false;
    }

    state = motorPid[motor].state;

    return true;
}

// =====================================================
// 16. 速度快照
// =====================================================

/*
 * @description : 获取双轮速度状态
 *                保持原有 23 字段 CSV 格式
 * @return      : 速度状态字符串
 */
String appSpeedPidGetSnapshot()
{
    if (!appSpeedPidIsReady())
    {
        return "";
    }

    String payload;

    payload.reserve(384);

    payload += String(lastSampleIntervalMs, 3);

    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        const MotorSpeedState &state =
            motorPid[i].state;

        payload += ",";
        payload += String(
            static_cast<uint8_t>(state.mode)
        );

        // mm/s
        payload += ",";
        payload += String(state.targetMmps, 3);

        payload += ",";
        payload += String(state.actualMmps, 3);

        payload += ",";
        payload += String(state.errorMmps, 3);

        // RPM
        payload += ",";
        payload += String(state.targetRpm, 3);

        payload += ",";
        payload += String(state.actualRpm, 3);

        payload += ",";
        payload += String(state.errorRpm, 3);

        // 实际下发 PWM
        payload += ",";
        payload += String(state.pwm);

        // PID 参数
        payload += ",";
        payload += String(state.kp, 4);

        payload += ",";
        payload += String(state.ki, 4);

        payload += ",";
        payload += String(state.kd, 4);
    }

    return payload;
}

// =====================================================
// 17. 模块状态
// =====================================================

/*
 * @description : 检查速度 PID 模块是否就绪
 * @return      : true 表示已经就绪
 */
bool appSpeedPidIsReady()
{
    return initialized && encoderBaselineValid;
}