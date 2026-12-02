#include "app_heading_pid.h"

#include <math.h>


// =====================================================
// 1. 内部运行状态
// =====================================================

namespace
{

constexpr float PI_F =
    3.14159265358979323846f;

constexpr float TWO_PI_F =
    2.0f * PI_F;

HeadingPidGains headingGains = {
    HEADING_PID_DEFAULT_KP,
    HEADING_PID_DEFAULT_KI,
    HEADING_PID_DEFAULT_KD
};

HeadingPidState headingState = {};

uint32_t lastUpdateUs = 0;


// =====================================================
// 2. 数学工具
// =====================================================

/*
 * @description : 对数值进行限幅
 * @param value : 输入值
 * @param minimum : 最小值
 * @param maximum : 最大值
 * @return : 限幅后的值
 */
float clampValue(
    float value,
    float minimum,
    float maximum
)
{
    return fmaxf(
        minimum,
        fminf(value, maximum)
    );
}


/*
 * @description : 将角度归一化到 [-PI, PI)
 * @param angle : 输入角度，rad
 * @return : 归一化角度
 */
float normalizeAngle(float angle)
{
    angle = fmodf(angle + PI_F, TWO_PI_F);

    if (angle < 0.0f)
    {
        angle += TWO_PI_F;
    }

    return angle - PI_F;
}


/*
 * @description : 验证 PID 参数
 * @param value : PID 参数
 * @return : true 表示参数有效
 */
bool validGain(float value)
{
    return
        isfinite(value) &&
        value >= 0.0f;
}

}


// =====================================================
// 3. 模块初始化
// =====================================================

/*
 * @description : 初始化航向 PID 控制器
 */
void appHeadingPidInit()
{
    headingGains.kp =
        HEADING_PID_DEFAULT_KP;

    headingGains.ki =
        HEADING_PID_DEFAULT_KI;

    headingGains.kd =
        HEADING_PID_DEFAULT_KD;

    appHeadingPidStop();
}


// =====================================================
// 4. PID 参数设置
// =====================================================

/*
 * @description : 设置航向 PID 参数
 */
bool appHeadingPidSetGains(
    float kp,
    float ki,
    float kd
)
{
    // 仅允许在控制器停止时修改参数
    if (headingState.active)
    {
        return false;
    }

    if (
        !validGain(kp) ||
        !validGain(ki) ||
        !validGain(kd)
    )
    {
        return false;
    }

    headingGains.kp = kp;

    headingGains.ki = ki;

    headingGains.kd = kd;

    return true;
}


// =====================================================
// 5. 启动航向保持
// =====================================================

/*
 * @description : 捕获当前航向作为目标航向
 */
bool appHeadingPidStart(
    bool imuValid,
    float yawRad,
    uint32_t nowUs
)
{
    // 防止重复启动导致目标航向不断被重置
    if (headingState.active)
    {
        return false;
    }

    appHeadingPidStop();

    if (
        !imuValid ||
        !isfinite(yawRad)
    )
    {
        return false;
    }

    headingState.targetYawRad =
        normalizeAngle(yawRad);

    headingState.actualYawRad =
        headingState.targetYawRad;

    headingState.errorRad = 0.0f;

    headingState.active = true;

    lastUpdateUs = nowUs;

    return true;
}


// =====================================================
// 6. 航向 PID 周期更新
// =====================================================

/*
 * @description : 根据航向误差计算角速度补偿
 */
bool appHeadingPidUpdate(
    bool imuValid,
    float yawRad,
    float yawRateRadps,
    float angularLimitRadps,
    uint32_t nowUs
)
{
    if (!headingState.active)
    {
        return false;
    }

    // 数据异常时立即清除控制器
    if (
        !imuValid ||
        !isfinite(yawRad) ||
        !isfinite(yawRateRadps) ||
        !isfinite(angularLimitRadps) ||
        angularLimitRadps < 0.0f
    )
    {
        appHeadingPidStop();

        return false;
    }

    const uint32_t elapsedUs =
        nowUs - lastUpdateUs;

    // 控制周期异常
    if (
        elapsedUs >
        HEADING_PID_MAX_INTERVAL_US
    )
    {
        appHeadingPidStop();

        return false;
    }

    // 根据底盘速度余量动态限幅
    const float limit = fminf(
        angularLimitRadps,
        HEADING_PID_MAX_CORRECTION_RADPS
    );

    // 即使未达到控制周期，也必须遵守最新限幅
    headingState.correctionRadps =
        clampValue(
            headingState.correctionRadps,
            -limit,
            limit
        );

    headingState.integralRadps =
        clampValue(
            headingState.integralRadps,
            -limit,
            limit
        );

    if (
        elapsedUs <
        HEADING_PID_INTERVAL_US
    )
    {
        return true;
    }

    lastUpdateUs = nowUs;

    const float dt =
        static_cast<float>(elapsedUs) *
        0.000001f;

    headingState.sampleIntervalMs =
        dt * 1000.0f;

    // -------------------------------------
    // 6.1 航向误差
    // -------------------------------------

    headingState.actualYawRad =
        normalizeAngle(yawRad);

    headingState.actualAngularRadps =
        yawRateRadps;

    headingState.errorRad =
        normalizeAngle(
            headingState.targetYawRad -
            headingState.actualYawRad
        );

    const float error =
        headingState.errorRad;

    // -------------------------------------
    // 6.2 比例项
    // -------------------------------------

    const float proportional =
        headingGains.kp * error;

    // -------------------------------------
    // 6.3 微分项
    // -------------------------------------

    // 直接使用 IMU 角速度作为航向变化率
    const float derivative =
        -headingGains.kd *
        yawRateRadps;

    // -------------------------------------
    // 6.4 积分项
    // -------------------------------------

    if (
        headingGains.ki == 0.0f ||
        limit == 0.0f
    )
    {
        headingState.integralRadps = 0.0f;
    }
    else
    {
        const float candidateIntegral =
            clampValue(
                headingState.integralRadps +
                headingGains.ki * error * dt,
                -limit,
                limit
            );

        const float candidateOutput =
            proportional +
            candidateIntegral +
            derivative;

        // 条件积分抗饱和
        const bool saturatingPositive =
            candidateOutput > limit &&
            error > 0.0f;

        const bool saturatingNegative =
            candidateOutput < -limit &&
            error < 0.0f;

        if (
            !saturatingPositive &&
            !saturatingNegative
        )
        {
            headingState.integralRadps =
                candidateIntegral;
        }
    }

    // -------------------------------------
    // 6.5 PID 输出
    // -------------------------------------

    const float output =
        proportional +
        headingState.integralRadps +
        derivative;

    if (!isfinite(output))
    {
        appHeadingPidStop();

        return false;
    }

    headingState.correctionRadps =
        clampValue(
            output,
            -limit,
            limit
        );

    return true;
}


// =====================================================
// 7. 停止航向控制
// =====================================================

/*
 * @description : 清除航向目标及 PID 运行状态
 */
void appHeadingPidStop()
{
    headingState = {};

    lastUpdateUs = 0;
}


// =====================================================
// 8. 状态读取
// =====================================================

/*
 * @description : 获取航向 PID 运行状态
 */
void appHeadingPidGetState(
    HeadingPidState &state
)
{
    state = headingState;
}


/*
 * @description : 获取航向 PID 参数
 */
void appHeadingPidGetGains(
    HeadingPidGains &gains
)
{
    gains = headingGains;
}


// =====================================================
// 9. 动态角速度限幅
// =====================================================

/*
 * @description : 根据轮速余量计算角速度补偿上限
 */
float appHeadingPidCalculateLimit(
    float linearMmps,
    float wheelBaseMm,
    float maxWheelMmps
)
{
    if (
        !isfinite(linearMmps) ||
        !isfinite(wheelBaseMm) ||
        !isfinite(maxWheelMmps) ||
        wheelBaseMm <= 0.0f ||
        maxWheelMmps <= 0.0f
    )
    {
        return 0.0f;
    }

    const float speed =
        fabsf(linearMmps);

    // 防止直线保持过程中某侧车轮反向
    const float directionLimit =
        2.0f * speed /
        wheelBaseMm;

    // 防止补偿后轮速超过最大允许速度
    const float speedLimit =
        2.0f *
        fmaxf(
            0.0f,
            maxWheelMmps - speed
        ) /
        wheelBaseMm;

    return fminf(
        HEADING_PID_MAX_CORRECTION_RADPS,
        fminf(
            directionLimit,
            speedLimit
        )
    );
}