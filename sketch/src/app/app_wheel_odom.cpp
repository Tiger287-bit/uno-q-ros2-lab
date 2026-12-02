#include "app_wheel_odom.h"

#include <math.h>


namespace
{

constexpr float PI_F =
    3.14159265358979323846f;

constexpr float TWO_PI_F =
    2.0f * PI_F;

// 最大允许采样间隔 50 ms
constexpr float MAX_INTERVAL_S = 0.05f;

WheelOdomState odom = {};

float distancePerCountM = 0.0f;

float wheelBaseM = 0.0f;

bool initialized = false;


/*
 * @description : 将航向角归一化至 [-π, π)
 * @param angle : 输入角度，单位 rad
 * @return : 归一化后的角度
 */
float normalizeAngle(float angle)
{
    angle = fmodf(
        angle + PI_F,
        TWO_PI_F
    );

    if (angle < 0.0f)
    {
        angle += TWO_PI_F;
    }

    return angle - PI_F;
}

}


// =====================================================
// 1. 初始化
// =====================================================

bool appWheelOdomInit(
    float wheelDiameterM,
    float baseM,
    uint32_t encoderCPR
)
{
    initialized = false;

    odom = {};

    if (
        !isfinite(wheelDiameterM) ||
        !isfinite(baseM) ||
        wheelDiameterM <= 0.0f ||
        baseM <= 0.0f ||
        encoderCPR == 0
    )
    {
        return false;
    }

    distancePerCountM =
        PI_F * wheelDiameterM /
        static_cast<float>(encoderCPR);

    wheelBaseM = baseM;

    initialized = true;

    appWheelOdomReset();

    return true;
}


// =====================================================
// 2. 失效与重置
// =====================================================

void appWheelOdomInvalidate()
{
    odom.valid = false;

    odom.linearMps = 0.0f;

    odom.angularRadps = 0.0f;
}


void appWheelOdomReset()
{
    odom = {};

    odom.valid = initialized;
}


// =====================================================
// 3. 差速里程计更新
// =====================================================

bool appWheelOdomUpdate(
    int32_t rightDelta,
    int32_t leftDelta,
    float dt
)
{
    if (!initialized || !odom.valid)
    {
        return false;
    }

    if (
        !isfinite(dt) ||
        dt <= 0.0f ||
        dt > MAX_INTERVAL_S
    )
    {
        appWheelOdomInvalidate();

        return false;
    }

    // -----------------------------------------
    // 3.1 双轮实际位移
    // -----------------------------------------

    const float rightM =
        rightDelta * distancePerCountM;

    const float leftM =
        leftDelta * distancePerCountM;

    // -----------------------------------------
    // 3.2 车体中心位移与航向增量
    // -----------------------------------------

    const float deltaDistance =
        (rightM + leftM) * 0.5f;

    const float deltaYaw =
        (rightM - leftM) / wheelBaseM;

    // -----------------------------------------
    // 3.3 圆弧积分
    // -----------------------------------------

    const float halfYaw =
        deltaYaw * 0.5f;

    const float sinc =
        fabsf(halfYaw) < 0.00001f

        ? 1.0f

        : sinf(halfYaw) / halfYaw;

    const float middleYaw =
        odom.yawRad + halfYaw;

    const float displacement =
        deltaDistance * sinc;

    odom.xM +=
        displacement * cosf(middleYaw);

    odom.yM +=
        displacement * sinf(middleYaw);

    odom.yawRad = normalizeAngle(
        odom.yawRad + deltaYaw
    );

    // -----------------------------------------
    // 3.4 更新实际运动速度
    // -----------------------------------------

    odom.linearMps =
        deltaDistance / dt;

    odom.angularRadps =
        deltaYaw / dt;

    // -----------------------------------------
    // 3.5 更新累计里程
    // -----------------------------------------

    odom.rightDistanceM += rightM;

    odom.leftDistanceM += leftM;

    odom.totalDistanceM +=
        fabsf(deltaDistance);

    odom.sampleIntervalMs =
        dt * 1000.0f;

    return true;
}


// =====================================================
// 4. 状态读取
// =====================================================

bool appWheelOdomGetState(
    WheelOdomState &state
)
{
    state = odom;

    return initialized && odom.valid;
}