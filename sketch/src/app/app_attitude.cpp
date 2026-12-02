#include "app_attitude.h"

#include <math.h>


// =====================================================
// 1. 内部状态
// =====================================================

namespace
{

constexpr float PI_F = 3.14159265358979323846f;

constexpr float TWO_PI_F = 2.0f * PI_F;

AttitudeState attitude = {};

bool initialized = false;

uint32_t calibrationStartedMs = 0;

uint32_t lastCalibrationSampleUs = 0;

uint32_t previousSampleUs = 0;

float previousYawRate = 0.0f;


// Welford 在线均值和方差
struct RunningStatistics
{
    uint16_t count;

    float mean[3];

    float m2[3];
};

RunningStatistics statistics = {};


// =====================================================
// 2. 数学工具
// =====================================================

/*
 * @description : 将航向角限制在 [-PI, PI)
 * @param angle : 输入角度，rad
 * @return      : 归一化后的角度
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
 * @description : 清除当前零偏校准样本
 */
void resetCalibrationSamples()
{
    statistics = {};

    attitude.calibrationCount = 0;

    lastCalibrationSampleUs = 0;
}


/*
 * @description : 设置航向模块错误状态
 */
void setError()
{
    attitude.status = AttitudeStatus::ERROR;

    attitude.valid = false;
}


// =====================================================
// 3. 静止状态检测
// =====================================================

/*
 * @description : 检查 IMU 数据是否为有效数值
 * @param data  : IMU 采样
 * @return      : true 表示数据有效
 */
bool isFiniteSample(const ImuData &data)
{
    return
        isfinite(data.ax) &&
        isfinite(data.ay) &&
        isfinite(data.az) &&
        isfinite(data.gx) &&
        isfinite(data.gy) &&
        isfinite(data.gz);
}


/*
 * @description : 判断当前数据是否满足静止校准条件
 * @param data  : IMU 采样
 * @return      : true 表示允许加入校准
 */
bool isStationary(const ImuData &data)
{
    const float accelNorm = sqrtf(
        data.ax * data.ax +
        data.ay * data.ay +
        data.az * data.az
    );

    if (
        accelNorm < ATTITUDE_MIN_ACCEL_NORM ||
        accelNorm > ATTITUDE_MAX_ACCEL_NORM
    )
    {
        return false;
    }

    return
        fabsf(data.gx) <= ATTITUDE_MAX_CALIBRATION_GYRO &&
        fabsf(data.gy) <= ATTITUDE_MAX_CALIBRATION_GYRO &&
        fabsf(data.gz) <= ATTITUDE_MAX_CALIBRATION_GYRO;
}


// =====================================================
// 4. 零偏统计
// =====================================================

/*
 * @description : 使用 Welford 算法更新均值和方差
 * @param data  : IMU 采样
 */
void addCalibrationSample(const ImuData &data)
{
    const float values[3] = {
        data.gx,
        data.gy,
        data.gz
    };

    statistics.count++;

    for (uint8_t i = 0; i < 3; i++)
    {
        const float delta =
            values[i] - statistics.mean[i];

        statistics.mean[i] +=
            delta / statistics.count;

        const float delta2 =
            values[i] - statistics.mean[i];

        statistics.m2[i] +=
            delta * delta2;
    }

    attitude.calibrationCount =
        statistics.count;
}


/*
 * @description : 计算指定轴的样本标准差
 * @param axis  : 轴编号，0~2
 * @return      : 标准差，rad/s
 */
float getStandardDeviation(uint8_t axis)
{
    if (statistics.count < 2)
    {
        return 0.0f;
    }

    const float variance =
        statistics.m2[axis] /
        (statistics.count - 1);

    return sqrtf(fmaxf(0.0f, variance));
}


/*
 * @description : 应用三轴陀螺仪零偏补偿
 * @param data  : IMU 原始采样
 */
void compensateGyroscope(const ImuData &data)
{
    attitude.gyroX =
        data.gx - attitude.gyroBiasX;

    attitude.gyroY =
        data.gy - attitude.gyroBiasY;

    attitude.gyroZ =
        data.gz - attitude.gyroBiasZ;
}


/*
 * @description : 完成静止零偏校准
 * @param data  : 最后一组校准样本
 */
void finishCalibration(const ImuData &data)
{
    attitude.gyroStdX =
        getStandardDeviation(0);

    attitude.gyroStdY =
        getStandardDeviation(1);

    attitude.gyroStdZ =
        getStandardDeviation(2);

    // 校准期间存在明显运动或震动
    if (
        attitude.gyroStdX > ATTITUDE_MAX_CALIBRATION_STD ||
        attitude.gyroStdY > ATTITUDE_MAX_CALIBRATION_STD ||
        attitude.gyroStdZ > ATTITUDE_MAX_CALIBRATION_STD
    )
    {
        resetCalibrationSamples();

        return;
    }

    // 保存三轴零偏
    attitude.gyroBiasX =
        statistics.mean[0];

    attitude.gyroBiasY =
        statistics.mean[1];

    attitude.gyroBiasZ =
        statistics.mean[2];

    compensateGyroscope(data);

    // 将校准完成时的航向定义为零点
    attitude.yawRad = 0.0f;

    attitude.continuousYawRad = 0.0f;

    attitude.sampleInterval = 0.0f;

    attitude.timestampUs =
        data.timestampUs;

    previousSampleUs =
        data.timestampUs;

    previousYawRate =
        ATTITUDE_YAW_SIGN * attitude.gyroZ;

    attitude.calibrated = true;

    attitude.valid = true;

    attitude.status =
        AttitudeStatus::READY;
}


// =====================================================
// 5. 校准过程
// =====================================================

/*
 * @description : 更新静止零偏校准过程
 * @param data  : IMU 最新采样
 */
void updateCalibration(const ImuData &data)
{
    if (!isStationary(data))
    {
        resetCalibrationSamples();

        return;
    }

    if (statistics.count > 0)
    {
        const uint32_t elapsedUs =
            data.timestampUs -
            lastCalibrationSampleUs;

        // 忽略重复时间戳
        if (elapsedUs == 0)
        {
            return;
        }

        // 采样间隔异常，重新累计连续样本
        if (elapsedUs > ATTITUDE_MAX_INTERVAL_US)
        {
            resetCalibrationSamples();
        }
    }

    lastCalibrationSampleUs =
        data.timestampUs;

    addCalibrationSample(data);

    if (
        statistics.count >=
        ATTITUDE_CALIBRATION_SAMPLES
    )
    {
        finishCalibration(data);
    }
}


// =====================================================
// 6. 航向角积分
// =====================================================

/*
 * @description : 使用梯形积分更新航向角
 * @param data  : IMU 最新采样
 */
void integrateYaw(const ImuData &data)
{
    const uint32_t elapsedUs =
        data.timestampUs - previousSampleUs;

    if (elapsedUs == 0)
    {
        return;
    }

    // 防止长时间丢失数据后产生错误积分
    if (elapsedUs > ATTITUDE_MAX_INTERVAL_US)
    {
        setError();

        return;
    }

    const float dt =
        static_cast<float>(elapsedUs) *
        0.000001f;

    compensateGyroscope(data);

    const float yawRate =
        ATTITUDE_YAW_SIGN *
        attitude.gyroZ;

    // 梯形积分
    const float deltaYaw =
        0.5f *
        (previousYawRate + yawRate) *
        dt;

    attitude.continuousYawRad += deltaYaw;

    attitude.yawRad = normalizeAngle(
        attitude.continuousYawRad
    );

    attitude.sampleInterval = dt;

    attitude.timestampUs =
        data.timestampUs;

    previousSampleUs =
        data.timestampUs;

    previousYawRate = yawRate;
}

}


// =====================================================
// 7. 模块初始化
// =====================================================

/*
 * @description : 初始化航向模块并开始零偏校准
 */
void appAttitudeInit()
{
    attitude = {};

    attitude.status =
        AttitudeStatus::CALIBRATING;

    attitude.calibrated = false;

    attitude.valid = false;

    calibrationStartedMs = millis();

    previousSampleUs = 0;

    previousYawRate = 0.0f;

    resetCalibrationSamples();

    initialized = true;
}


// =====================================================
// 8. 更新航向状态
// =====================================================

/*
 * @description : 根据 IMU 采样更新校准或航向积分
 * @param data  : 最新有效 IMU 数据
 */
void appAttitudeUpdate(const ImuData &data)
{
    if (!initialized)
    {
        return;
    }

    appAttitudeCheckTimeout();

    if (attitude.status == AttitudeStatus::ERROR)
    {
        return;
    }

    if (!isFiniteSample(data))
    {
        setError();

        return;
    }

    if (
        attitude.status ==
        AttitudeStatus::CALIBRATING
    )
    {
        updateCalibration(data);

        return;
    }

    if (attitude.status == AttitudeStatus::READY)
    {
        integrateYaw(data);
    }
}


// =====================================================
// 9. 超时检测
// =====================================================

/*
 * @description : 检查零偏校准与数据采样超时
 */
void appAttitudeCheckTimeout()
{
    if (!initialized)
    {
        return;
    }

    if (
        attitude.status ==
        AttitudeStatus::CALIBRATING
    )
    {
        if (
            millis() - calibrationStartedMs >=
            ATTITUDE_CALIBRATION_TIMEOUT_MS
        )
        {
            setError();
        }

        return;
    }

    if (
        attitude.status == AttitudeStatus::READY &&
        micros() - previousSampleUs >
            ATTITUDE_MAX_INTERVAL_US
    )
    {
        setError();
    }
}


// =====================================================
// 10. 状态读取
// =====================================================

/*
 * @description : 获取当前航向解算状态
 * @param state : 输出航向状态
 */
void appAttitudeGetState(AttitudeState &state)
{
    state = attitude;

    if (!initialized)
    {
        state.status = AttitudeStatus::ERROR;

        state.valid = false;
    }
}


/*
 * @description : 检查航向数据是否有效
 * @return      : true 表示航向解算已经就绪
 */
bool appAttitudeIsReady()
{
    return
        initialized &&
        attitude.calibrated &&
        attitude.valid &&
        attitude.status == AttitudeStatus::READY;
}