#include "app_imu.h"

#include <zephyr/kernel.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/atomic.h>

#include "../bsp/bsp_motor.h"


// =====================================================
// 1. Zephyr 线程对象
// =====================================================

K_THREAD_STACK_DEFINE(
    imuThreadStack,
    IMU_THREAD_STACK_SIZE
);

static struct k_thread imuThreadData;

static k_tid_t imuThreadId = nullptr;


// =====================================================
// 2. 模块内部状态
// =====================================================

namespace
{

// 控制线程负责写入
atomic_t driverEnabled = ATOMIC_INIT(0);

// 每次驱动器从关闭变为使能时递增
atomic_t motionEpoch = ATOMIC_INIT(0);


// IMU 线程负责写入，其他线程只读取
struct ImuCache
{
    ImuRuntimeState state;

    bool hasSample;

    uint32_t lastSampleMs;
};

ImuCache sharedCache = {};

struct k_spinlock snapshotLock = {};

bool threadCreated = false;


// =====================================================
// 3. 线程安全快照
// =====================================================

/*
 * @description : 发布 IMU 数据快照
 * @param cache : 待发布的数据
 */
void publishSnapshot(const ImuCache &cache)
{
    const k_spinlock_key_t key =
        k_spin_lock(&snapshotLock);

    sharedCache = cache;

    k_spin_unlock(
        &snapshotLock,
        key
    );
}


/*
 * @description : 读取 IMU 数据快照
 * @param cache : 输出数据
 */
void readSnapshot(ImuCache &cache)
{
    const k_spinlock_key_t key =
        k_spin_lock(&snapshotLock);

    cache = sharedCache;

    k_spin_unlock(
        &snapshotLock,
        key
    );
}


/*
 * @description : 检查驱动器是否已经使能
 * @return      : true 表示驱动器使能
 */
bool isDriverEnabled()
{
    return atomic_get(
        &driverEnabled
    ) != 0;
}


// =====================================================
// 4. 校准状态管理
// =====================================================

/*
 * @description : 暂停校准并清除尚未完成的航向参考
 * @param cache : IMU 线程本地数据
 */
void pauseCalibration(ImuCache &cache)
{
    cache.state.status =
        ImuRuntimeStatus::PAUSED;

    cache.state.calibrated = false;

    cache.state.valid = false;

    cache.state.attitude = {};

    cache.hasSample = false;

    cache.state.ageMs = -1;
}


/*
 * @description : 开始新的静止零偏校准
 * @param cache : IMU 线程本地数据
 */
void startCalibration(ImuCache &cache)
{
    appAttitudeInit();

    cache.state.status =
        ImuRuntimeStatus::CALIBRATING;

    cache.state.calibrated = false;

    cache.state.valid = false;

    cache.state.attitude = {};

    cache.hasSample = false;

    cache.state.ageMs = -1;
}


/*
 * @description : 检查校准期间是否发生驱动器使能
 * @param epoch : 开始校准时的运动序号
 * @return      : true 表示本次校准应当取消
 */
bool calibrationInterrupted(
    atomic_val_t epoch
)
{
    return
        isDriverEnabled() ||
        atomic_get(&motionEpoch) != epoch;
}


/*
 * @description : 将航向解算状态同步到本地缓存
 * @param cache : IMU 线程本地数据
 */
void updateAttitudeState(ImuCache &cache)
{
    appAttitudeGetState(
        cache.state.attitude
    );

    cache.state.status =
        static_cast<ImuRuntimeStatus>(
            cache.state.attitude.status
        );

    cache.state.calibrated =
        cache.state.attitude.calibrated;

    cache.state.valid =
        cache.hasSample &&
        appAttitudeIsReady();
}


/*
 * @description : 标记航向解算故障
 * @param cache : IMU 线程本地数据
 */
void publishError(ImuCache &cache)
{
    cache.state.status =
        ImuRuntimeStatus::ERROR;

    cache.state.valid = false;

    cache.state.attitude.valid = false;

    cache.state.attitude.status =
        AttitudeStatus::ERROR;

    publishSnapshot(cache);
}


// =====================================================
// 5. IMU 独立采集线程
// =====================================================

/*
 * @description : 执行 IMU 初始化、采集及航向解算
 * @param arg1 : 保留参数
 * @param arg2 : 保留参数
 * @param arg3 : 保留参数
 */
void imuThreadEntry(
    void *arg1,
    void *arg2,
    void *arg3
)
{
    (void)arg1;
    (void)arg2;
    (void)arg3;

    ImuCache cache = {};

    cache.state.status =
        ImuRuntimeStatus::UNAVAILABLE;

    cache.state.ageMs = -1;

    publishSnapshot(cache);

    // -------------------------------------
    // 5.1 独立线程初始化 IMU
    // -------------------------------------

    cache.state.initialized =
        bspImuInit();

    cache.state.whoAmI =
        bspImuGetWhoAmI();

    if (!cache.state.initialized)
    {
        cache.state.errorCount++;

        publishSnapshot(cache);

        return;
    }

    cache.state.status =
        ImuRuntimeStatus::CALIBRATING;

    publishSnapshot(cache);

    bool calibrationStarted = false;

    bool headingReady = false;

    uint32_t quietSinceMs = millis();

    atomic_val_t calibrationEpoch =
        atomic_get(&motionEpoch);

    // -------------------------------------
    // 5.2 IMU 周期采集
    // -------------------------------------

    while (true)
    {
        // 仅在未完成校准时检查驱动器状态
        // 已完成校准后，运动期间继续积分航向
        if (!headingReady)
        {
            if (
                calibrationInterrupted(
                    calibrationEpoch
                )
            )
            {
                pauseCalibration(cache);

                calibrationStarted = false;

                calibrationEpoch =
                    atomic_get(&motionEpoch);

                quietSinceMs = millis();

                publishSnapshot(cache);

                k_sleep(
                    K_MSEC(IMU_POLL_INTERVAL_MS)
                );

                continue;
            }

            // 等待底板静止后开始校准
            if (!calibrationStarted)
            {
                if (
                    millis() - quietSinceMs <
                    IMU_CALIBRATION_SETTLE_MS
                )
                {
                    k_sleep(
                        K_MSEC(IMU_POLL_INTERVAL_MS)
                    );

                    continue;
                }

                startCalibration(cache);

                calibrationStarted = true;

                publishSnapshot(cache);
            }
        }

        // -------------------------------------
        // 5.3 航向超时检查
        // -------------------------------------

        appAttitudeCheckTimeout();

        updateAttitudeState(cache);

        if (
            cache.state.status ==
            ImuRuntimeStatus::ERROR
        )
        {
            publishError(cache);

            return;
        }

        // -------------------------------------
        // 5.4 读取真实 IMU 数据
        // -------------------------------------

        ImuData sample = {};

        const uint32_t startedAt = micros();

        const ImuReadResult result =
            bspImuRead(sample);

        const uint32_t readUs =
            micros() - startedAt;

        if (
            readUs >
            cache.state.maxReadUs
        )
        {
            cache.state.maxReadUs = readUs;
        }

        // 读取错误后锁定错误状态
        // 不在运行过程中擅自重建航向零点
        if (result == ImuReadResult::ERROR)
        {
            cache.state.errorCount++;

            publishError(cache);

            return;
        }

        // -------------------------------------
        // 5.5 更新有效采样
        // -------------------------------------

        if (result == ImuReadResult::OK)
        {
            cache.state.sampleCount++;

            cache.lastSampleMs = millis();

            cache.hasSample = true;

            cache.state.sample = sample;

            appAttitudeUpdate(sample);
        }

        // 检查 I2C 读取或解算期间是否开始运动
        // 避免将运动样本用于最终零偏校准
        if (
            !headingReady &&
            calibrationInterrupted(
                calibrationEpoch
            )
        )
        {
            pauseCalibration(cache);

            calibrationStarted = false;

            calibrationEpoch =
                atomic_get(&motionEpoch);

            quietSinceMs = millis();

            publishSnapshot(cache);

            k_sleep(
                K_MSEC(IMU_POLL_INTERVAL_MS)
            );

            continue;
        }

        // -------------------------------------
        // 5.6 更新航向解算状态
        // -------------------------------------

        appAttitudeCheckTimeout();

        updateAttitudeState(cache);

        if (
            cache.state.status ==
            ImuRuntimeStatus::ERROR
        )
        {
            publishError(cache);

            return;
        }

        headingReady =
            cache.state.valid;

        // -------------------------------------
        // 5.7 发布线程安全数据
        // -------------------------------------

        publishSnapshot(cache);

        // 让出 CPU，避免持续轮询
        k_sleep(
            K_MSEC(IMU_POLL_INTERVAL_MS)
        );
    }
}

}


// =====================================================
// 6. 模块初始化
// =====================================================

/*
 * @description : 创建 IMU 独立采集线程
 * @return      : true 表示线程创建成功
 */
bool appImuInit()
{
    if (threadCreated)
    {
        return true;
    }

    ImuCache initialCache = {};

    initialCache.state.status =
        ImuRuntimeStatus::UNAVAILABLE;

    initialCache.state.ageMs = -1;

    publishSnapshot(initialCache);

    // 初始化时禁止电机驱动器工作
    if (bspMotorIsEnabled())
    {
        return false;
    }

    // 检查当前线程及 IMU 线程优先级
    const int currentPriority =
        k_thread_priority_get(
            k_current_get()
        );

    if (
        currentPriority !=
            CONTROL_THREAD_PRIORITY ||

        IMU_THREAD_PRIORITY <=
            CONTROL_THREAD_PRIORITY ||

        IMU_THREAD_PRIORITY >=
            CONFIG_NUM_PREEMPT_PRIORITIES
    )
    {
        return false;
    }

    atomic_set(&driverEnabled, 0);

    atomic_set(&motionEpoch, 0);

    imuThreadId = k_thread_create(
        &imuThreadData,

        imuThreadStack,

        K_THREAD_STACK_SIZEOF(
            imuThreadStack
        ),

        imuThreadEntry,

        nullptr,
        nullptr,
        nullptr,

        IMU_THREAD_PRIORITY,

        0,

        K_NO_WAIT
    );

    threadCreated =
        imuThreadId != nullptr;

    return threadCreated;
}


// =====================================================
// 7. 控制线程周期更新
// =====================================================

/*
 * @description : 同步驱动器状态，不执行 I2C 操作
 */
void appImuUpdate()
{
    const bool enabled =
        bspMotorIsEnabled();

    const bool previousEnabled =
        isDriverEnabled();

    if (enabled && !previousEnabled)
    {
        atomic_inc(&motionEpoch);
    }

    atomic_set(
        &driverEnabled,
        enabled ? 1 : 0
    );
}


// =====================================================
// 8. 获取线程安全快照
// =====================================================

/*
 * @description : 获取 IMU 状态并检查数据年龄
 * @param state : 输出 IMU 状态
 */
void appImuGetState(ImuRuntimeState &state)
{
    ImuCache cache = {};

    readSnapshot(cache);

    state = cache.state;

    state.ageMs = -1;

    // 数据年龄必须在读取快照时重新计算
    // 不能直接信任采集线程发布时的年龄
    uint32_t ageMs = 0;

    if (cache.hasSample)
    {
        ageMs =
            millis() - cache.lastSampleMs;

        state.ageMs =
            ageMs > 0x7FFFFFFFUL
                ? 0x7FFFFFFF
                : static_cast<int32_t>(ageMs);
    }

    // 校准期间驱动器使能时，立即禁止使用航向
    if (
        state.status ==
            ImuRuntimeStatus::CALIBRATING &&
        isDriverEnabled()
    )
    {
        state.status =
            ImuRuntimeStatus::PAUSED;

        state.valid = false;
    }

    // 即使 IMU 线程正阻塞在 I2C 中，
    // 主控制线程也能独立判断快照已经过期
    if (
        state.status ==
        ImuRuntimeStatus::READY
    )
    {
        const uint32_t attitudeAgeUs =
            micros() -
            state.attitude.timestampUs;

        if (
            !cache.hasSample ||

            !state.valid ||

            ageMs >
                IMU_MAX_SAMPLE_AGE_US / 1000UL ||

            attitudeAgeUs >
                IMU_MAX_SAMPLE_AGE_US
        )
        {
            state.status =
                ImuRuntimeStatus::ERROR;

            state.valid = false;
        }
    }
    else
    {
        state.valid = false;
    }

    state.attitude.valid =
        state.valid;
}


/*
 * @description : 检查航向数据是否有效
 * @return      : true 表示航向状态正常
 */
bool appImuIsReady()
{
    ImuRuntimeState state = {};

    appImuGetState(state);

    return
        state.initialized &&
        state.calibrated &&
        state.valid &&
        state.status ==
            ImuRuntimeStatus::READY;
}


// =====================================================
// 9. RPC V11 数据序列化
// =====================================================

/*
 * @description : 追加 21 字段 IMU 状态
 * @param payload : RPC 数据缓冲区
 */
void appImuAppendSnapshot(String &payload)
{
    ImuRuntimeState state = {};

    appImuGetState(state);

    // 1. IMU 初始化状态
    payload += ",";
    payload += String(state.initialized ? 1 : 0);

    // 2. 芯片识别码
    payload += ",";
    payload += String(state.whoAmI);

    // 3. 运行状态
    payload += ",";
    payload += String(
        static_cast<uint8_t>(state.status)
    );

    // 4. 校准状态
    payload += ",";
    payload += String(state.calibrated ? 1 : 0);

    // 5. 航向数据有效性
    payload += ",";
    payload += String(state.valid ? 1 : 0);

    // 6. 校准样本数
    payload += ",";
    payload += String(
        state.attitude.calibrationCount
    );

    // 7. 累计采样数
    payload += ",";
    payload += String(
        static_cast<unsigned long>(
            state.sampleCount
        )
    );

    // 8. 累计错误数
    payload += ",";
    payload += String(
        static_cast<unsigned long>(
            state.errorCount
        )
    );

    // 9. 数据年龄
    payload += ",";
    payload += String(state.ageMs);

    // 10. 归一化航向角
    payload += ",";
    payload += String(
        state.attitude.yawRad,
        6
    );

    // 11. 连续累计航向角
    payload += ",";
    payload += String(
        state.attitude.continuousYawRad,
        6
    );

    // 12. 车体航向角速度
    payload += ",";
    payload += String(
        ATTITUDE_YAW_SIGN *
        state.attitude.gyroZ,
        6
    );

    // 13. Z 轴零偏
    payload += ",";
    payload += String(
        state.attitude.gyroBiasZ,
        6
    );

    // 14. 航向积分周期
    payload += ",";
    payload += String(
        state.attitude.sampleInterval *
        1000.0f,
        3
    );

    // 15. 最大读取耗时
    payload += ",";
    payload += String(
        static_cast<unsigned long>(
            state.maxReadUs
        )
    );

    // 16-18: Linear acceleration, m/s^2.
    payload += ",";
    payload += String(state.sample.ax, 6);

    payload += ",";
    payload += String(state.sample.ay, 6);

    payload += ",";
    payload += String(state.sample.az, 6);

    // 19-21: Bias-corrected angular velocity, rad/s.
    // Keep the sensor coordinate frame.
    payload += ",";
    payload += String(state.attitude.gyroX, 6);

    payload += ",";
    payload += String(state.attitude.gyroY, 6);

    payload += ",";
    payload += String(state.attitude.gyroZ, 6);
}