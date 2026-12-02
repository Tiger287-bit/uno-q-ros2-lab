#ifndef APP_IMU_H
#define APP_IMU_H

#include <Arduino.h>

#include "app_attitude.h"
#include "../bsp/bsp_imu.h"


// =====================================================
// 1. IMU 采集线程配置
// =====================================================

constexpr int CONTROL_THREAD_PRIORITY = 13;

constexpr int IMU_THREAD_PRIORITY = 14;

constexpr size_t IMU_THREAD_STACK_SIZE = 4096;

constexpr uint32_t IMU_POLL_INTERVAL_MS = 5UL;

constexpr uint32_t IMU_MAX_SAMPLE_AGE_US = 50000UL;

constexpr uint32_t IMU_CALIBRATION_SETTLE_MS = 500UL;


// =====================================================
// 2. IMU 运行状态
// =====================================================

enum class ImuRuntimeStatus : uint8_t
{
    CALIBRATING = 0,

    READY = 1,

    ERROR = 2,

    PAUSED = 3,

    UNAVAILABLE = 4
};


// =====================================================
// 3. IMU 运行状态快照
// =====================================================

struct ImuRuntimeState
{
    ImuRuntimeStatus status;

    bool initialized;

    bool calibrated;

    bool valid;

    uint8_t whoAmI;

    uint32_t sampleCount;

    uint32_t errorCount;

    int32_t ageMs;

    uint32_t maxReadUs;

    AttitudeState attitude;

    // Latest six-axis sample from the IMU thread.
    ImuData sample;
};


// =====================================================
// 4. 公共接口
// =====================================================

/*
 * @description : 创建 IMU 独立采集线程
 * @return      : true 表示线程创建成功
 */
bool appImuInit();


/*
 * @description : 从控制线程同步电机驱动器状态
 */
void appImuUpdate();


/*
 * @description : 获取线程安全的 IMU 数据快照
 * @param state : 输出 IMU 状态
 */
void appImuGetState(ImuRuntimeState &state);


/*
 * @description : 检查航向数据是否有效
 * @return      : true 表示航向数据有效
 */
bool appImuIsReady();


/*
 * @description : 向 RPC 快照追加 IMU 数据
 * @param payload : RPC 数据缓冲区
 */
void appImuAppendSnapshot(String &payload);


#endif