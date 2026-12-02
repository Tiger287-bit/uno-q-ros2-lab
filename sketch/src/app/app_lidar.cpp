#include "app_lidar.h"

#include <zephyr/kernel.h>
#include <zephyr/spinlock.h>

#include "../bsp/bsp_lidar.h"
#include "../bsp/bsp_motor.h"

#include "app_imu.h"
#include "lidar_scan.h"
#include "lidar_wire.h"

K_THREAD_STACK_DEFINE(
    lidarThreadStack,
    LIDAR_THREAD_STACK_SIZE
);

static struct k_thread lidarThreadData;

namespace
{

// Scan buffers remain private to the worker.
LidarScanAssembler assembler;

// Only small diagnostic snapshots are shared.
LidarRuntimeState sharedState = {};

struct k_spinlock statusLock = {};

// The worker owns stagingWire.
// Other threads can only copy sharedWire under frameLock.
static uint8_t stagingWire[LidarWire::BODY_SIZE] = {};
static uint8_t sharedWire[LidarWire::BODY_SIZE] = {};

static struct k_spinlock frameLock = {};

static bool sharedFrameReady = false;
static uint32_t sharedFrameEndMs = 0;

/*
 * @description : 编码完整扫描帧并更新共享发送缓存
 * @param frame : 已通过完整性检查的扫描帧
 */
void publishFrame(const LidarFrame &frame)
{
    // Encoding is outside the critical section.
    LidarWire::encodeBody(frame, stagingWire);

    const k_spinlock_key_t key =
        k_spin_lock(&frameLock);

    memcpy(
        sharedWire,
        stagingWire,
        sizeof(sharedWire)
    );

    sharedFrameEndMs = frame.endMs;
    sharedFrameReady = true;

    k_spin_unlock(&frameLock, key);
}

/*
 * @description : 将共享雷达扫描帧标记为不可用
 */
void invalidateFrame()
{
    const k_spinlock_key_t key =
        k_spin_lock(&frameLock);

    sharedFrameReady = false;

    k_spin_unlock(&frameLock, key);
}

bool threadCreated = false;

/*
 * @description : 更新线程安全的雷达诊断快照
 * @param state : 最新雷达运行状态
 */
void publishStatus(LidarRuntimeState &state)
{
    state.updatedMs = millis();

    const k_spinlock_key_t key =
        k_spin_lock(&statusLock);

    sharedState = state;

    k_spin_unlock(&statusLock, key);
}

/*
 * @description : 记录雷达故障并停止扫描任务
 * @param state  : 当前雷达运行状态
 * @param reason : 雷达故障原因编码
 */
void fail(
    LidarRuntimeState &state,
    uint8_t reason
)
{
    state.status = LidarStatus::ERROR;
    state.fault = reason;

    invalidateFrame();

    publishStatus(state);

    bspLidarStop();

    publishStatus(state);
}

/*
 * @description : 更新完整扫描帧及其诊断统计信息
 * @param state : 输出雷达运行状态
 */
void updateFrameStatus(
    LidarRuntimeState &state
)
{
    state.acceptedFrames = assembler.accepted;

    state.rejectedFrames = assembler.rejected;

    state.worstGapDeg = assembler.worstGapDeg;

    const LidarFrame *frame = assembler.latest();

    if (frame == nullptr)
    {
        return;
    }

    // Export exactly once per accepted frame.
    if (state.latestSequence != frame->sequence)
    {
        publishFrame(*frame);
    }

    state.latestSequence = frame->sequence;
    state.latestFrameEndMs = frame->endMs;

    state.periodMs = frame->periodMs;
    state.nodesPerFrame = frame->nodes;

    state.observedBins = frame->observedBins;
    state.validBins = frame->validBins;

    state.maxGapDeg = frame->maxGapDeg;
}

/*
 * @description : 执行 Zephyr 雷达采集线程任务
 * @param 线程参数1 : 未使用
 * @param 线程参数2 : 未使用
 * @param 线程参数3 : 未使用
 */
void lidarThreadEntry(
    void *,
    void *,
    void *
)
{
    LidarRuntimeState state = {};

    state.status = LidarStatus::INITIALIZING;

    state.health = 255;

    publishStatus(state);

    // Give the existing IMU initialization a head start.
    k_sleep(K_MSEC(4000));

    bspLidarInit();

    LidarDeviceInfo info = {};

    if (!bspLidarGetInfo(info))
    {
        fail(state, 1);
        return;
    }

    state.model = info.model;

    if (!bspLidarGetHealth(
        state.health,
        state.healthError
    ) || state.health != 0)
    {
        fail(state, 2);
        return;
    }

    if (!bspLidarStart())
    {
        fail(state, 3);
        return;
    }

    assembler.reset();

    state.status = LidarStatus::WARMING;

    publishStatus(state);

    uint8_t buffer[5] = {};

    size_t index = 0;

    const uint32_t scanStarted = millis();

    uint32_t measurementStarted = 0;

    uint32_t previousPoll = millis();

    uint32_t lastPublish = millis();

    bool measuring = false;

    while (true)
    {
        const uint32_t now = millis();

        const uint32_t pollGap =
            now - previousPoll;

        previousPoll = now;

        if (
            !measuring &&
            now - scanStarted >= LIDAR_WARMUP_MS
        )
        {
            assembler.reset();

            measuring = true;

            measurementStarted = now;

            state.status = LidarStatus::SCANNING;

            publishStatus(state);
        }

        if (
            measuring &&
            pollGap > state.maxPollGapMs
        )
        {
            state.maxPollGapMs = pollGap;
        }

        const int available =
            bspLidarAvailable();

        if (
            measuring &&
            available > 0 &&
            static_cast<uint32_t>(available) >
                state.maxBacklog
        )
        {
            state.maxBacklog = available;
        }

        // Never consume an unbounded amount of UART data.
        for (
            uint16_t i = 0;
            i < LIDAR_READ_BUDGET;
            i++
        )
        {
            const int value = bspLidarRead();

            if (value < 0)
            {
                break;
            }

            if (measuring)
            {
                state.bytes++;
            }

            buffer[index++] =
                static_cast<uint8_t>(value);

            if (index < sizeof(buffer))
            {
                continue;
            }

            LidarPoint point = {};

            if (!bspLidarDecodeNode(
                buffer, point
            ))
            {
                if (measuring)
                {
                    state.rejectedBytes++;

                    assembler.markCorrupt();
                }

                for (size_t j = 0; j < 4; j++)
                {
                    buffer[j] = buffer[j + 1];
                }

                index = 4;

                continue;
            }

            index = 0;

            if (!measuring)
            {
                continue;
            }

            state.nodes++;

            assembler.push(
                point.sync,
                point.angleDeg,
                point.distanceMm,
                millis()
            );
        }

        if (measuring)
        {
            const uint32_t current = millis();

            state.elapsedMs =
                current - measurementStarted;

            updateFrameStatus(state);

            const uint32_t frameReference =
                state.latestSequence > 0
                ? state.latestFrameEndMs
                : measurementStarted;

            // No automatic restart or infinite retry.
            if (
                current - frameReference >
                    LIDAR_FRAME_TIMEOUT_MS
            )
            {
                fail(state, 4);

                return;
            }
        }

        if (millis() - lastPublish >= 200)
        {
            publishStatus(state);

            lastPublish = millis();
        }

        // Let the IMU worker and other threads run.
        k_sleep(K_MSEC(1));
    }
}

/*
 * @description : 向诊断快照追加无符号整数字段
 * @param payload : 输出诊断字符串
 * @param value   : 待追加整数
 */
void appendUint(
    String &payload,
    uint32_t value
)
{
    payload += ",";
    payload += String(
        static_cast<unsigned long>(value)
    );
}

}

/*
 * @description : 初始化并创建独立雷达采集线程
 * @return      : true 表示线程创建成功
 */
bool appLidarInit()
{
    if (threadCreated)
    {
        return true;
    }

    LidarRuntimeState state = {};

    state.health = 255;

    if (
        bspMotorIsEnabled() ||
        LIDAR_THREAD_PRIORITY <=
            CONTROL_THREAD_PRIORITY ||
        LIDAR_THREAD_PRIORITY >=
            CONFIG_NUM_PREEMPT_PRIORITIES
    )
    {
        state.status = LidarStatus::ERROR;
        state.fault = 5;

        publishStatus(state);

        return false;
    }

    publishStatus(state);

    const k_tid_t tid = k_thread_create(
        &lidarThreadData,
        lidarThreadStack,

        K_THREAD_STACK_SIZEOF(
            lidarThreadStack
        ),

        lidarThreadEntry,

        nullptr,
        nullptr,
        nullptr,

        LIDAR_THREAD_PRIORITY,

        0,
        K_NO_WAIT
    );

    threadCreated = tid != nullptr;

    if (!threadCreated)
    {
        state.status = LidarStatus::ERROR;
        state.fault = 5;

        publishStatus(state);
    }

    return threadCreated;
}

/*
 * @description : 获取线程安全的雷达运行状态快照
 * @param state : 输出雷达运行状态
 */
void appLidarGetState(
    LidarRuntimeState &state
)
{
    const k_spinlock_key_t key =
        k_spin_lock(&statusLock);

    state = sharedState;

    k_spin_unlock(&statusLock, key);
}

/*
 * @description : 生成独立雷达诊断协议数据
 * @return      : 23字段雷达状态 CSV 字符串
 */
String appLidarStatusSnapshot()
{
    LidarRuntimeState state = {};

    appLidarGetState(state);

    const uint32_t now = millis();

    // Independent diagnostic protocol version.
    String payload = "1";

    payload.reserve(256);

    appendUint(
        payload,
        static_cast<uint8_t>(state.status)
    );

    appendUint(payload, state.fault);
    appendUint(payload, state.model);
    appendUint(payload, state.health);
    appendUint(payload, state.healthError);

    appendUint(payload, state.bytes);
    appendUint(payload, state.nodes);
    appendUint(payload, state.rejectedBytes);

    appendUint(payload, state.acceptedFrames);
    appendUint(payload, state.rejectedFrames);

    appendUint(payload, state.elapsedMs);

    appendUint(payload, state.latestSequence);
    appendUint(payload, state.periodMs);
    appendUint(payload, state.nodesPerFrame);

    appendUint(payload, state.observedBins);
    appendUint(payload, state.validBins);

    payload += ",";
    payload += String(state.maxGapDeg, 3);

    payload += ",";
    payload += String(state.worstGapDeg, 3);

    appendUint(payload, state.maxBacklog);

    appendUint(payload, state.maxPollGapMs);

    payload += ",";

    if (state.latestSequence > 0)
    {
        payload += String(
            static_cast<unsigned long>(
                now - state.latestFrameEndMs
            )
        );
    }
    else
    {
        payload += "-1";
    }

    appendUint(
        payload,
        now - state.updatedMs
    );

    return payload;
}


// =====================================================
// Thread-safe binary frame access
// =====================================================

/*
 * @description : 从共享缓存复制最近一次有效扫描帧
 * @param destination : 目标数据缓冲区
 * @param length      : 目标数据长度
 * @param ageMs       : 输出帧年龄，单位 ms
 * @return      : true 表示成功复制未过期的扫描帧
 */
bool appLidarCopyFrame(
    uint8_t *destination,
    size_t length,
    uint32_t &ageMs
)
{
    if (
        destination == nullptr ||
        length != LidarWire::BODY_SIZE
    )
    {
        return false;
    }

    uint32_t endMs = 0;
    bool ready = false;

    const k_spinlock_key_t key =
        k_spin_lock(&frameLock);

    ready = sharedFrameReady;

    if (ready)
    {
        memcpy(
            destination,
            sharedWire,
            LidarWire::BODY_SIZE
        );

        endMs = sharedFrameEndMs;
    }

    k_spin_unlock(&frameLock, key);

    if (!ready)
    {
        return false;
    }

    ageMs = millis() - endMs;

    return ageMs <= LidarWire::MAX_FRAME_AGE_MS;
}
