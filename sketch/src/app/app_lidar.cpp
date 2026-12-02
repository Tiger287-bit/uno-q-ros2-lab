#include "app_lidar.h"

#include <zephyr/kernel.h>
#include <zephyr/spinlock.h>

#include "../bsp/bsp_lidar.h"
#include "../bsp/bsp_motor.h"

#include "app_imu.h"
#include "lidar_scan.h"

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

bool threadCreated = false;

void publishStatus(LidarRuntimeState &state)
{
    state.updatedMs = millis();

    const k_spinlock_key_t key =
        k_spin_lock(&statusLock);

    sharedState = state;

    k_spin_unlock(&statusLock, key);
}

void fail(
    LidarRuntimeState &state,
    uint8_t reason
)
{
    state.status = LidarStatus::ERROR;
    state.fault = reason;

    publishStatus(state);

    bspLidarStop();

    publishStatus(state);
}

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

    state.latestSequence = frame->sequence;
    state.latestFrameEndMs = frame->endMs;

    state.periodMs = frame->periodMs;
    state.nodesPerFrame = frame->nodes;

    state.observedBins = frame->observedBins;
    state.validBins = frame->validBins;

    state.maxGapDeg = frame->maxGapDeg;
}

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

void appLidarGetState(
    LidarRuntimeState &state
)
{
    const k_spinlock_key_t key =
        k_spin_lock(&statusLock);

    state = sharedState;

    k_spin_unlock(&statusLock, key);
}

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
