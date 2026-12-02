#ifndef APP_LIDAR_H
#define APP_LIDAR_H

#include <Arduino.h>

constexpr int LIDAR_THREAD_PRIORITY = 14;

constexpr size_t LIDAR_THREAD_STACK_SIZE = 4096;

constexpr uint32_t LIDAR_WARMUP_MS = 5000;

constexpr uint32_t LIDAR_FRAME_TIMEOUT_MS = 2000;

constexpr uint16_t LIDAR_READ_BUDGET = 128;

enum class LidarStatus : uint8_t
{
    IDLE = 0,
    INITIALIZING = 1,
    WARMING = 2,
    SCANNING = 3,
    ERROR = 4
};

struct LidarRuntimeState
{
    LidarStatus status;

    uint8_t fault;
    uint8_t model;
    uint8_t health;

    uint16_t healthError;

    uint32_t bytes;
    uint32_t nodes;
    uint32_t rejectedBytes;

    uint32_t acceptedFrames;
    uint32_t rejectedFrames;

    uint32_t elapsedMs;

    uint32_t latestSequence;
    uint32_t latestFrameEndMs;

    uint32_t periodMs;
    uint32_t nodesPerFrame;

    uint16_t observedBins;
    uint16_t validBins;

    float maxGapDeg;
    float worstGapDeg;

    uint32_t maxBacklog;
    uint32_t maxPollGapMs;

    uint32_t updatedMs;
};

bool appLidarInit();

void appLidarGetState(
    LidarRuntimeState &state
);

String appLidarStatusSnapshot();

#endif
