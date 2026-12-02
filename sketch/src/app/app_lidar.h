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

/*
 * @description : 初始化并创建独立雷达采集线程
 * @return      : true 表示线程创建成功
 */
bool appLidarInit();

/*
 * @description : 获取线程安全的雷达运行状态快照
 * @param state : 输出雷达运行状态
 */
void appLidarGetState(
    LidarRuntimeState &state
);

/*
 * @description : 生成独立雷达诊断协议数据
 * @return      : 23字段雷达状态 CSV 字符串
 */
String appLidarStatusSnapshot();

// Copy the latest complete binary frame body.
// Returns false when no fresh valid frame exists.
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
);

#endif
