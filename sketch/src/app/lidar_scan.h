#ifndef LIDAR_SCAN_H
#define LIDAR_SCAN_H

#include <stdint.h>
#include <string.h>

constexpr uint16_t LIDAR_BINS = 360;

// Initial engineering limits for scan validation.
constexpr uint16_t LIDAR_MIN_RANGE_MM = 50;
constexpr uint16_t LIDAR_MAX_RANGE_MM = 12000;

constexpr uint32_t LIDAR_MIN_PERIOD_MS = 50;
constexpr uint32_t LIDAR_MAX_PERIOD_MS = 300;

constexpr uint32_t LIDAR_MIN_NODES = 200;
constexpr uint32_t LIDAR_MAX_NODES = 1200;

constexpr float LIDAR_MAX_GAP_DEG = 5.0f;

struct LidarFrame
{
    uint32_t sequence;
    uint32_t startMs;
    uint32_t endMs;
    uint32_t periodMs;

    uint32_t nodes;
    uint32_t validNodes;

    uint16_t observedBins;
    uint16_t validBins;

    float angleSpanDeg;
    float maxGapDeg;

    uint16_t ranges[LIDAR_BINS];

    uint8_t observed[LIDAR_BINS];
};

class LidarScanAssembler
{
public:

    uint32_t accepted = 0;
    uint32_t rejected = 0;

    float worstGapDeg = 0.0f;

    void reset()
    {
        memset(frames, 0, sizeof(frames));

        writeIndex = 0;
        readyIndex = -1;

        active = false;
        corrupt = false;

        previousAngle = 0.0f;

        accepted = 0;
        rejected = 0;
        worstGapDeg = 0.0f;
    }

    void markCorrupt()
    {
        if (active)
        {
            corrupt = true;
        }
    }

    // Only the LiDAR worker may access this pointer.
    const LidarFrame *latest() const
    {
        return readyIndex >= 0
            ? &frames[readyIndex]
            : nullptr;
    }

    void push(
        bool sync,
        float angle,
        float distance,
        uint32_t nowMs
    )
    {
        if (!(angle >= 0 && angle < 360))
        {
            markCorrupt();
            return;
        }

        if (sync)
        {
            if (active)
            {
                updateAngle(angle);
                finish(nowMs);
            }

            begin(angle, nowMs);
        }
        else
        {
            if (!active)
            {
                return;
            }

            updateAngle(angle);
        }

        addPoint(angle, distance);
    }

private:

    LidarFrame frames[2] = {};

    uint8_t writeIndex = 0;
    int8_t readyIndex = -1;

    bool active = false;
    bool corrupt = false;

    float previousAngle = 0.0f;

    void begin(float angle, uint32_t nowMs)
    {
        LidarFrame &frame = frames[writeIndex];

        memset(&frame, 0, sizeof(frame));

        frame.startMs = nowMs;

        previousAngle = angle;

        active = true;
        corrupt = false;
    }

    void updateAngle(float angle)
    {
        LidarFrame &frame = frames[writeIndex];

        float gap = angle - previousAngle;

        if (gap < 0)
        {
            gap += 360;
        }

        previousAngle = angle;

        frame.angleSpanDeg += gap;

        if (gap > frame.maxGapDeg)
        {
            frame.maxGapDeg = gap;
        }

        if (gap > LIDAR_MAX_GAP_DEG)
        {
            corrupt = true;
        }
    }

    void addPoint(float angle, float distance)
    {
        LidarFrame &frame = frames[writeIndex];

        frame.nodes++;

        if (frame.nodes > LIDAR_MAX_NODES)
        {
            corrupt = true;
        }

        const uint16_t index =
            static_cast<uint16_t>(angle);

        if (!frame.observed[index])
        {
            frame.observed[index] = 1;
            frame.observedBins++;
        }

        if (!(distance >= LIDAR_MIN_RANGE_MM &&
              distance <= LIDAR_MAX_RANGE_MM))
        {
            return;
        }

        frame.validNodes++;

        const uint16_t mm =
            static_cast<uint16_t>(distance + 0.5f);

        uint16_t &stored = frame.ranges[index];

        if (stored == 0)
        {
            stored = mm;
            frame.validBins++;
        }
        else if (mm < stored)
        {
            stored = mm;
        }
    }

    void finish(uint32_t nowMs)
    {
        LidarFrame &frame = frames[writeIndex];

        frame.endMs = nowMs;
        frame.periodMs = nowMs - frame.startMs;

        if (frame.maxGapDeg > worstGapDeg)
        {
            worstGapDeg = frame.maxGapDeg;
        }

        const bool valid =
            !corrupt &&
            frame.nodes >= LIDAR_MIN_NODES &&
            frame.nodes <= LIDAR_MAX_NODES &&
            frame.periodMs >= LIDAR_MIN_PERIOD_MS &&
            frame.periodMs <= LIDAR_MAX_PERIOD_MS &&
            frame.angleSpanDeg >= 350.0f &&
            frame.angleSpanDeg <= 370.0f;

        if (!valid)
        {
            rejected++;
            active = false;
            return;
        }

        frame.sequence = ++accepted;

        readyIndex = writeIndex;

        writeIndex ^= 1;

        active = false;
    }
};

#endif
