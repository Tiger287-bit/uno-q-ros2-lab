#include <cassert>
#include <cstdio>

#include "../../sketch/src/app/lidar_scan.h"

/*
 * @description : 执行雷达扫描帧解析及异常恢复单元测试
 * @return      : 0 表示测试正常结束
 */
int main()
{
    LidarScanAssembler parser;

    parser.reset();

    // Ignore an incomplete first revolution.
    parser.push(false, 180.0f, 1000.0f, 0);

    assert(parser.latest() == nullptr);

    // One complete revolution.
    for (int i = 0; i < 360; i++)
    {
        parser.push(
            i == 0,
            static_cast<float>(i),
            1000.0f,
            100 + i / 4
        );
    }

    parser.push(true, 0.0f, 1000.0f, 200);

    assert(parser.accepted == 1);

    const LidarFrame *frame = parser.latest();

    assert(frame != nullptr);
    assert(frame->nodes == 360);
    assert(frame->observedBins == 360);
    assert(frame->validBins == 360);
    assert(frame->periodMs == 100);
    assert(frame->ranges[0] == 1000);

    // Corrupted frame must not replace the last good one.
    parser.markCorrupt();

    for (int i = 1; i < 360; i++)
    {
        parser.push(
            false,
            static_cast<float>(i),
            2000.0f,
            200 + i / 4
        );
    }

    parser.push(true, 0.0f, 500.0f, 300);

    assert(parser.rejected == 1);
    assert(parser.latest()->sequence == 1);
    assert(parser.latest()->ranges[0] == 1000);

    // Recover at the next complete revolution.
    for (int i = 1; i < 360; i++)
    {
        parser.push(
            false,
            static_cast<float>(i),
            500.0f,
            300 + i / 4
        );
    }

    parser.push(true, 0.0f, 500.0f, 400);

    assert(parser.accepted == 2);
    assert(parser.latest()->ranges[0] == 500);

    std::puts("LiDAR scan assembler tests: PASS");

    return 0;
}
