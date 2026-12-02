#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "app_heading_pid.h"


constexpr float PI_F =
    3.14159265358979323846f;


float radians(float degrees)
{
    return degrees * PI_F / 180.0f;
}


HeadingPidState getState()
{
    HeadingPidState state = {};

    appHeadingPidGetState(state);

    return state;
}


void assertNear(
    float actual,
    float expected,
    float tolerance = 0.0001f
)
{
    assert(
        fabsf(actual - expected) <= tolerance
    );
}


int main()
{
    // =========================================
    // 1. 初始化测试
    // =========================================

    appHeadingPidInit();

    assert(!getState().active);

    printf("[PASS] Initialization\n");


    // =========================================
    // 2. IMU 无效时禁止启动
    // =========================================

    assert(!appHeadingPidStart(
        false,
        0.0f,
        1000
    ));

    printf("[PASS] Invalid IMU rejection\n");


    // =========================================
    // 3. 捕获目标航向
    // =========================================

    assert(appHeadingPidStart(
        true,
        0.0f,
        1000
    ));

    assert(getState().active);

    assertNear(
        getState().targetYawRad,
        0.0f
    );

    printf("[PASS] Heading capture\n");


    // =========================================
    // 4. 防止重复捕获目标
    // =========================================

    assert(!appHeadingPidStart(
        true,
        radians(10.0f),
        2000
    ));

    assertNear(
        getState().targetYawRad,
        0.0f
    );

    printf("[PASS] Heading reference retention\n");


    // =========================================
    // 5. 正向航向补偿
    // =========================================

    assert(appHeadingPidUpdate(
        true,
        radians(-10.0f),
        0.0f,
        0.5f,
        21000
    ));

    assertNear(
        getState().correctionRadps,
        radians(10.0f) * HEADING_PID_DEFAULT_KP
    );

    printf("[PASS] Positive correction\n");


    // =========================================
    // 6. 反向航向补偿
    // =========================================

    assert(appHeadingPidUpdate(
        true,
        radians(10.0f),
        0.0f,
        0.5f,
        41000
    ));

    assertNear(
        getState().correctionRadps,
        -radians(10.0f) * HEADING_PID_DEFAULT_KP
    );

    printf("[PASS] Negative correction\n");


    // =========================================
    // 7. 陀螺仪 D 项
    // =========================================

    assert(appHeadingPidUpdate(
        true,
        0.0f,
        0.3f,
        0.5f,
        61000
    ));

    assertNear(
        getState().correctionRadps,
        -0.3f * HEADING_PID_DEFAULT_KD
    );

    printf("[PASS] Gyroscope derivative\n");


    // =========================================
    // 8. 最大输出限幅
    // =========================================

    assert(appHeadingPidUpdate(
        true,
        radians(-90.0f),
        0.0f,
        0.5f,
        81000
    ));

    assertNear(
        getState().correctionRadps,
        0.5f
    );

    printf("[PASS] Output saturation\n");


    // =========================================
    // 9. 动态限幅
    // =========================================

    assert(appHeadingPidUpdate(
        true,
        radians(-90.0f),
        0.0f,
        0.2f,
        82000
    ));

    assertNear(
        getState().correctionRadps,
        0.2f
    );

    printf("[PASS] Dynamic saturation\n");


    // =========================================
    // 10. IMU 失效
    // =========================================

    assert(!appHeadingPidUpdate(
        false,
        0.0f,
        0.0f,
        0.5f,
        101000
    ));

    assert(!getState().active);

    assertNear(
        getState().correctionRadps,
        0.0f
    );

    printf("[PASS] IMU fault reset\n");


    // =========================================
    // 11. 跨越 ±180 度
    // =========================================

    assert(appHeadingPidStart(
        true,
        radians(-179.0f),
        1000
    ));

    assert(appHeadingPidUpdate(
        true,
        radians(179.0f),
        0.0f,
        0.5f,
        21000
    ));

    assertNear(
        getState().errorRad,
        radians(2.0f)
    );

    printf("[PASS] Angle wraparound\n");


    // =========================================
    // 12. 控制周期异常
    // =========================================

    assert(!appHeadingPidUpdate(
        true,
        0.0f,
        0.0f,
        0.5f,
        100000
    ));

    assert(!getState().active);

    printf("[PASS] Control timeout\n");


    // =========================================
    // 13. 静止及轮速余量限制
    // =========================================

    assertNear(
        appHeadingPidCalculateLimit(
            0.0f, 153.5f, 408.407f
        ),
        0.0f
    );

    assertNear(
        appHeadingPidCalculateLimit(
            200.0f, 153.5f, 408.407f
        ),
        0.5f
    );

    assertNear(
        appHeadingPidCalculateLimit(
            400.0f, 153.5f, 408.407f
        ),
        2.0f * 8.407f / 153.5f
    );

    printf("[PASS] Wheel speed constraints\n");


    // =========================================
    // 14. 反向行驶限幅
    // =========================================

    assertNear(
        appHeadingPidCalculateLimit(
            -200.0f, 153.5f, 408.407f
        ),
        0.5f
    );

    printf("[PASS] Reverse motion constraints\n");


    printf("\nAll heading PID tests passed.\n");

    return 0;
}