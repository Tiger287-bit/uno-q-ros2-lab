#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "app_wheel_odom.h"


constexpr float PI_F =
    3.14159265358979323846f;

constexpr float DIAMETER_M = 0.065f;

constexpr float BASE_M = 0.1535f;

constexpr uint32_t CPR = 3304;

constexpr float DT = 0.01f;


void assertNear(
    float actual,
    float expected,
    float tolerance = 0.0001f
)
{
    assert(
        fabsf(actual - expected)
            <= tolerance
    );
}


WheelOdomState getState()
{
    WheelOdomState state = {};

    assert(appWheelOdomGetState(state));

    return state;
}


int main()
{
    // 1. 初始化测试

    assert(
        !appWheelOdomInit(0, BASE_M, CPR)
    );

    assert(
        appWheelOdomInit(
            DIAMETER_M,
            BASE_M,
            CPR
        )
    );

    assertNear(getState().xM, 0);
    assertNear(getState().yM, 0);
    assertNear(getState().yawRad, 0);

    printf("[PASS] Initialization\n");


    // 2. 静止测试

    assert(appWheelOdomUpdate(0, 0, DT));

    assertNear(getState().linearMps, 0);
    assertNear(getState().angularRadps, 0);

    printf("[PASS] Stationary\n");


    // 3. 正向直行测试

    appWheelOdomReset();

    for (int i = 0; i < 100; i++)
    {
        assert(
            appWheelOdomUpdate(33, 33, DT)
        );
    }

    const float expectedDistance =
        PI_F * DIAMETER_M *
        3300.0f / CPR;

    assertNear(
        getState().xM,
        expectedDistance
    );

    assertNear(getState().yM, 0);
    assertNear(getState().yawRad, 0);

    printf("[PASS] Forward motion\n");


    // 4. 反向行驶测试

    for (int i = 0; i < 100; i++)
    {
        assert(
            appWheelOdomUpdate(-33, -33, DT)
        );
    }

    assertNear(getState().xM, 0);

    assertNear(
        getState().totalDistanceM,
        expectedDistance * 2.0f
    );

    printf("[PASS] Reverse motion\n");


    // 5. 原地逆时针旋转

    appWheelOdomReset();

    for (int i = 0; i < 100; i++)
    {
        assert(
            appWheelOdomUpdate(10, -10, DT)
        );
    }

    const float expectedYaw =
        PI_F * DIAMETER_M *
        2000.0f / CPR / BASE_M;

    assertNear(getState().xM, 0);
    assertNear(getState().yM, 0);

    assertNear(
        getState().yawRad,
        expectedYaw
    );

    printf("[PASS] Counterclockwise rotation\n");


    // 6. 原地顺时针旋转

    appWheelOdomReset();

    for (int i = 0; i < 100; i++)
    {
        assert(
            appWheelOdomUpdate(-10, 10, DT)
        );
    }

    assertNear(
        getState().yawRad,
        -expectedYaw
    );

    printf("[PASS] Clockwise rotation\n");


    // 7. 圆弧运动

    appWheelOdomReset();

    for (int i = 0; i < 100; i++)
    {
        assert(
            appWheelOdomUpdate(30, 10, DT)
        );
    }

    const float arcYaw =
        PI_F * DIAMETER_M *
        2000.0f / CPR / BASE_M;

    const float arcRadius = BASE_M;

    assertNear(
        getState().xM,
        arcRadius * sinf(arcYaw)
    );

    assertNear(
        getState().yM,
        arcRadius * (1.0f - cosf(arcYaw))
    );

    assertNear(getState().yawRad, arcYaw);

    printf("[PASS] Arc motion\n");


    // 8. 航向归一化

    appWheelOdomReset();

    for (int i = 0; i < 500; i++)
    {
        assert(
            appWheelOdomUpdate(30, -30, DT)
        );
    }

    assert(getState().yawRad >= -PI_F);
    assert(getState().yawRad < PI_F);

    printf("[PASS] Angle normalization\n");


    // 9. 异常采样间隔

    assert(
        !appWheelOdomUpdate(10, 10, 0)
    );

    WheelOdomState invalid = {};

    assert(
        !appWheelOdomGetState(invalid)
    );

    assert(!invalid.valid);

    assert(
        !appWheelOdomUpdate(10, 10, DT)
    );

    printf("[PASS] Invalid interval protection\n");


    // 10. 重置恢复

    appWheelOdomReset();

    assertNear(getState().xM, 0);
    assertNear(getState().yM, 0);
    assertNear(getState().yawRad, 0);

    assert(appWheelOdomUpdate(10, 10, DT));

    printf("[PASS] Reset and recovery\n");

    printf("\nAll wheel odometry tests passed.\n");

    return 0;
}