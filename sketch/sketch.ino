#include <Arduino.h>
#include <Arduino_RouterBridge.h>

#include <zephyr/kernel.h>

#include "src/config.h"

#include "src/bsp/bsp_motor.h"
#include "src/bsp/bsp_encoder.h"

#include "src/app/app_speed_pid.h"
#include "src/app/app_chassis.h"
#include "src/app/app_imu.h"
#include "src/app/app_lidar.h"

#include "src/protocol/mcu_rpc.h"


// =====================================================
// 1. 系统状态
// =====================================================

static bool encoderReady = false;

static bool speedPidReady = false;

static bool chassisReady = false;

static bool imuThreadReady = false;

static bool rpcReady = false;


// =====================================================
// 2. 固件初始化
// =====================================================

/*
 * @description : 初始化多线程底盘控制系统
 */
void setup()
{
    // -------------------------------------
    // 2.1 初始化串口
    // -------------------------------------

    // 首先初始化电机驱动器并保持关闭。
    bspMotorInit();

    // 必须先于Serial Monitor初始化内部Bridge。
    // 防止Monitor提前使用默认115200bps启动。
    if (!Bridge.begin(BRIDGE_BAUDRATE))
    {
        // 通信初始化失败时保持电机关闭，
        // 禁止继续进入正常运动控制流程。
        bspMotorDisable();

        while (true)
        {
            k_sleep(K_MSEC(100));
        }
    }

    Serial.begin(SERIAL_BAUDRATE);

    Serial.print("[Bridge] Baudrate: ");
    Serial.println(BRIDGE_BAUDRATE);

    Serial.println();
    Serial.println("================================");
    Serial.println(" MOTOR PID LAB");
    Serial.println(" Arduino UNO Q");
    Serial.println(" Zephyr Multi-thread Control");
    Serial.println("================================");


    // -------------------------------------
    // 2.2 初始化电机驱动
    // -------------------------------------


    Serial.println(
        "[Motor] Driver initialized."
    );

    Serial.println(
        "[Motor] Driver remains disabled."
    );


    // -------------------------------------
    // 2.3 配置控制线程优先级
    // -------------------------------------

    k_thread_priority_set(
        k_current_get(),
        CONTROL_THREAD_PRIORITY
    );

    const int currentPriority =
        k_thread_priority_get(
            k_current_get()
        );

    Serial.print(
        "[RTOS] Control priority: "
    );

    Serial.println(currentPriority);

    Serial.print(
        "[RTOS] IMU priority: "
    );

    Serial.println(IMU_THREAD_PRIORITY);


    // -------------------------------------
    // 2.4 初始化编码器
    // -------------------------------------

    encoderReady = bspEncoderInit();

    if (encoderReady)
    {
        bspEncoderResetAll();
    }

    Serial.println(
        encoderReady
            ? "[Encoder] Initialized."
            : "[Encoder] Initialization failed."
    );


    // -------------------------------------
    // 2.5 初始化双轮速度 PID
    // -------------------------------------

    if (encoderReady)
    {
        speedPidReady =
            appSpeedPidInit();
    }

    Serial.println(
        speedPidReady
            ? "[PID] Initialized."
            : "[PID] Initialization failed."
    );


    // -------------------------------------
    // 2.6 初始化差速底盘
    // -------------------------------------

    if (speedPidReady)
    {
        chassisReady =
            appChassisInit();
    }

    Serial.println(
        chassisReady
            ? "[Chassis] Initialized."
            : "[Chassis] Initialization failed."
    );


    // -------------------------------------
    // 2.7 初始化 Router Bridge
    // -------------------------------------

    rpcReady = mcuRpcInit();

    Serial.println(
        rpcReady
            ? "[RPC] Initialized."
            : "[RPC] Initialization failed."
    );

    Serial.print(
        "[RPC] Protocol version: "
    );

    Serial.println(MCU_RPC_VERSION);


    // -------------------------------------
    // 2.8 创建独立 IMU 采集线程
    // -------------------------------------

    imuThreadReady = appImuInit();

    Serial.println(
        imuThreadReady
            ? "[IMU] Worker thread created."
            : "[IMU] Worker creation failed."
    );

    // 此处只代表线程已创建
    // IMU 硬件初始化及零偏校准由采集线程完成


    // -------------------------------------
    // LiDAR initialization is independent.
    const bool lidarReady = appLidarInit();

    Serial.println(
        lidarReady
            ? "[LiDAR] Worker thread created."
            : "[LiDAR] Worker creation failed."
    );

    // 2.9 输出系统状态
    // -------------------------------------

    if (
        encoderReady &&
        speedPidReady &&
        chassisReady &&
        rpcReady
    )
    {
        Serial.println(
            "[System] Chassis control ready."
        );
    }
    else
    {
        Serial.println(
            "[System] Initialization incomplete."
        );
    }

    Serial.println(
        "[System] Driver remains disabled."
    );
}


// =====================================================
// 3. MCU 主控制循环
// =====================================================

/*
 * @description : 执行底盘实时控制及安全检查
 */
void loop()
{
    // -------------------------------------
    // 3.1 MCU 本地安全保护
    // -------------------------------------

    if (rpcReady)
    {
        mcuRpcUpdate();
    }


    // -------------------------------------
    // 3.2 双轮速度内环
    // -------------------------------------

    if (speedPidReady)
    {
        appSpeedPidUpdate();
    }


    // -------------------------------------
    // 3.3 差速底盘状态更新
    // -------------------------------------

    if (chassisReady)
    {
        appChassisUpdate();
    }


    // -------------------------------------
    // 3.4 同步驱动器状态至 IMU 线程
    // -------------------------------------

    appImuUpdate();


    // -------------------------------------
    // 3.5 让出 CPU
    // -------------------------------------

    k_sleep(K_MSEC(1));
}