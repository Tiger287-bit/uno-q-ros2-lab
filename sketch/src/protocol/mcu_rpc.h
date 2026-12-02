#ifndef MOTOR_PID_LAB_MCU_RPC_H
#define MOTOR_PID_LAB_MCU_RPC_H

#include <Arduino.h>

// =====================================================
// 1. RPC 协议配置
// =====================================================

// V11：增加完整六轴 IMU 遥测
constexpr uint32_t MCU_RPC_VERSION = 11;

// MCU 心跳超时时间，单位 ms
constexpr uint32_t MCU_CONTROL_TIMEOUT_MS = 800;

// 底盘运动指令超时时间，单位 ms
constexpr uint32_t CHASSIS_COMMAND_TIMEOUT_MS = 600;

// 底盘输入指令范围
// 实际轮速仍由 app_chassis 等比例限幅
constexpr float CHASSIS_MAX_LINEAR_MMPS = 1000.0f;

constexpr float CHASSIS_MAX_ANGULAR_RADPS = 10.0f;


// =====================================================
// 2. 运动控制模式
// =====================================================

enum class MotionControlMode : uint8_t
{
    NONE = 0,

    INDIVIDUAL = 1,

    CHASSIS = 2
};


// =====================================================
// 3. RPC 接口
// =====================================================

/*
 * @description : 初始化 Arduino Router Bridge
 * @return      : true 表示初始化成功
 */
bool mcuRpcInit();


/*
 * @description : 执行 MCU 本地安全检查
 */
void mcuRpcUpdate();


#endif