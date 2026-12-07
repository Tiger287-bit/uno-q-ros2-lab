#ifndef MOTOR_PID_LAB_CONFIG_H
#define MOTOR_PID_LAB_CONFIG_H

#include <Arduino.h>

// =====================================================
// 1. 电机驱动引脚
// =====================================================

// M1 右轮
#define MOTOR1_IN1_PIN          12
#define MOTOR1_IN2_PIN          13

// M2 左轮
#define MOTOR2_IN1_PIN          9
#define MOTOR2_IN2_PIN          10

// AT8833CQ
#define MOTOR_SLEEP_PIN         7
#define MOTOR_FAULT_PIN         8

#define MOTOR_COUNT             2

// =====================================================
// 2. 编码器配置
// =====================================================

// M1 右轮
#define ENCODER1_A_PIN          A0
#define ENCODER1_B_PIN          2

// M2 左轮
#define ENCODER2_A_PIN          A1
#define ENCODER2_B_PIN          A2

#define ENCODER_CPR             3304

// =====================================================
// 3. 电机参数
// =====================================================

#define MOTOR_RATED_VOLTAGE     12.0f
#define MOTOR_GEAR_RATIO        118.0f
#define MOTOR_NO_LOAD_RPM       136.0f

// =====================================================
// 4. 底盘物理参数
// =====================================================

// 单位 mm
#define WHEEL_DIAMETER_MM       65.0f
#define WHEEL_RADIUS_MM         (WHEEL_DIAMETER_MM / 2.0f)
#define WHEEL_BASE_MM           153.5f
#define CHASSIS_WIDTH_MM        120.0f

// 单位 m
#define WHEEL_DIAMETER          (WHEEL_DIAMETER_MM / 1000.0f)
#define WHEEL_RADIUS            (WHEEL_RADIUS_MM / 1000.0f)
#define WHEEL_BASE              (WHEEL_BASE_MM / 1000.0f)
#define CHASSIS_WIDTH           (CHASSIS_WIDTH_MM / 1000.0f)

// 车轮周长
#define WHEEL_CIRCUMFERENCE_MM  \
    (3.14159265358979323846f * WHEEL_DIAMETER_MM)

// 单个编码器计数对应的位移
#define ENCODER_DISTANCE_MM     \
    (WHEEL_CIRCUMFERENCE_MM / ENCODER_CPR)

// RPM 转换为 mm/s
#define RPM_TO_MMPS             \
    (WHEEL_CIRCUMFERENCE_MM / 60.0f)

// =====================================================
// 5. PWM 配置
// =====================================================

#define MOTOR_PWM_FREQUENCY     500
#define MOTOR_PWM_MAX           255

// Serial Monitor兼容参数
#define SERIAL_BAUDRATE         115200

// MCU与MPU内部Bridge通信速率，单位bps
#define BRIDGE_BAUDRATE         230400

// =====================================================
// 6. 电机死区前馈
// =====================================================

// M1 右轮落地启动前馈
#define MOTOR1_DEADZONE_PWM     125

// M2 左轮落地启动前馈
#define MOTOR2_DEADZONE_PWM     125

// 前馈参数允许调整的最大值
#define MOTOR_DEADZONE_MAX_PWM  200

// =====================================================
// 7. 电机方向
// =====================================================

#define MOTOR1_DIRECTION_INVERTED    true
#define MOTOR2_DIRECTION_INVERTED    false

// =====================================================
// 8. 编码器方向
// =====================================================

#define ENCODER1_DIRECTION_INVERTED  true
#define ENCODER2_DIRECTION_INVERTED  false

// =====================================================
// 9. 速度 PID 控制
// =====================================================

// 控制周期：10 ms
#define SPEED_PID_INTERVAL_US        10000UL

// 最大允许控制间隔：50 ms
#define SPEED_PID_MAX_INTERVAL_US    50000UL

// 最大目标速度
#define SPEED_PID_MAX_TARGET_RPM     120.0f

#define SPEED_PID_MAX_TARGET_MMPS    \
    (SPEED_PID_MAX_TARGET_RPM * RPM_TO_MMPS)

// 默认 PID 调试目标速度，单位 mm/s
#define SPEED_PID_DEFAULT_TARGET_MMPS  150.0f

// 目标速度变化率限制，单位 mm/s²
#define SPEED_PID_ACCELERATION_MMPS2   200.0f

// 死区前馈完整投入时的斜坡速度，单位 mm/s
#define SPEED_PID_FEEDFORWARD_RAMP_MMPS 50.0f

// 默认 PID 参数
#define SPEED_PID_DEFAULT_KP    2.0f
#define SPEED_PID_DEFAULT_KI    0.8f
#define SPEED_PID_DEFAULT_KD    0.2f

// PID 参数范围
#define SPEED_PID_MAX_KP             50.0f
#define SPEED_PID_MAX_KI             100.0f
#define SPEED_PID_MAX_KD             10.0f

// 轮速低通滤波系数
#define SPEED_PID_FILTER_ALPHA       0.35f

// 微分低通滤波系数
#define SPEED_PID_DERIVATIVE_ALPHA   0.2f

// 闭环实际 PWM 输出限制
#define SPEED_PID_PWM_LIMIT          230

// 兼容旧版配置
#define SPEED_PID_MAX_INTEGRAL       255.0f

static_assert(
    MOTOR_DEADZONE_MAX_PWM < SPEED_PID_PWM_LIMIT,
    "Invalid dead-zone PWM limit"
);

static_assert(
    SPEED_PID_PWM_LIMIT <= MOTOR_PWM_MAX,
    "Invalid PID PWM limit"
);

#endif