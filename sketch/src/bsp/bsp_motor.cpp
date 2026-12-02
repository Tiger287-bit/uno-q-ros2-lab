#include "bsp_motor.h"
#include "../config.h"

// =====================================================
// 1. 内部运行状态
// =====================================================

namespace
{

bool motorInitialized = false;

bool motorEnabled = false;

// 双轮死区前馈参数
int16_t motorDeadzonePWM[MOTOR_COUNT] = {
    MOTOR1_DEADZONE_PWM,
    MOTOR2_DEADZONE_PWM
};

/*
 * @description : 设置电机底层 PWM 输出
 * @param motor : 电机编号
 * @param pwm   : 有符号 PWM
 */
void writeMotorPWM(uint8_t motor, int16_t pwm)
{
    uint8_t in1;
    uint8_t in2;

    if (motor == 0)
    {
        in1 = MOTOR1_IN1_PIN;
        in2 = MOTOR1_IN2_PIN;
    }
    else
    {
        in1 = MOTOR2_IN1_PIN;
        in2 = MOTOR2_IN2_PIN;
    }

    pwm = constrain(
        pwm,
        -MOTOR_PWM_MAX,
        MOTOR_PWM_MAX
    );

    if (pwm > 0)
    {
        analogWrite(in2, 0);
        analogWrite(in1, pwm);
    }
    else if (pwm < 0)
    {
        analogWrite(in1, 0);
        analogWrite(in2, -pwm);
    }
    else
    {
        analogWrite(in1, 0);
        analogWrite(in2, 0);
    }
}

}

// =====================================================
// 2. 电机初始化
// =====================================================

/*
 * @description : 初始化 AT8833CQ 电机驱动
 */
void bspMotorInit()
{
    digitalWrite(MOTOR_SLEEP_PIN, LOW);

    pinMode(MOTOR_SLEEP_PIN, OUTPUT);

    digitalWrite(MOTOR_SLEEP_PIN, LOW);

    pinMode(MOTOR1_IN1_PIN, OUTPUT);
    pinMode(MOTOR1_IN2_PIN, OUTPUT);

    pinMode(MOTOR2_IN1_PIN, OUTPUT);
    pinMode(MOTOR2_IN2_PIN, OUTPUT);

    pinMode(MOTOR_FAULT_PIN, INPUT);

    writeMotorPWM(0, 0);
    writeMotorPWM(1, 0);

    motorDeadzonePWM[0] = MOTOR1_DEADZONE_PWM;
    motorDeadzonePWM[1] = MOTOR2_DEADZONE_PWM;

    motorInitialized = true;
    motorEnabled = false;
}

// =====================================================
// 3. 故障检测
// =====================================================

/*
 * @description : 检测 AT8833CQ 故障输出
 * @return      : true 表示检测到故障
 */
bool bspMotorFaultActive()
{
    if (!motorInitialized)
    {
        return true;
    }

    return digitalRead(MOTOR_FAULT_PIN) == LOW;
}

// =====================================================
// 4. 驱动器使能
// =====================================================

/*
 * @description : 唤醒电机驱动器
 * @return      : true 表示使能成功
 */
bool bspMotorEnable()
{
    if (!motorInitialized)
    {
        return false;
    }

    bspMotorStopAll();

    if (bspMotorFaultActive())
    {
        return false;
    }

    digitalWrite(MOTOR_SLEEP_PIN, HIGH);

    delay(2);

    if (bspMotorFaultActive())
    {
        bspMotorDisable();

        return false;
    }

    motorEnabled = true;

    return true;
}

// =====================================================
// 5. 驱动器关闭
// =====================================================

/*
 * @description : 停止电机并关闭驱动器
 */
void bspMotorDisable()
{
    if (motorInitialized)
    {
        bspMotorStopAll();
    }

    digitalWrite(MOTOR_SLEEP_PIN, LOW);

    motorEnabled = false;
}

// =====================================================
// 6. 双轮停止
// =====================================================

/*
 * @description : 停止左右两个电机
 */
void bspMotorStopAll()
{
    if (!motorInitialized)
    {
        return;
    }

    writeMotorPWM(0, 0);
    writeMotorPWM(1, 0);
}

// =====================================================
// 7. 原始 PWM 控制
// =====================================================

/*
 * @description : 设置指定电机原始 PWM
 *                不自动加入死区前馈
 * @param motor : 电机编号
 * @param pwm   : 有符号 PWM
 */
void bspMotorSetPWM(uint8_t motor, int16_t pwm)
{
    if (!motorInitialized || motor >= MOTOR_COUNT)
    {
        return;
    }

    pwm = constrain(
        pwm,
        -MOTOR_PWM_MAX,
        MOTOR_PWM_MAX
    );

    // 根据电机安装方向修正输出
    if (motor == 0 && MOTOR1_DIRECTION_INVERTED)
    {
        pwm = -pwm;
    }

    if (motor == 1 && MOTOR2_DIRECTION_INVERTED)
    {
        pwm = -pwm;
    }

    if (pwm == 0)
    {
        writeMotorPWM(motor, 0);

        return;
    }

    if (!motorEnabled)
    {
        return;
    }

    if (bspMotorFaultActive())
    {
        bspMotorDisable();

        return;
    }

    writeMotorPWM(motor, pwm);
}

// =====================================================
// 8. 死区前馈参数
// =====================================================

/*
 * @description : 获取指定电机死区前馈参数
 * @param motor : 电机编号
 * @return      : 死区前馈 PWM
 */
int16_t bspMotorGetDeadzonePWM(uint8_t motor)
{
    if (motor >= MOTOR_COUNT)
    {
        return 0;
    }

    return motorDeadzonePWM[motor];
}

/*
 * @description : 同时更新双轮死区前馈参数
 * @param m1PWM : M1 右轮前馈 PWM
 * @param m2PWM : M2 左轮前馈 PWM
 * @return      : true 表示设置成功
 */
bool bspMotorSetDeadzonePWM(
    int16_t m1PWM,
    int16_t m2PWM
)
{
    if (
        !motorInitialized ||
        motorEnabled
    )
    {
        return false;
    }

    // 全部参数通过验证后再更新
    if (
        m1PWM < 0 ||
        m1PWM > MOTOR_DEADZONE_MAX_PWM ||
        m2PWM < 0 ||
        m2PWM > MOTOR_DEADZONE_MAX_PWM
    )
    {
        return false;
    }

    motorDeadzonePWM[0] = m1PWM;
    motorDeadzonePWM[1] = m2PWM;

    return true;
}

// =====================================================
// 9. 驱动器状态
// =====================================================

/*
 * @description : 获取驱动器使能状态
 * @return      : true 表示已使能
 */
bool bspMotorIsEnabled()
{
    return motorEnabled;
}