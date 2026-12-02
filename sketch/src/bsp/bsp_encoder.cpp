#include "bsp_encoder.h"
#include "../config.h"

namespace
{

volatile int32_t encoderCount[MOTOR_COUNT] = {0, 0};

volatile uint8_t encoderState[MOTOR_COUNT] = {0, 0};

bool encoderInitialized = false;


// AB 相四倍频解码表
static const int8_t encoderTable[16] =
{
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};


/*
 * @description         : 读取指定电机 AB 相状态
 * @param - motor       : 0 为 M1，1 为 M2
 * @return              : A 为高位，B 为低位
 */
uint8_t readEncoderState(uint8_t motor)
{
    uint8_t a;
    uint8_t b;

    if (motor == 0)
    {
        a = digitalRead(ENCODER1_A_PIN);
        b = digitalRead(ENCODER1_B_PIN);
    }
    else
    {
        a = digitalRead(ENCODER2_A_PIN);
        b = digitalRead(ENCODER2_B_PIN);
    }

    return (a << 1) | b;
}


/*
 * @description         : 更新指定电机的 AB 相状态及累计计数
 * @param motor         : 电机编号，0 为 M1 右轮，1 为 M2 左轮
 * @return              : void，无返回值
 */
void updateEncoder(uint8_t motor)
{
    // 读取当前 AB 相状态
    uint8_t currentState = readEncoderState(motor);

    // 获取上一次 AB 相状态
    uint8_t previousState = encoderState[motor];

    // 根据前后状态组合查表
    uint8_t index = (previousState << 2) | currentState;

    // 获取编码器计数增量
    int8_t delta = encoderTable[index];

    // 根据各电机的安装方向修正编码器计数
    if (motor == 0 && ENCODER1_DIRECTION_INVERTED)
    {
        delta = -delta;
    }
    else if (motor == 1 && ENCODER2_DIRECTION_INVERTED)
    {
        delta = -delta;
    }

    // 更新累计编码器计数
    encoderCount[motor] += delta;

    // 保存当前 AB 相状态
    encoderState[motor] = currentState;
}


/*
 * @description         : M1 右轮 A 相中断回调
 * @return              : void，无返回值
 */
void encoder1AISR()
{
    updateEncoder(0);
}


/*
 * @description         : M1 右轮 B 相中断回调
 * @return              : void，无返回值
 */
void encoder1BISR()
{
    updateEncoder(0);
}


/*
 * @description         : M2 左轮 A 相中断回调
 * @return              : void，无返回值
 */
void encoder2AISR()
{
    updateEncoder(1);
}


/*
 * @description         : M2 左轮 B 相中断回调
 * @return              : void，无返回值
 */
void encoder2BISR()
{
    updateEncoder(1);
}

}


// =====================================================
// 1. 编码器初始化
// =====================================================

/*
 * @description         : 初始化左右轮 AB 相编码器
 * @return              : true 表示初始化成功
 */
bool bspEncoderInit()
{
    if (encoderInitialized)
    {
        return true;
    }

    pinMode(ENCODER1_A_PIN, INPUT);
    pinMode(ENCODER1_B_PIN, INPUT);

    pinMode(ENCODER2_A_PIN, INPUT);
    pinMode(ENCODER2_B_PIN, INPUT);

    int irqM1A = digitalPinToInterrupt(ENCODER1_A_PIN);
    int irqM1B = digitalPinToInterrupt(ENCODER1_B_PIN);

    int irqM2A = digitalPinToInterrupt(ENCODER2_A_PIN);
    int irqM2B = digitalPinToInterrupt(ENCODER2_B_PIN);

    if (
        irqM1A < 0 ||
        irqM1B < 0 ||
        irqM2A < 0 ||
        irqM2B < 0
    )
    {
        return false;
    }

    noInterrupts();

    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
        encoderCount[i] = 0;
    }

    encoderState[0] = readEncoderState(0);
    encoderState[1] = readEncoderState(1);

    interrupts();

    attachInterrupt(irqM1A, encoder1AISR, CHANGE);
    attachInterrupt(irqM1B, encoder1BISR, CHANGE);

    attachInterrupt(irqM2A, encoder2AISR, CHANGE);
    attachInterrupt(irqM2B, encoder2BISR, CHANGE);

    encoderInitialized = true;

    return true;
}


// =====================================================
// 2. 编码器计数读取
// =====================================================

/*
 * @description         : 获取指定电机累计编码器计数
 * @param - motor       : 0 为 M1，1 为 M2
 * @return              : 累计计数
 */
int32_t bspEncoderGetCount(uint8_t motor)
{
    if (!encoderInitialized || motor >= MOTOR_COUNT)
    {
        return 0;
    }

    noInterrupts();

    int32_t count = encoderCount[motor];

    interrupts();

    return count;
}


// =====================================================
// 3. 编码器计数清零
// =====================================================

/*
 * @description         : 清零指定电机计数
 * @param - motor       : 0 为 M1，1 为 M2
 * @return              : void，无返回值
 */
void bspEncoderResetCount(uint8_t motor)
{
    if (motor >= MOTOR_COUNT)
    {
        return;
    }

    noInterrupts();

    encoderCount[motor] = 0;

    interrupts();
}


/*
 * @description         : 清零左右轮计数
 * @return              : void，无返回值
 */
void bspEncoderResetAll()
{
    noInterrupts();

    encoderCount[0] = 0;
    encoderCount[1] = 0;

    interrupts();
}


// =====================================================
// 4. 双轮原子计数读取
// =====================================================

/*
 * @description         : 在同一个临界区读取左右轮计数
 * @param - m1Count     : M1 右轮累计计数
 * @param - m2Count     : M2 左轮累计计数
 * @return              : true 表示读取成功
 */
bool bspEncoderGetCounts(
    int32_t &m1Count,
    int32_t &m2Count
)
{
    if (!encoderInitialized)
    {
        m1Count = 0;
        m2Count = 0;

        return false;
    }

    noInterrupts();

    m1Count = encoderCount[0];
    m2Count = encoderCount[1];

    interrupts();

    return true;
}