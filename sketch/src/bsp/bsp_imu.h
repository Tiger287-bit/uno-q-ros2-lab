#ifndef BSP_IMU_H
#define BSP_IMU_H

#include <Arduino.h>

// =====================================================
// 1. IMU 硬件配置
// =====================================================

constexpr uint8_t IMU_I2C_ADDRESS = 0x6A;

constexpr uint8_t IMU_INT1_PIN = A3;

constexpr uint32_t IMU_I2C_CLOCK = 400000UL;

constexpr uint8_t IMU_WHO_AM_I_VALUE = 0x6A;


// =====================================================
// 2. IMU 数据结构
// =====================================================

struct ImuRawData
{
    int16_t ax;
    int16_t ay;
    int16_t az;

    int16_t gx;
    int16_t gy;
    int16_t gz;
};


struct ImuData
{
    // 六轴原始数据
    ImuRawData raw;

    // 加速度，单位 m/s²
    float ax;
    float ay;
    float az;

    // 角速度，单位 rad/s
    float gx;
    float gy;
    float gz;

    // MCU 采样时间，单位 us
    uint32_t timestampUs;
};


// =====================================================
// 3. 读取结果
// =====================================================

enum class ImuReadResult : uint8_t
{
    OK = 0,

    NOT_READY = 1,

    ERROR = 2
};


// =====================================================
// 4. 模块接口
// =====================================================

/*
 * @description : 初始化 LSM6DS3TR-C
 * @return      : true 表示初始化成功
 */
bool bspImuInit();


/*
 * @description : 读取六轴 IMU 数据
 * @param data  : 输出 IMU 数据
 * @return      : 本次读取结果
 */
ImuReadResult bspImuRead(ImuData &data);


/*
 * @description : 获取 IMU 芯片识别码
 * @return      : 最近读取的 WHO_AM_I 值
 */
uint8_t bspImuGetWhoAmI();


/*
 * @description : 检查 IMU 是否初始化成功
 * @return      : true 表示初始化成功
 */
bool bspImuIsReady();


#endif