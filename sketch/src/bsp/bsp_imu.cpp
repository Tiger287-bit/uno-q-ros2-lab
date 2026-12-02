#include "bsp_imu.h"

#include <Wire.h>


// =====================================================
// 1. 寄存器配置
// =====================================================

namespace
{

constexpr uint8_t REG_WHO_AM_I = 0x0F;

constexpr uint8_t REG_CTRL1_XL = 0x10;

constexpr uint8_t REG_CTRL2_G = 0x11;

constexpr uint8_t REG_CTRL3_C = 0x12;

constexpr uint8_t REG_STATUS = 0x1E;

constexpr uint8_t REG_OUTX_L_G = 0x22;


// =====================================================
// 2. 寄存器配置值
// =====================================================

// 加速度计：104 Hz，±2 g
constexpr uint8_t CTRL1_XL_CONFIG = 0x40;

// 陀螺仪：104 Hz，±500 dps
constexpr uint8_t CTRL2_G_CONFIG = 0x44;

// BDU = 1，IF_INC = 1，小端模式
constexpr uint8_t CTRL3_C_CONFIG = 0x44;

// 软件复位
constexpr uint8_t SW_RESET_MASK = 0x01;

// 加速度计数据就绪
constexpr uint8_t XLDA_MASK = 0x01;

// 陀螺仪数据就绪
constexpr uint8_t GDA_MASK = 0x02;


// =====================================================
// 3. 物理量转换系数
// =====================================================

// ±2 g：0.061 mg/LSB
constexpr float ACCEL_SENSITIVITY = 0.000061f;

// ±500 dps：17.5 mdps/LSB
constexpr float GYRO_SENSITIVITY = 0.0175f;

constexpr float GRAVITY_MPS2 = 9.80665f;

constexpr float DEG_TO_RAD_FACTOR =
    3.14159265358979323846f / 180.0f;


// =====================================================
// 4. 内部状态
// =====================================================

bool initialized = false;

uint8_t whoAmI = 0;


// =====================================================
// 5. I2C 寄存器操作
// =====================================================

/*
 * @description : 写入单个 IMU 寄存器
 * @param reg   : 寄存器地址
 * @param value : 写入数据
 * @return      : true 表示写入成功
 */
bool writeRegister(
    uint8_t reg,
    uint8_t value
)
{
    Wire.beginTransmission(IMU_I2C_ADDRESS);

    Wire.write(reg);

    Wire.write(value);

    return Wire.endTransmission() == 0;
}


/*
 * @description : 连续读取 IMU 寄存器
 * @param reg   : 起始寄存器地址
 * @param data  : 数据缓冲区
 * @param length : 读取字节数
 * @return      : true 表示读取成功
 */
bool readRegisters(
    uint8_t reg,
    uint8_t *data,
    uint8_t length
)
{
    if (data == nullptr || length == 0)
    {
        return false;
    }

    Wire.beginTransmission(IMU_I2C_ADDRESS);

    Wire.write(reg);

    // 保留总线，随后发送重复起始条件
    if (Wire.endTransmission(false) != 0)
    {
        return false;
    }

    const size_t received =
        Wire.requestFrom(
            IMU_I2C_ADDRESS,
            length
        );

    if (received != length)
    {
        while (Wire.available())
        {
            Wire.read();
        }

        return false;
    }

    for (uint8_t i = 0; i < length; i++)
    {
        const int value = Wire.read();

        if (value < 0)
        {
            return false;
        }

        data[i] = static_cast<uint8_t>(value);
    }

    return true;
}


/*
 * @description : 读取单个 IMU 寄存器
 * @param reg   : 寄存器地址
 * @param value : 输出寄存器数值
 * @return      : true 表示读取成功
 */
bool readRegister(
    uint8_t reg,
    uint8_t &value
)
{
    return readRegisters(
        reg,
        &value,
        1
    );
}


/*
 * @description : 写入寄存器并读取确认
 * @param reg   : 寄存器地址
 * @param value : 目标数值
 * @return      : true 表示配置正确
 */
bool configureRegister(
    uint8_t reg,
    uint8_t value
)
{
    if (!writeRegister(reg, value))
    {
        return false;
    }

    uint8_t readback = 0;

    if (!readRegister(reg, readback))
    {
        return false;
    }

    return readback == value;
}


// =====================================================
// 6. 数据转换
// =====================================================

/*
 * @description : 将两个字节转换为有符号原始数据
 * @param data  : 小端格式数据
 * @return      : 16 位有符号整数
 */
int16_t decodeInt16(const uint8_t *data)
{
    const uint16_t value =
        static_cast<uint16_t>(data[0]) |
        (
            static_cast<uint16_t>(data[1]) << 8
        );

    if (value >= 0x8000U)
    {
        return static_cast<int16_t>(
            static_cast<int32_t>(value) - 65536
        );
    }

    return static_cast<int16_t>(value);
}


/*
 * @description : 将加速度原始值转换为 m/s²
 * @param raw   : 原始数据
 * @return      : 加速度
 */
float convertAccel(int16_t raw)
{
    return
        static_cast<float>(raw) *
        ACCEL_SENSITIVITY *
        GRAVITY_MPS2;
}


/*
 * @description : 将陀螺仪原始值转换为 rad/s
 * @param raw   : 原始数据
 * @return      : 角速度
 */
float convertGyro(int16_t raw)
{
    return
        static_cast<float>(raw) *
        GYRO_SENSITIVITY *
        DEG_TO_RAD_FACTOR;
}

}


// =====================================================
// 7. IMU 初始化
// =====================================================

/*
 * @description : 初始化 LSM6DS3TR-C
 * @return      : true 表示初始化成功
 */
bool bspImuInit()
{
    if (initialized)
    {
        return true;
    }

    whoAmI = 0;

    // INT1 暂时不使用中断
    pinMode(IMU_INT1_PIN, INPUT);

    // UNO Q 扩展接口 SDA / SCL
    Wire.begin();

    Wire.setClock(IMU_I2C_CLOCK);

    delay(20);

    // -----------------------------------------
    // 7.1 检查芯片 ID
    // -----------------------------------------

    if (!readRegister(
        REG_WHO_AM_I,
        whoAmI
    ))
    {
        return false;
    }

    if (whoAmI != IMU_WHO_AM_I_VALUE)
    {
        return false;
    }

    // -----------------------------------------
    // 7.2 软件复位
    // -----------------------------------------

    if (!writeRegister(
        REG_CTRL3_C,
        SW_RESET_MASK
    ))
    {
        return false;
    }

    const uint32_t startedAt = millis();

    bool resetCompleted = false;

    while (millis() - startedAt < 100UL)
    {
        uint8_t status = 0;

        if (!readRegister(
            REG_CTRL3_C,
            status
        ))
        {
            return false;
        }

        if ((status & SW_RESET_MASK) == 0)
        {
            resetCompleted = true;

            break;
        }

        delay(2);
    }

    if (!resetCompleted)
    {
        return false;
    }

    // -----------------------------------------
    // 7.3 配置数据读取模式
    // -----------------------------------------

    if (!configureRegister(
        REG_CTRL3_C,
        CTRL3_C_CONFIG
    ))
    {
        return false;
    }

    // -----------------------------------------
    // 7.4 配置加速度计
    // -----------------------------------------

    if (!configureRegister(
        REG_CTRL1_XL,
        CTRL1_XL_CONFIG
    ))
    {
        return false;
    }

    // -----------------------------------------
    // 7.5 配置陀螺仪
    // -----------------------------------------

    if (!configureRegister(
        REG_CTRL2_G,
        CTRL2_G_CONFIG
    ))
    {
        return false;
    }

    // 等待传感器启动稳定
    delay(500);

    initialized = true;

    return true;
}


// =====================================================
// 8. 六轴数据读取
// =====================================================

/*
 * @description : 读取最新的六轴 IMU 数据
 * @param data  : 输出 IMU 数据
 * @return      : 数据读取结果
 */
ImuReadResult bspImuRead(ImuData &data)
{
    if (!initialized)
    {
        return ImuReadResult::ERROR;
    }

    uint8_t status = 0;

    if (!readRegister(
        REG_STATUS,
        status
    ))
    {
        return ImuReadResult::ERROR;
    }

    const uint8_t readyMask =
        XLDA_MASK | GDA_MASK;

    // 两组传感器都存在新数据时才进行读取
    if ((status & readyMask) != readyMask)
    {
        return ImuReadResult::NOT_READY;
    }

    uint8_t buffer[12] = {};

    // 从 0x22 连续读取至 0x2D
    if (!readRegisters(
        REG_OUTX_L_G,
        buffer,
        sizeof(buffer)
    ))
    {
        return ImuReadResult::ERROR;
    }

    ImuData sample = {};

    // 陀螺仪原始数据
    sample.raw.gx = decodeInt16(&buffer[0]);

    sample.raw.gy = decodeInt16(&buffer[2]);

    sample.raw.gz = decodeInt16(&buffer[4]);

    // 加速度计原始数据
    sample.raw.ax = decodeInt16(&buffer[6]);

    sample.raw.ay = decodeInt16(&buffer[8]);

    sample.raw.az = decodeInt16(&buffer[10]);

    // 转换为 SI 单位
    sample.ax = convertAccel(sample.raw.ax);

    sample.ay = convertAccel(sample.raw.ay);

    sample.az = convertAccel(sample.raw.az);

    sample.gx = convertGyro(sample.raw.gx);

    sample.gy = convertGyro(sample.raw.gy);

    sample.gz = convertGyro(sample.raw.gz);

    sample.timestampUs = micros();

    data = sample;

    return ImuReadResult::OK;
}


// =====================================================
// 9. IMU 状态读取
// =====================================================

/*
 * @description : 获取 IMU 芯片识别码
 * @return      : WHO_AM_I 数值
 */
uint8_t bspImuGetWhoAmI()
{
    return whoAmI;
}


/*
 * @description : 获取 IMU 初始化状态
 * @return      : true 表示初始化成功
 */
bool bspImuIsReady()
{
    return initialized;
}