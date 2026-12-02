#include "bsp_lidar.h"

#include <zephyr/kernel.h>

namespace
{

constexpr uint8_t CMD_STOP       = 0x25;
constexpr uint8_t CMD_GET_INFO   = 0x50;
constexpr uint8_t CMD_GET_HEALTH = 0x52;
constexpr uint8_t CMD_SCAN       = 0x20;

constexpr uint32_t TIMEOUT_MS = 2000;

struct Descriptor
{
    uint32_t size;
    uint8_t mode;
    uint8_t type;
};

/*
 * @description : 发送激光雷达控制指令
 * @param command : 雷达指令编码
 */
void sendCommand(uint8_t command)
{
    const uint8_t packet[] = {
        0xA5, command
    };

    Serial1.write(packet, sizeof(packet));
}

/*
 * @description : 读取小端序16位无符号整数
 * @param data : 原始数据缓冲区
 * @return      : 解析后的16位整数
 */
uint16_t readLE16(const uint8_t *data)
{
    return
        static_cast<uint16_t>(data[0]) |
        (static_cast<uint16_t>(data[1]) << 8);
}

/*
 * @description : 读取小端序32位无符号整数
 * @param data : 原始数据缓冲区
 * @return      : 解析后的32位整数
 */
uint32_t readLE32(const uint8_t *data)
{
    return
        static_cast<uint32_t>(data[0]) |
        (static_cast<uint32_t>(data[1]) << 8) |
        (static_cast<uint32_t>(data[2]) << 16) |
        (static_cast<uint32_t>(data[3]) << 24);
}

/*
 * @description : 清理雷达串口接收缓冲区
 * @param durationMs : 清理持续时间，单位 ms
 */
void drainRx(uint32_t durationMs)
{
    const uint32_t started = millis();

    while (millis() - started < durationMs)
    {
        // Bounded work per scheduling interval.
        for (int i = 0; i < 128; i++)
        {
            if (Serial1.read() < 0)
            {
                break;
            }
        }

        k_sleep(K_MSEC(1));
    }
}

/*
 * @description : 在规定时间内读取指定长度的串口数据
 * @param data   : 输出数据缓冲区
 * @param length : 预期读取字节数
 * @return      : true 表示完整读取成功
 */
bool readExact(uint8_t *data, size_t length)
{
    size_t received = 0;

    const uint32_t started = millis();

    while (
        received < length &&
        millis() - started < TIMEOUT_MS
    )
    {
        const int value = Serial1.read();

        if (value < 0)
        {
            k_sleep(K_MSEC(1));
            continue;
        }

        data[received++] =
            static_cast<uint8_t>(value);
    }

    return received == length;
}

/*
 * @description : 读取并解析雷达应答描述符
 * @param desc : 输出应答描述符
 * @return      : true 表示成功获取描述符
 */
bool readDescriptor(Descriptor &desc)
{
    uint8_t header[7] = {};
    size_t index = 0;

    const uint32_t started = millis();

    while (millis() - started < TIMEOUT_MS)
    {
        // Limit processing of malformed input.
        for (int i = 0; i < 128; i++)
        {
            const int value = Serial1.read();

            if (value < 0)
            {
                break;
            }

            const uint8_t byte =
                static_cast<uint8_t>(value);

            if (index == 0)
            {
                if (byte == 0xA5)
                {
                    header[index++] = byte;
                }

                continue;
            }

            if (index == 1 && byte != 0x5A)
            {
                index = byte == 0xA5 ? 1 : 0;
                continue;
            }

            header[index++] = byte;

            if (index == sizeof(header))
            {
                const uint32_t encoded =
                    readLE32(header + 2);

                desc.size = encoded & 0x3FFFFFFFUL;
                desc.mode = encoded >> 30;
                desc.type = header[6];

                return true;
            }
        }

        k_sleep(K_MSEC(1));
    }

    return false;
}

/*
 * @description : 发送雷达指令并读取单次应答数据
 * @param command      : 雷达指令编码
 * @param responseType : 预期应答类型
 * @param data         : 输出数据缓冲区
 * @param length       : 预期数据长度
 * @return      : true 表示应答读取成功
 */
bool request(
    uint8_t command,
    uint8_t responseType,
    uint8_t *data,
    size_t length
)
{
    drainRx(50);

    sendCommand(command);

    Descriptor desc = {};

    if (!readDescriptor(desc))
    {
        return false;
    }

    if (
        desc.size != length ||
        desc.mode != 0 ||
        desc.type != responseType
    )
    {
        return false;
    }

    return readExact(data, length);
}

}

/*
 * @description : 初始化 Serial1 并停止已有扫描任务
 */
void bspLidarInit()
{
    Serial1.begin(LIDAR_UART_BAUDRATE);

    k_sleep(K_MSEC(300));

    bspLidarStop();
}

/*
 * @description : 发送停止扫描指令并清理串口缓存
 */
void bspLidarStop()
{
    sendCommand(CMD_STOP);

    drainRx(300);
}

/*
 * @description : 读取激光雷达设备信息
 * @param info : 输出型号及软硬件版本
 * @return      : true 表示读取成功
 */
bool bspLidarGetInfo(LidarDeviceInfo &info)
{
    uint8_t data[20] = {};

    if (!request(
        CMD_GET_INFO,
        0x04,
        data,
        sizeof(data)
    ))
    {
        return false;
    }

    info.model = data[0];
    info.firmwareMinor = data[1];
    info.firmwareMajor = data[2];
    info.hardware = data[3];

    return true;
}

/*
 * @description : 读取激光雷达健康状态
 * @param status    : 输出设备健康状态
 * @param errorCode : 输出设备错误代码
 * @return      : true 表示状态读取成功
 */
bool bspLidarGetHealth(
    uint8_t &status,
    uint16_t &errorCode
)
{
    uint8_t data[3] = {};

    if (!request(
        CMD_GET_HEALTH,
        0x06,
        data,
        sizeof(data)
    ))
    {
        return false;
    }

    status = data[0];
    errorCode = readLE16(data + 1);

    return status <= 2;
}

/*
 * @description : 启动雷达标准扫描并检查应答格式
 * @return      : true 表示标准扫描启动成功
 */
bool bspLidarStart()
{
    drainRx(50);

    sendCommand(CMD_SCAN);

    Descriptor desc = {};

    return
        readDescriptor(desc) &&
        desc.size == 5 &&
        desc.mode == 1 &&
        desc.type == 0x81;
}

/*
 * @description : 获取雷达串口当前可读取的数据量
 * @return      : 当前可读取的字节数量
 */
int bspLidarAvailable()
{
    return Serial1.available();
}

/*
 * @description : 读取雷达串口中的一个字节
 * @return      : 字节值，-1 表示无可用数据
 */
int bspLidarRead()
{
    return Serial1.read();
}

/*
 * @description : 解析雷达标准5字节测距节点
 * @param data  : 原始测距节点数据
 * @param point : 输出角度、距离及质量
 * @return      : true 表示节点解析成功
 */
bool bspLidarDecodeNode(
    const uint8_t *data,
    LidarPoint &point
)
{
    const bool sync =
        (data[0] & 0x01) != 0;

    const bool inverse =
        (data[0] & 0x02) != 0;

    if (
        sync == inverse ||
        (data[1] & 0x01) == 0
    )
    {
        return false;
    }

    const uint16_t angleQ6 =
        readLE16(data + 1) >> 1;

    if (angleQ6 >= 360U * 64U)
    {
        return false;
    }

    point.sync = sync;

    point.quality = data[0] >> 2;

    point.angleDeg =
        static_cast<float>(angleQ6) / 64.0f;

    point.distanceMm =
        static_cast<float>(
            readLE16(data + 3)
        ) / 4.0f;

    return true;
}
