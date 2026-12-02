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

void sendCommand(uint8_t command)
{
    const uint8_t packet[] = {
        0xA5, command
    };

    Serial1.write(packet, sizeof(packet));
}

uint16_t readLE16(const uint8_t *data)
{
    return
        static_cast<uint16_t>(data[0]) |
        (static_cast<uint16_t>(data[1]) << 8);
}

uint32_t readLE32(const uint8_t *data)
{
    return
        static_cast<uint32_t>(data[0]) |
        (static_cast<uint32_t>(data[1]) << 8) |
        (static_cast<uint32_t>(data[2]) << 16) |
        (static_cast<uint32_t>(data[3]) << 24);
}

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

void bspLidarInit()
{
    Serial1.begin(LIDAR_UART_BAUDRATE);

    k_sleep(K_MSEC(300));

    bspLidarStop();
}

void bspLidarStop()
{
    sendCommand(CMD_STOP);

    drainRx(300);
}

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

int bspLidarAvailable()
{
    return Serial1.available();
}

int bspLidarRead()
{
    return Serial1.read();
}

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
