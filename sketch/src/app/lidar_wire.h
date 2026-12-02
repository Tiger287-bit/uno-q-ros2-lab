#ifndef LIDAR_WIRE_H
#define LIDAR_WIRE_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "lidar_scan.h"

namespace LidarWire
{

constexpr size_t HEADER_SIZE = 24;
constexpr size_t RANGE_SIZE = LIDAR_BINS * 2;
constexpr size_t BITMAP_SIZE = (LIDAR_BINS + 7) / 8;

constexpr size_t BODY_SIZE =
    HEADER_SIZE + RANGE_SIZE + BITMAP_SIZE;

constexpr size_t PACKET_SIZE = BODY_SIZE + 4;

constexpr uint32_t MAX_FRAME_AGE_MS = 300;

static_assert(PACKET_SIZE == 793, "Invalid packet size");

/*
 * @description : 以小端字节序写入16位无符号整数
 * @param p     : 目标缓冲区地址
 * @param value : 待写入整数
 */
inline void writeU16(uint8_t *p, uint16_t value)
{
    p[0] = value & 0xFF;
    p[1] = (value >> 8) & 0xFF;
}

/*
 * @description : 以小端字节序写入32位无符号整数
 * @param p     : 目标缓冲区地址
 * @param value : 待写入整数
 */
inline void writeU32(uint8_t *p, uint32_t value)
{
    p[0] = value & 0xFF;
    p[1] = (value >> 8) & 0xFF;
    p[2] = (value >> 16) & 0xFF;
    p[3] = (value >> 24) & 0xFF;
}

/*
 * @description : 将完整扫描帧编码为二进制协议数据
 * @param frame : 待编码扫描帧
 * @param out   : 输出二进制缓冲区
 */
inline void encodeBody(
    const LidarFrame &frame,
    uint8_t *out
)
{
    memset(out, 0, BODY_SIZE);

    // Magic and independent wire version.
    out[0] = 'L';
    out[1] = 'D';
    out[2] = 'R';
    out[3] = 1;

    writeU32(out + 4, frame.sequence);

    // Offset 8: frame end age, added by RPC handler.
    writeU32(out + 8, 0);

    writeU32(out + 12, frame.periodMs);

    writeU16(out + 16, frame.nodes);
    writeU16(out + 18, frame.observedBins);
    writeU16(out + 20, frame.validBins);
    writeU16(out + 22, LIDAR_BINS);

    for (uint16_t i = 0; i < LIDAR_BINS; i++)
    {
        writeU16(
            out + HEADER_SIZE + i * 2,
            frame.ranges[i]
        );

        if (frame.observed[i])
        {
            out[
                HEADER_SIZE +
                RANGE_SIZE +
                i / 8
            ] |= static_cast<uint8_t>(
                1U << (i % 8)
            );
        }
    }
}

/*
 * @description : 计算二进制数据的 CRC32 校验值
 * @param data   : 原始数据缓冲区
 * @param length : 待校验数据长度
 * @return      : 32位 CRC 校验结果
 */
inline uint32_t crc32(
    const uint8_t *data,
    size_t length
)
{
    uint32_t crc = 0xFFFFFFFFUL;

    for (size_t i = 0; i < length; i++)
    {
        crc ^= data[i];

        for (uint8_t bit = 0; bit < 8; bit++)
        {
            const uint32_t mask =
                0U - (crc & 1U);

            crc =
                (crc >> 1) ^
                (0xEDB88320UL & mask);
        }
    }

    return crc ^ 0xFFFFFFFFUL;
}

}

#endif
