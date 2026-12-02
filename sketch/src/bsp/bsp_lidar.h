#ifndef BSP_LIDAR_H
#define BSP_LIDAR_H

#include <Arduino.h>

constexpr uint32_t LIDAR_UART_BAUDRATE = 460800;

struct LidarDeviceInfo
{
    uint8_t model;
    uint8_t firmwareMajor;
    uint8_t firmwareMinor;
    uint8_t hardware;
};

struct LidarPoint
{
    bool sync;
    uint8_t quality;
    float angleDeg;
    float distanceMm;
};

void bspLidarInit();

void bspLidarStop();

bool bspLidarGetInfo(LidarDeviceInfo &info);

bool bspLidarGetHealth(
    uint8_t &status,
    uint16_t &errorCode
);

bool bspLidarStart();

int bspLidarAvailable();

int bspLidarRead();

bool bspLidarDecodeNode(
    const uint8_t *data,
    LidarPoint &point
);

#endif
