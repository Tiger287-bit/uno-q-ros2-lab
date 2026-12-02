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

/*
 * @description : 初始化 Serial1 并停止已有扫描任务
 */
void bspLidarInit();

/*
 * @description : 发送停止扫描指令并清理串口缓存
 */
void bspLidarStop();

/*
 * @description : 读取激光雷达设备信息
 * @param info : 输出型号及软硬件版本
 * @return      : true 表示读取成功
 */
bool bspLidarGetInfo(LidarDeviceInfo &info);

/*
 * @description : 读取激光雷达健康状态
 * @param status    : 输出设备健康状态
 * @param errorCode : 输出设备错误代码
 * @return      : true 表示状态读取成功
 */
bool bspLidarGetHealth(
    uint8_t &status,
    uint16_t &errorCode
);

/*
 * @description : 启动雷达标准扫描并检查应答格式
 * @return      : true 表示标准扫描启动成功
 */
bool bspLidarStart();

/*
 * @description : 获取雷达串口当前可读取的数据量
 * @return      : 当前可读取的字节数量
 */
int bspLidarAvailable();

/*
 * @description : 读取雷达串口中的一个字节
 * @return      : 字节值，-1 表示无可用数据
 */
int bspLidarRead();

/*
 * @description : 解析雷达标准5字节测距节点
 * @param data  : 原始测距节点数据
 * @param point : 输出角度、距离及质量
 * @return      : true 表示节点解析成功
 */
bool bspLidarDecodeNode(
    const uint8_t *data,
    LidarPoint &point
);

#endif
