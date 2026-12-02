#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include <Arduino.h>

/*
 * @description : 初始化 AT8833CQ 电机驱动
 */
void bspMotorInit();

/*
 * @description : 唤醒并使能 AT8833CQ
 * @return      : true 表示使能成功
 */
bool bspMotorEnable();

/*
 * @description : 停止全部电机并关闭驱动器
 */
void bspMotorDisable();

/*
 * @description : 停止左右两个电机
 */
void bspMotorStopAll();

/*
 * @description : 设置指定电机原始 PWM
 * @param motor : 0 为 M1 右轮，1 为 M2 左轮
 * @param pwm   : 有符号 PWM，范围 -255～255
 */
void bspMotorSetPWM(uint8_t motor, int16_t pwm);

/*
 * @description : 查询驱动器是否已经使能
 * @return      : true 表示已经使能
 */
bool bspMotorIsEnabled();

/*
 * @description : 查询 AT8833CQ 是否报告故障
 * @return      : true 表示检测到故障
 */
bool bspMotorFaultActive();

/*
 * @description : 获取指定电机死区前馈参数
 * @param motor : 电机编号
 * @return      : 死区前馈 PWM
 */
int16_t bspMotorGetDeadzonePWM(uint8_t motor);

/*
 * @description : 同时设置双轮死区前馈参数
 *                仅允许在驱动器关闭时修改
 * @param m1PWM : M1 右轮死区前馈
 * @param m2PWM : M2 左轮死区前馈
 * @return      : true 表示设置成功
 */
bool bspMotorSetDeadzonePWM(
    int16_t m1PWM,
    int16_t m2PWM
);

#endif