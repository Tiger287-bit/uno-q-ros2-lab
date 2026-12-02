/*
 * @description : Motor PID Lab 轮速数据处理
 */

import {
    HARDWARE_CONFIG
} from "../config.js";


// =====================================================
// 1. 速度转换参数
// =====================================================

export const WHEEL_CIRCUMFERENCE_MM =
    Math.PI * HARDWARE_CONFIG.chassis.wheelDiameter;

export const RPM_TO_MMPS =
    WHEEL_CIRCUMFERENCE_MM / 60;


// =====================================================
// 2. RPM 转换为 mm/s
// =====================================================

/*
 * @description : 将转速转换为车轮线速度
 * @param rpm   : 电机转速
 * @return      : 线速度，单位 mm/s
 */
export function rpmToMmps(rpm) {

    if (!Number.isFinite(rpm)) {

        return null;

    }

    return rpm * RPM_TO_MMPS;

}


// =====================================================
// 3. mm/s 转换为 RPM
// =====================================================

/*
 * @description : 将线速度转换为转速
 * @param mmps  : 线速度，单位 mm/s
 * @return      : 电机转速
 */
export function mmpsToRpm(mmps) {

    if (!Number.isFinite(mmps)) {

        return null;

    }

    return mmps / RPM_TO_MMPS;

}


// =====================================================
// 4. 遥测数值验证
// =====================================================

/*
 * @description : 获取有效遥测数值
 * @param value : 输入数值
 * @return      : 有效数值或 null
 */
function validNumber(value) {

    return Number.isFinite(value)

        ? value

        : null;

}


// =====================================================
// 5. MCU 原生速度数据
// =====================================================

/*
 * @description : 获取 MCU 双单位速度状态
 * @param data  : 单轮遥测数据
 * @return      : 标准轮速数据
 */
export function getWheelSpeed(data = {}) {

    data = data ?? {};

    return {

        // 原生 mm/s 数据

        targetMMPS: validNumber(
            data.target_mmps
        ),

        actualMMPS: validNumber(
            data.actual_mmps
        ),

        errorMMPS: validNumber(
            data.error_mmps
        ),

        // 原生 RPM 数据

        targetRPM: validNumber(
            data.target_rpm
        ),

        actualRPM: validNumber(
            data.actual_rpm ?? data.rpm
        ),

        errorRPM: validNumber(
            data.error_rpm
        )

    };

}


// =====================================================
// 6. 数值格式化
// =====================================================

/*
 * @description : 格式化遥测指标
 * @param value : 输入数值
 * @param digits : 小数位数
 * @return      : 格式化字符串
 */
export function formatMetric(
    value,
    digits = 2
) {

    return Number.isFinite(value)

        ? value.toFixed(digits)

        : "--";

}