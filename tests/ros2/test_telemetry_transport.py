"""
@description : 底盘遥测RPC性能对比测试
             : 比较原有3次RPC和统一1次RPC
"""

import json
import math
import statistics
import time

from arduino.app_utils import Bridge


# =====================================================
# 1. 测试配置
# =====================================================

SAMPLES = 30

RPC_TIMEOUT_S = 1.0

ROUND_INTERVAL_S = 0.2

LEGACY_METHODS = (
    ("motor_pid_lab_get_encoder_snapshot", 6),
    ("motor_pid_lab_get_speed_snapshot_v4", 23),
    ("motor_pid_lab_chassis_get_state", 58)
)

UNIFIED_METHOD = "uno_q_get_telemetry_v1"


# =====================================================
# 2. 数据检查
# =====================================================

def validate_csv(payload, expected_fields):
    """
    @description : 检查CSV快照长度及数值有效性
    @param payload         : CSV字符串
    @param expected_fields : 预期字段数量
    @return                : 解析后的字符串字段
    """

    if not isinstance(payload, str):
        raise TypeError("Invalid CSV type.")

    parts = payload.split(",")

    if len(parts) != expected_fields:
        raise ValueError(
            f"Expected {expected_fields} fields, "
            f"got {len(parts)}"
        )

    for value in parts:

        if not math.isfinite(float(value)):
            raise ValueError(
                "Non-finite telemetry value."
            )

    return parts


# =====================================================
# 3. 原有遥测读取
# =====================================================

def read_legacy():
    """
    @description : 使用原有三个RPC读取底盘遥测
    @return      : RPC总耗时及有效负载大小
    """

    started = time.perf_counter()

    payloads = [
        Bridge.call(
            method,
            timeout=RPC_TIMEOUT_S
        )
        for method, fields in LEGACY_METHODS
    ]

    elapsed_ms = (
        time.perf_counter() - started
    ) * 1000

    for payload, (_, fields) in zip(
        payloads, LEGACY_METHODS
    ):

        validate_csv(payload, fields)

    size = sum(
        len(payload.encode("utf-8"))
        for payload in payloads
    )

    return elapsed_ms, size


# =====================================================
# 4. 统一遥测读取
# =====================================================

def read_unified():
    """
    @description : 使用一次RPC读取统一底盘遥测
    @return      : RPC往返耗时及有效负载大小
    """

    started = time.perf_counter()

    payload = Bridge.call(
        UNIFIED_METHOD,
        timeout=RPC_TIMEOUT_S
    )

    elapsed_ms = (
        time.perf_counter() - started
    ) * 1000

    if not isinstance(payload, str):
        raise TypeError(
            "Invalid unified RPC response."
        )

    parts = payload.split("|")

    if len(parts) != 4 or parts[0] != "1":
        raise ValueError(
            "Invalid unified telemetry protocol."
        )

    for data, (_, fields) in zip(
        parts[1:], LEGACY_METHODS
    ):

        validate_csv(data, fields)

    size = len(payload.encode("utf-8"))

    return elapsed_ms, size


# =====================================================
# 5. 性能统计
# =====================================================

def summarize(samples, calls_per_round):
    """
    @description : 汇总RPC性能测试结果
    @param samples         : 耗时与负载大小样本
    @param calls_per_round : 每轮RPC调用次数
    @return                : 性能统计字典
    """

    latencies = [
        latency for latency, size in samples
    ]

    sizes = [
        size for latency, size in samples
    ]

    ordered = sorted(latencies)

    p95_index = max(
        0,
        math.ceil(len(ordered) * 0.95) - 1
    )

    return {
        "samples": len(samples),
        "calls_per_round": calls_per_round,
        "mean_ms": round(
            statistics.mean(latencies), 3
        ),
        "median_ms": round(
            statistics.median(latencies), 3
        ),
        "p95_ms": round(
            ordered[p95_index], 3
        ),
        "max_ms": round(
            max(latencies), 3
        ),
        "mean_payload_bytes": round(
            statistics.mean(sizes), 1
        ),
        "max_payload_bytes": max(sizes)
    }


# =====================================================
# 6. 测试入口
# =====================================================

def main():
    """
    @description : 交替执行新旧遥测接口性能测试
    """

    legacy = []

    unified = []

    # 预热RPC连接，不计入统计。
    read_legacy()
    read_unified()

    print(
        "===== Telemetry RPC Benchmark =====",
        flush=True
    )

    for index in range(SAMPLES):

        # 交替测试顺序，减小运行环境变化的影响。
        if index % 2 == 0:

            legacy.append(read_legacy())

            time.sleep(ROUND_INTERVAL_S)

            unified.append(read_unified())

        else:

            unified.append(read_unified())

            time.sleep(ROUND_INTERVAL_S)

            legacy.append(read_legacy())

        time.sleep(ROUND_INTERVAL_S)

        print(
            f"[{index + 1}/{SAMPLES}] "
            f"legacy={legacy[-1][0]:.3f}ms, "
            f"unified={unified[-1][0]:.3f}ms",
            flush=True
        )

    old = summarize(legacy, 3)

    new = summarize(unified, 1)

    result = {
        "legacy": old,
        "unified": new,
        "rpc_call_reduction_percent": 66.67,
        "mean_latency_reduction_percent": round(
            (
                1 -
                new["mean_ms"] / old["mean_ms"]
            ) * 100,
            2
        )
    }

    print()
    print(json.dumps(result, indent=4))

    print(
        "[PASS] Unified telemetry transport"
    )


if __name__ == "__main__":
    main()
