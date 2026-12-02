"""
Read-only transport benchmark.
Keep the motor driver disabled during testing.
"""

import json
import statistics
import time
import sys

from arduino.app_utils import Bridge
from lidar_frame import decode_lidar_frame


METHOD = "uno_q_lidar_get_frame"

RATES = [2, 5, 8, 10]
DURATION_S = 20
RPC_TIMEOUT_S = 0.5


def benchmark(rate):

    """
    @description : 执行指定频率的雷达跨核传输性能测试
    @param rate : RPC 请求频率，单位 Hz
    """

    interval = 1.0 / rate

    calls = 0
    unique = 0
    duplicates = 0
    empty = 0
    skipped_sequences = 0

    last_sequence = None
    last_frame = None

    latency_ms = []
    frame_age_ms = []

    started = time.monotonic()

    while time.monotonic() - started < DURATION_S:

        call_started = time.monotonic()

        packet = Bridge.call(
            METHOD,
            timeout=RPC_TIMEOUT_S
        )

        elapsed = (
            time.monotonic() - call_started
        )

        latency_ms.append(elapsed * 1000)

        calls += 1

        # Any malformed frame aborts the benchmark.
        frame = decode_lidar_frame(packet)

        if frame is None:

            empty += 1

            if empty >= 3:
                raise RuntimeError(
                    "Too many empty frame responses"
                )

        else:

            sequence = frame["sequence"]

            frame_age_ms.append(frame["age_ms"])

            if last_sequence is not None:

                if sequence < last_sequence:
                    raise RuntimeError(
                        "MCU sequence moved backward"
                    )

                if sequence == last_sequence:
                    duplicates += 1

                else:
                    unique += 1

                    skipped_sequences += (
                        sequence - last_sequence - 1
                    )

            else:
                unique += 1

            last_sequence = sequence
            last_frame = frame

        # Never issue catch-up bursts.
        remaining = (
            interval
            - (time.monotonic() - call_started)
        )

        if remaining > 0:
            time.sleep(remaining)

    total_seconds = time.monotonic() - started

    sorted_latency = sorted(latency_ms)

    p95_index = min(
        len(sorted_latency) - 1,
        max(0, int(len(sorted_latency) * 0.95 + 0.999) - 1)
    )

    result = {
        "requested_hz": rate,
        "duration_s": round(total_seconds, 2),
        "rpc_calls": calls,
        "rpc_actual_hz": round(
            calls / total_seconds, 3
        ),
        "unique_frames": unique,
        "unique_frames_hz": round(
            unique / total_seconds, 3
        ),
        "duplicate_frames": duplicates,
        "empty_responses": empty,
        "skipped_sequences": skipped_sequences,
        "rpc_mean_ms": round(
            statistics.mean(latency_ms), 3
        ),
        "rpc_p95_ms": round(
            sorted_latency[p95_index], 3
        ),
        "rpc_max_ms": round(
            max(latency_ms), 3
        ),
        "frame_age_mean_ms": round(
            statistics.mean(frame_age_ms), 3
        ) if frame_age_ms else None,
        "frame_age_max_ms": max(
            frame_age_ms
        ) if frame_age_ms else None
    }

    print(json.dumps(result, indent=4), flush=True)

    if last_frame is None:
        raise RuntimeError("No valid frame received")

    print("Latest frame:", {
        key: last_frame[key]
        for key in (
            "sequence",
            "period_ms",
            "nodes",
            "observed_bins",
            "valid_bins"
        )
    }, flush=True)

    print("Range samples:")

    for angle in range(0, 360, 30):

        print(
            f"{angle:3d} deg: "
            f"{last_frame['ranges_mm'][angle]} mm",
            flush=True
        )


def main():

    """
    @description : 解析测试参数并逐级执行通信测试
    """

    rates = (
        [float(arg) for arg in sys.argv[1:]]
        if len(sys.argv) > 1
        else RATES
    )

    if any(not 1 <= rate <= 10 for rate in rates):
        raise ValueError("Rate must be within 1-10 Hz")

    for rate in rates:

        print(
            f"\n===== LiDAR {rate:g} Hz TEST =====",
            flush=True
        )

        benchmark(rate)

        time.sleep(2)

    print(
        "\nAll requested benchmarks completed.",
        flush=True
    )


if __name__ == "__main__":
    main()
