"""
@description : ROS 2 Bridge 集成测试
             : 双向 Topic 通信、消息有效期与自动重连
"""

import json
import logging
import time
import uuid

from ros2_bridge import Ros2Bridge


# =====================================================
# 1. 测试参数
# =====================================================

TX_TOPIC = "/uno_q_lab/from_app"

RX_TOPIC = "/uno_q_lab/from_ros"

MESSAGE_TYPE = "std_msgs/msg/String"

PUBLISH_INTERVAL_S = 0.5

MESSAGE_MAX_AGE_S = 1.0

RUN_ID = uuid.uuid4().hex[:8]


# =====================================================
# 2. 集成测试
# =====================================================

def main():
    """
    @description : 执行持续双向通信测试
    """

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s"
    )

    ros2 = Ros2Bridge()

    ros2.advertise(
        TX_TOPIC,
        MESSAGE_TYPE
    )

    ros2.subscribe(
        RX_TOPIC,
        MESSAGE_TYPE
    )

    ros2.start()

    sequence = 0

    last_received = None

    last_generation = 0

    last_connected = False

    received_count = 0

    expired_count = 0

    had_valid_message = False

    try:

        while True:

            sequence += 1

            status = ros2.get_status()

            connected = status["connected"]

            generation = status["generation"]

            # -----------------------------------------
            # 2.1 检测连接状态变化
            # -----------------------------------------

            if connected != last_connected:

                print(
                    "[CONNECTION]",
                    "CONNECTED" if connected
                    else "DISCONNECTED",
                    flush=True
                )

                last_connected = connected

            if generation != last_generation:

                print(
                    "[GENERATION]",
                    last_generation,
                    "->",
                    generation,
                    flush=True
                )

                last_generation = generation

            # -----------------------------------------
            # 2.2 发布测试消息
            # -----------------------------------------

            accepted = ros2.publish(
                TX_TOPIC,
                MESSAGE_TYPE,
                {
                    "data": (
                        f"run={RUN_ID} "
                        f"sequence={sequence} "
                        f"generation={generation}"
                    )
                }
            )

            # -----------------------------------------
            # 2.3 读取订阅消息
            # -----------------------------------------

            snapshot = ros2.get_latest(
                RX_TOPIC,
                max_age_s=MESSAGE_MAX_AGE_S
            )

            if snapshot is not None:

                had_valid_message = True

                if snapshot["sequence"] != last_received:

                    last_received = snapshot["sequence"]

                    received_count += 1

                    print(
                        "[RX]",
                        snapshot["message"],
                        f"age={snapshot['age_ms']:.2f}ms",
                        flush=True
                    )

            elif had_valid_message:

                expired_count += 1

                had_valid_message = False

                print(
                    "[CACHE] Message unavailable or expired.",
                    flush=True
                )

            # -----------------------------------------
            # 2.4 输出通信状态
            # -----------------------------------------

            status = ros2.get_status()

            print(
                "[STATUS]",
                f"connected={status['connected']}",
                f"generation={status['generation']}",
                f"reconnects={status['reconnect_count']}",
                f"accepted={accepted}",
                f"tx={status['tx_count']}",
                f"rx={status['rx_count']}",
                f"pending={status['pending_count']}",
                flush=True
            )

            time.sleep(PUBLISH_INTERVAL_S)

    except KeyboardInterrupt:

        pass

    finally:

        stopped = ros2.stop()

        print("\n========== TEST SUMMARY ==========")

        print("Received samples:", received_count)

        print("Cache expired/cleared:", expired_count)

        print("Worker stopped:", stopped)

        print(
            json.dumps(
                ros2.get_status(),
                indent=4
            )
        )


# =====================================================
# 3. 程序入口
# =====================================================

if __name__ == "__main__":

    main()