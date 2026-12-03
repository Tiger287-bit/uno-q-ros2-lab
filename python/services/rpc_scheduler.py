"""
@description : MCU RPC非抢占式优先级调度器
             : 保证同一时刻只有一个RPC执行
"""

import time

from contextlib import contextmanager
from threading import Condition


# 数值越小，优先级越高。
RPC_PRIORITY_STOP = 0

RPC_PRIORITY_MOTION = 1

RPC_PRIORITY_TELEMETRY = 2

RPC_PRIORITY_LIDAR = 3


class PriorityRPCGate:

    def __init__(self):
        """
        @description : 初始化RPC优先级互斥门
        """

        self._condition = Condition()

        self._active = False

        self._waiting = []

        self._sequence = 0

    def acquire(
        self,
        blocking=True,
        priority=RPC_PRIORITY_TELEMETRY,
        timeout=None
    ):
        """
        @description : 按优先级申请RPC执行权
        @param blocking : 是否允许等待
        @param priority : RPC优先级
        @param timeout  : 最大等待时间，单位s
        @return         : true表示获得执行权
        """

        with self._condition:

            if not blocking:

                # 非阻塞请求不能插队。
                if self._active or self._waiting:
                    return False

                self._active = True

                return True

            self._sequence += 1

            # 相同优先级按请求进入顺序执行。
            ticket = (
                priority,
                self._sequence
            )

            self._waiting.append(ticket)

            deadline = (
                time.monotonic() + timeout
                if timeout is not None
                else None
            )

            try:

                while True:

                    if (
                        not self._active
                        and ticket == min(self._waiting)
                    ):

                        self._active = True

                        return True

                    remaining = (
                        deadline - time.monotonic()
                        if deadline is not None
                        else None
                    )

                    if (
                        remaining is not None
                        and remaining <= 0
                    ):

                        return False

                    self._condition.wait(remaining)

            finally:

                self._waiting.remove(ticket)

                self._condition.notify_all()

    def release(self):
        """
        @description : 释放当前RPC执行权
        """

        with self._condition:

            if not self._active:
                raise RuntimeError(
                    "RPC gate is not acquired"
                )

            self._active = False

            self._condition.notify_all()

    @contextmanager
    def hold(self, priority, timeout=None):
        """
        @description : 自动管理RPC执行权的申请与释放
        @param priority : RPC优先级
        @param timeout  : 最大排队时间，单位s
        """

        if not self.acquire(
            priority=priority,
            timeout=timeout
        ):

            raise TimeoutError(
                "RPC scheduling wait timed out"
            )

        try:

            yield

        finally:

            self.release()

    def get_status(self):
        """
        @description : 获取RPC调度器状态
        @return      : 执行状态及各优先级等待数量
        """

        with self._condition:

            return {
                "active": self._active,
                "waiting": len(self._waiting),
                "waiting_by_priority": {
                    str(priority): sum(
                        item[0] == priority
                        for item in self._waiting
                    )
                    for priority in range(4)
                }
            }
