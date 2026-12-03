"""
@description : RPC优先级调度器单元测试
"""

import time
import unittest

from threading import Thread

from services.rpc_scheduler import PriorityRPCGate


class TestPriorityRPCGate(unittest.TestCase):

    def test_nonblocking(self):
        """
        @description : 验证低优先级请求不会阻塞等待
        """

        gate = PriorityRPCGate()

        self.assertTrue(
            gate.acquire(blocking=False)
        )

        self.assertFalse(
            gate.acquire(blocking=False)
        )

        gate.release()

        self.assertFalse(
            gate.get_status()["active"]
        )

    def test_timeout(self):
        """
        @description : 验证排队超时后清理等待请求
        """

        gate = PriorityRPCGate()

        gate.acquire()

        try:

            self.assertFalse(
                gate.acquire(timeout=0.01)
            )

            self.assertEqual(
                gate.get_status()["waiting"], 0
            )

        finally:

            gate.release()

    def test_priority_order(self):
        """
        @description : 验证停止与运动优先于普通遥测
        """

        gate = PriorityRPCGate()

        order = []

        gate.acquire()

        workers = []

        def request(priority):
            """
            @description : 申请执行权并记录执行顺序
            @param priority : 请求优先级
            """

            with gate.hold(
                priority,
                timeout=2.0
            ):

                order.append(priority)

        try:

            for priority in (2, 1, 0):

                thread = Thread(
                    target=request,
                    args=(priority,),
                    daemon=True
                )

                workers.append(thread)

                thread.start()

            deadline = time.monotonic() + 1.0

            while (
                gate.get_status()["waiting"] != 3
                and time.monotonic() < deadline
            ):

                time.sleep(0.001)

            self.assertEqual(
                gate.get_status()["waiting"], 3
            )

            self.assertFalse(
                gate.acquire(blocking=False)
            )

        finally:

            gate.release()

            for worker in workers:
                worker.join(timeout=3.0)

        self.assertEqual(
            order,
            [0, 1, 2]
        )

    def test_exception_release(self):
        """
        @description : 验证RPC异常后自动释放执行权
        """

        gate = PriorityRPCGate()

        with self.assertRaises(ValueError):

            with gate.hold(1):

                raise ValueError("test")

        self.assertFalse(
            gate.get_status()["active"]
        )


if __name__ == "__main__":

    unittest.main()
