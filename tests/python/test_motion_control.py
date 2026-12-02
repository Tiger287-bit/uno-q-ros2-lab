import unittest

from services.motion_control_service import MotionControlService


class FakeMCU:

    def __init__(self):

        self.ready = True
        self.enabled = False
        self.fail_disable = False

    def is_ready(self):

        return self.ready

    def enable_driver(self):

        self.enabled = True

        return {"success": True}

    def disable_driver(self):

        if self.fail_disable:
            raise RuntimeError("Simulated disable failure")

        self.enabled = False

        return {"success": True}

    def keepalive(self):

        if not self.enabled:
            raise RuntimeError("Driver disabled")

        return {"success": True}


class TestMotionControl(unittest.TestCase):

    def setUp(self):

        self.mcu = FakeMCU()

        self.service = MotionControlService(self.mcu)

    def test_initial_state(self):

        self.assertEqual(
            self.service.get_status()["mode"],
            "disabled"
        )

        self.assertFalse(self.mcu.enabled)

    def test_webui_acquire(self):

        self.service.acquire("webui", "client1")

        self.assertTrue(self.mcu.enabled)

        self.assertEqual(
            self.service.get_status()["mode"],
            "webui"
        )

    def test_source_conflict(self):

        self.service.acquire("webui", "client1")

        with self.assertRaises(RuntimeError):

            self.service.acquire("ros2", "ros2")

    def test_webui_client_conflict(self):

        self.service.acquire("webui", "client1")

        with self.assertRaises(RuntimeError):

            self.service.acquire("webui", "client2")

    def test_heartbeat(self):

        self.service.acquire("webui", "client1")

        self.service.heartbeat_webui("client1")

        self.assertTrue(self.mcu.enabled)

    def test_invalid_heartbeat_owner(self):

        self.service.acquire("webui", "client1")

        with self.assertRaises(RuntimeError):

            self.service.heartbeat_webui("client2")

    def test_release(self):

        self.service.acquire("webui", "client1")

        self.service.disable_and_release()

        self.assertFalse(self.mcu.enabled)

        self.assertEqual(
            self.service.get_status()["mode"],
            "disabled"
        )

    def test_controller_timeout(self):

        self.service.acquire("webui", "client1")

        self.service._last_seen -= 2.0

        self.service.check_timeout()

        self.assertFalse(self.mcu.enabled)

    def test_mcu_disconnect(self):

        self.service.acquire("webui", "client1")

        self.mcu.ready = False

        self.service.check_timeout()

        self.assertFalse(self.mcu.enabled)

    def test_ros2_timeout(self):

        self.service.acquire("ros2", "ros2")

        self.service._last_seen -= 0.4

        self.service.check_timeout()

        self.assertFalse(self.mcu.enabled)

    def test_disable_failure(self):

        self.service.acquire("webui", "client1")

        self.mcu.fail_disable = True

        with self.assertRaises(RuntimeError):

            self.service.disable_and_release()

        self.assertEqual(
            self.service.get_status()["mode"],
            "fault"
        )

        with self.assertRaises(RuntimeError):

            self.service.acquire("ros2", "ros2")

    def test_fault_recovery(self):

        self.service.acquire("webui", "client1")

        self.mcu.fail_disable = True

        with self.assertRaises(RuntimeError):

            self.service.disable_and_release()

        self.mcu.fail_disable = False

        self.service.disable_and_release()

        self.assertEqual(
            self.service.get_status()["mode"],
            "disabled"
        )


if __name__ == "__main__":

    unittest.main()
