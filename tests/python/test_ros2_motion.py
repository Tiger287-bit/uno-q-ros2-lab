import time
import unittest

from services.motion_control_service import (
    MotionControlService
)

from services.ros2_motion_service import (
    ROS2MotionService
)


class MCU:

    def __init__(self):

        self.enabled = False

        self.calls = []

        self.fail = False

    def is_ready(self):

        return True

    def enable_driver(self):

        self.enabled = True

        return {"success": True}

    def disable_driver(self):

        self.enabled = False

        return {"success": True}

    def keepalive(self):

        if not self.enabled:

            raise RuntimeError('disabled')

        self.calls.append('heartbeat')

    def set_chassis_velocity(self, v, w, heading):

        if not self.enabled or self.fail:

            raise RuntimeError('rpc failure')

        self.calls.append((v, w, heading))


class ROS:

    def __init__(self):

        self.cmd = None

        self.seq = 0

    def publish(self, v=0., w=0., generation=1):

        self.seq += 1

        self.cmd = dict(
            linear_mmps=v,
            angular_radps=w,
            sequence=self.seq,
            generation=generation,
            received_at=time.monotonic()
        )

    def get_cmd_vel(self):

        return self.cmd


class TestROS2Motion(unittest.TestCase):

    def setUp(self):

        self.mcu = MCU()

        self.ros = ROS()

        self.motion = MotionControlService(
            self.mcu
        )

        self.ex = ROS2MotionService(
            self.ros,
            self.motion
        )

    def arm(self):

        self.ros.publish()

        self.ex.arm()

    def send(self, v=0., w=0., generation=1):

        self.ros.publish(v, w, generation)

        self.ex._last_sent_at = 0.

        self.ex.tick()

    def ready(self):

        self.arm()

        self.send()

    def test_no_auto_arm(self):

        self.send(100.)

        self.assertFalse(self.mcu.enabled)

        self.assertEqual(self.mcu.calls, [])

    def test_requires_zero(self):

        self.ros.publish(100.)

        with self.assertRaises(RuntimeError):

            self.ex.arm()

        self.assertFalse(self.mcu.enabled)

    def test_webui_conflict(self):

        self.motion.acquire('webui', 'client')

        self.ros.publish()

        with self.assertRaises(RuntimeError):

            self.ex.arm()

        self.assertTrue(
            self.motion.owns('webui', 'client')
        )

    def test_first_nonzero_disarms(self):

        self.arm()

        self.send(100.)

        self.assertFalse(self.mcu.enabled)

    def test_apply_and_limit(self):

        self.ready()

        self.send(400., 3.)

        self.assertEqual(
            self.mcu.calls[-1],
            (200., 1.5, False)
        )

    def test_no_duplicate_heartbeat(self):

        self.ready()

        n = len(self.mcu.calls)

        self.ex.tick()

        self.assertEqual(
            len(self.mcu.calls),
            n
        )

    def test_timeout(self):

        self.ready()

        self.ros.cmd['received_at'] -= 1.

        self.ex.tick()

        self.assertFalse(self.mcu.enabled)

    def test_reconnect(self):

        self.ready()

        self.send(100., generation=2)

        self.assertFalse(self.mcu.enabled)

    def test_rpc_failure(self):

        self.ready()

        self.mcu.fail = True

        self.send(100.)

        self.assertFalse(self.mcu.enabled)

    def test_zero_stops_but_keeps_lease(self):

        self.ready()

        self.send(100.)

        self.send()

        self.assertEqual(
            self.mcu.calls[-1],
            (0., 0., False)
        )

        self.assertTrue(self.mcu.enabled)

    def test_manual_disable_never_rearms(self):

        self.ready()

        self.motion.disable_and_release()

        self.send(100.)

        self.assertFalse(self.mcu.enabled)

    def test_invalid_message(self):

        self.ready()

        self.ros.cmd = None

        self.ex.tick()

        self.assertFalse(self.mcu.enabled)

    def test_reverse_sequence(self):

        self.ready()

        self.ros.cmd['sequence'] -= 1

        self.ex.tick()

        self.assertFalse(self.mcu.enabled)


if __name__ == '__main__':

    unittest.main()
