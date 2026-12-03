"""
@description : Motor PID Lab MCU 通信服务
             : 支持 RPC V6、轮速 PI 及差速底盘控制
"""

import logging
import math
import time

from threading import Lock

from services.rpc_scheduler import (
    PriorityRPCGate,
    RPC_PRIORITY_STOP,
    RPC_PRIORITY_MOTION,
    RPC_PRIORITY_TELEMETRY,
    RPC_PRIORITY_LIDAR
)

from services.wheel_odom_snapshot import (
    WHEEL_ODOM_SNAPSHOT_FIELDS,
    parse_wheel_odom_snapshot
)

from services.heading_snapshot import (
    HEADING_SNAPSHOT_FIELDS,
    parse_heading_snapshot
)

from services.imu_snapshot import (
    IMU_SNAPSHOT_FIELDS,
    parse_imu_snapshot
)


# =====================================================
# 1. RPC 协议配置
# =====================================================

MCU_RPC_VERSION = 11

RPC_TIMEOUT = 1.0

RPC_PROTOCOL_VERSION = "motor_pid_lab_protocol_version"

RPC_ENCODER_SNAPSHOT = "motor_pid_lab_get_encoder_snapshot"

# 独立统一遥测协议，不改变MCU RPC V11版本。
RPC_UNIFIED_TELEMETRY = "uno_q_get_telemetry_v1"

RPC_MOTOR_ENABLE = "motor_pid_lab_motor_enable"

RPC_MOTOR_DISABLE = "motor_pid_lab_motor_disable"

RPC_MOTOR_SET_PWM = "motor_pid_lab_motor_set_pwm"

RPC_MOTOR_STOP = "motor_pid_lab_motor_stop"

RPC_MOTOR_STOP_ALL = "motor_pid_lab_motor_stop_all"

RPC_SPEED_SET_TARGET = "motor_pid_lab_set_speed_target"

RPC_SPEED_SET_TARGET_MMPS = (
    "motor_pid_lab_set_speed_target_mmps"
)

RPC_SPEED_SET_TARGETS_MMPS = (
    "motor_pid_lab_set_speed_targets_mmps"
)

RPC_SPEED_SET_PID = "motor_pid_lab_set_speed_pid"

RPC_SPEED_SNAPSHOT = (
    "motor_pid_lab_get_speed_snapshot_v4"
)

RPC_DEADZONE_GET = (
    "motor_pid_lab_get_deadzone_feedforward"
)

RPC_DEADZONE_SET = (
    "motor_pid_lab_set_deadzone_feedforward"
)

RPC_KEEPALIVE = "motor_pid_lab_keepalive"

RPC_CHASSIS_SET_VELOCITY = (
    "motor_pid_lab_chassis_set_velocity"
)

RPC_CHASSIS_STOP = (
    "motor_pid_lab_chassis_stop"
)

RPC_CHASSIS_GET_STATE = (
    "motor_pid_lab_chassis_get_state"
)

RPC_CHASSIS_SET_HEADING_PID = (
    "motor_pid_lab_chassis_set_heading_pid"
)


# =====================================================
# 2. 电机及底盘参数
# =====================================================

MOTOR_INDEX = {
    "M1": 0,
    "M2": 1
}

MOTOR_PWM_MAX = 255

MOTOR_DEADZONE_MAX_PWM = 200

WHEEL_DIAMETER_MM = 65.0

WHEEL_BASE_MM = 153.5

RPM_TO_MMPS = math.pi * WHEEL_DIAMETER_MM / 60.0

MAX_TARGET_RPM = 120.0

MAX_TARGET_MMPS = MAX_TARGET_RPM * RPM_TO_MMPS

MAX_CHASSIS_LINEAR_MMPS = 1000.0

MAX_CHASSIS_ANGULAR_RADPS = 10.0

CHASSIS_COMMAND_TIMEOUT_MS = 600

MAX_KP = 50.0

MAX_KI = 100.0

MAX_KD = 10.0

CONTROL_MODES = {
    0: "stop",
    1: "pwm",
    2: "pid"
}

MOTION_CONTROL_MODES = {
    0: "none",
    1: "individual",
    2: "chassis"
}

CHASSIS_STATE_FIELDS = (
    "requested_linear_mmps",
    "requested_angular_radps",
    "target_linear_mmps",
    "target_angular_radps",
    "target_right_mmps",
    "target_left_mmps",
    "ramped_right_mmps",
    "ramped_left_mmps",
    "actual_right_mmps",
    "actual_left_mmps",
    "actual_linear_mmps",
    "actual_angular_radps"
)

logger = logging.getLogger(__name__)


# =====================================================
# 3. MCU 通信服务
# =====================================================

class MCUService:

    """
    @description : 管理 Linux 与 STM32U585 的 RPC 通信
    """

    def __init__(self, rpc_call=None):
        """
        @description : 初始化 MCU 通信服务
        @param rpc_call : 可选 RPC 调用函数
        """

        if rpc_call is None:
            from arduino.app_utils import Bridge
            rpc_call = Bridge.call

        if not callable(rpc_call):
            raise TypeError("RPC call must be callable.")

        self._rpc_call = rpc_call

        self._rpc_lock = PriorityRPCGate()

        self._status_lock = Lock()

        self._status = self._create_status(
            "disconnected",
            "MCU has not been checked yet."
        )


    # =================================================
    # 4. 状态管理
    # =================================================

    def _create_status(
        self,
        status,
        message,
        *,
        rpc_version=None,
        latency_ms=None,
        reachable=False,
        motion_ready=False
    ):
        """
        @description : 创建统一 MCU 状态
        @return : MCU 状态字典
        """

        return {
            "status": status,
            "device": "Arduino UNO Q",
            "mcu": "STM32U585",
            "transport": "arduino_bridge",
            "reachable": reachable,
            "rpc_version": rpc_version,
            "expected_rpc_version": MCU_RPC_VERSION,
            "latency_ms": latency_ms,
            "motion_ready": motion_ready,
            "message": message
        }


    def _save_status(self, status):
        """
        @description : 更新 MCU 状态缓存
        @param status : MCU 状态
        @return : 更新后的状态
        """

        with self._status_lock:
            self._status = dict(status)

            return dict(self._status)


    def get_status(self):
        """
        @description : 获取当前 MCU 状态
        @return : MCU 状态字典
        """

        with self._status_lock:
            return dict(self._status)


    def is_ready(self):
        """
        @description : 检查 MCU 是否就绪
        @return : true 表示 MCU 已经就绪
        """

        status = self.get_status()

        return (
            status["status"] == "connected"
            and status["reachable"] is True
            and status["rpc_version"] == MCU_RPC_VERSION
            and status["motion_ready"] is True
        )


    def _mark_rpc_error(
        self,
        message,
        reachable=False
    ):
        """
        @description : 保存 RPC 异常状态
        @param message : 异常信息
        @param reachable : MCU 是否仍可访问
        """

        previous = self.get_status()

        self._save_status(
            self._create_status(
                "error" if reachable else "disconnected",
                message,
                rpc_version=previous.get("rpc_version"),
                reachable=reachable,
                motion_ready=False
            )
        )


    # =================================================
    # 5. RPC 调用
    # =================================================

    def _get_rpc_priority(self, method):
        """
        @description : 根据RPC方法确定执行优先级
        @param method : RPC方法名称
        @return       : 对应优先级
        """

        if method in (
            RPC_MOTOR_DISABLE,
            RPC_MOTOR_STOP,
            RPC_MOTOR_STOP_ALL,
            RPC_CHASSIS_STOP
        ):

            return RPC_PRIORITY_STOP

        if method in (
            RPC_MOTOR_ENABLE,
            RPC_MOTOR_SET_PWM,
            RPC_SPEED_SET_TARGET,
            RPC_SPEED_SET_TARGET_MMPS,
            RPC_SPEED_SET_TARGETS_MMPS,
            RPC_CHASSIS_SET_VELOCITY,
            RPC_KEEPALIVE
        ):

            return RPC_PRIORITY_MOTION

        return RPC_PRIORITY_TELEMETRY


    def get_rpc_scheduler_status(self):
        """
        @description : 获取RPC优先级调度器状态
        @return      : 当前执行及等待状态
        """

        return self._rpc_lock.get_status()


    def _call(self, method, *args):
        """
        @description : 执行 Arduino Bridge RPC
        @param method : RPC 方法名称
        @param args : RPC 参数
        @return : RPC 返回值及耗时
        """

        priority = self._get_rpc_priority(method)

        # 限制排队时间，避免运动请求长期积压。
        wait_timeout = (
            0.15
            if priority <= RPC_PRIORITY_MOTION
            else 0.5
        )

        with self._rpc_lock.hold(
            priority=priority,
            timeout=wait_timeout
        ):

            started_at = time.perf_counter()

            result = self._rpc_call(
                method,
                *args,
                timeout=RPC_TIMEOUT
            )

            latency_ms = round(
                (time.perf_counter() - started_at) * 1000,
                3
            )

        return result, latency_ms


    def try_read_lidar_frame(self, timeout=0.25):
        """
        @description : 尝试读取最新雷达二进制扫描帧
        @param timeout : RPC响应超时，单位s
        @return      : 二进制帧及RPC耗时，忙时返回 None
        """

        if not self.is_ready():
            return None

        # 不等待其他 RPC 释放锁。
        if not self._rpc_lock.acquire(
            blocking=False,
            priority=RPC_PRIORITY_LIDAR
        ):
            return None

        try:

            started = time.monotonic()

            packet = self._rpc_call(
                "uno_q_lidar_get_frame",
                timeout=timeout
            )

            latency_ms = (
                time.monotonic() - started
            ) * 1000.0

            return packet, latency_ms

        except Exception as error:

            self._mark_rpc_error(
                f"LiDAR RPC failed: {error}",
                reachable=False
            )

            raise

        finally:

            self._rpc_lock.release()


    def _parse_unified_telemetry(self, result):
        """
        @description : 解析统一底盘遥测快照
        @param result : MCU返回的版本1统一快照
        @return       : 编码器、轮速及底盘状态字典
        """

        if not isinstance(result, str):
            raise TypeError(
                "Invalid unified telemetry type."
            )

        if not result or len(result) > 1024:
            raise ValueError(
                "Invalid unified telemetry length."
            )

        parts = result.split("|")

        if len(parts) != 4 or parts[0] != "1":
            raise ValueError(
                "Invalid unified telemetry format."
            )

        # 复用原有解析器及参数检查逻辑。
        counts = self._parse_encoder_snapshot(
            parts[1]
        )

        speed = self._parse_speed_snapshot(
            parts[2]
        )

        chassis = self._parse_chassis_snapshot(
            parts[3]
        )

        return {
            "counts": counts,
            "speed": speed,
            "chassis": chassis
        }


    def get_unified_telemetry(self):
        """
        @description : 通过一次RPC获取全部底盘遥测
        @return      : 三类遥测快照及统一RPC耗时
        """

        snapshot = self._read_snapshot(
            RPC_UNIFIED_TELEMETRY,
            self._parse_unified_telemetry
        )

        latency_ms = snapshot["latency_ms"]

        # 保持原有业务层所需的快照字段。
        # 三类数据共享此次RPC的往返延迟。
        for key in ("counts", "speed", "chassis"):

            snapshot[key]["latency_ms"] = latency_ms

        return snapshot


    def _require_ready(self):
        """
        @description : 检查 MCU 就绪状态
        """

        if not self.is_ready():
            raise RuntimeError("MCU is not ready.")


    def _call_motor(
        self,
        method,
        *args,
        require_ready=True
    ):
        """
        @description : 执行运动控制 RPC
        @return : 指令执行结果
        """

        if require_ready:
            self._require_ready()

        try:

            result, latency_ms = self._call(
                method,
                *args
            )

        except Exception as error:

            self._mark_rpc_error(
                f"RPC failed: {method}: {error}",
                reachable=not isinstance(error, TimeoutError)
            )

            raise

        if type(result) is not int or result != 1:

            raise RuntimeError(
                f"MCU rejected command: {method}"
            )

        return {
            "success": True,
            "latency_ms": latency_ms
        }


    def _read_snapshot(self, method, parser):
        """
        @description : 读取并解析指定 MCU 快照
        @param method : RPC 方法名称
        @param parser : 快照解析函数
        @return : 快照字典及 RPC 延迟
        """

        self._require_ready()

        try:

            result, latency_ms = self._call(method)

            snapshot = parser(result)

            snapshot["latency_ms"] = latency_ms

            return snapshot

        except Exception as error:

            self._mark_rpc_error(
                f"Snapshot failed: {method}: {error}",
                reachable=not isinstance(error, TimeoutError)
            )

            raise


    # =================================================
    # 6. 参数验证
    # =================================================

    @staticmethod
    def _get_motor_index(motor_id):
        """
        @description : 获取 MCU 电机索引
        @param motor_id : M1 或 M2
        @return : 电机索引
        """

        if (
            not isinstance(motor_id, str)
            or motor_id not in MOTOR_INDEX
        ):
            raise ValueError("Invalid motor ID.")

        return MOTOR_INDEX[motor_id]


    @staticmethod
    def _validate_number(
        value,
        minimum,
        maximum,
        name
    ):
        """
        @description : 验证数值类型及范围
        @return : 验证后的浮点数
        """

        if type(value) not in (int, float):
            raise TypeError(f"{name} must be numeric.")

        value = float(value)

        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite.")

        if not minimum <= value <= maximum:

            raise ValueError(
                f"{name} must be between "
                f"{minimum} and {maximum}."
            )

        return value


    @staticmethod
    def _validate_deadzone_pwm(value, name):
        """
        @description : 验证死区前馈 PWM
        @param value : 前馈 PWM
        @param name : 参数名称
        @return : 验证后的 PWM
        """

        if type(value) is not int:
            raise TypeError(f"{name} must be an integer.")

        if not 0 <= value <= MOTOR_DEADZONE_MAX_PWM:

            raise ValueError(
                f"{name} must be between "
                f"0 and {MOTOR_DEADZONE_MAX_PWM}."
            )

        return value


    # =================================================
    # 7. 编码器快照解析
    # =================================================

    def _parse_encoder_snapshot(self, result):
        """
        @description : 解析编码器与驱动器状态
        @param result : MCU 返回的 CSV 数据
        @return : 编码器状态字典
        """

        if not isinstance(result, str):
            raise TypeError("Invalid encoder snapshot.")

        parts = result.split(",")

        if len(parts) != 6:
            raise ValueError("Invalid encoder snapshot length.")

        (
            m1_count,
            m2_count,
            driver_enabled,
            driver_fault,
            m1_pwm,
            m2_pwm
        ) = [int(value.strip()) for value in parts]

        if driver_enabled not in (0, 1):
            raise ValueError("Invalid driver enabled state.")

        if driver_fault not in (0, 1):
            raise ValueError("Invalid driver fault state.")

        if any(
            abs(pwm) > MOTOR_PWM_MAX
            for pwm in (m1_pwm, m2_pwm)
        ):
            raise ValueError("Invalid motor PWM.")

        return {
            "m1_count": m1_count,
            "m2_count": m2_count,
            "driver_enabled": bool(driver_enabled),
            "driver_fault": bool(driver_fault),
            "m1_pwm": m1_pwm,
            "m2_pwm": m2_pwm
        }


    # =================================================
    # 8. 速度快照解析
    # =================================================

    def _parse_speed_snapshot(self, result):
        """
        @description : 解析双轮 PID 原生速度状态
        @param result : 23 字段 CSV 数据
        @return : 双轮 PID 状态字典
        """

        if not isinstance(result, str):
            raise TypeError("Invalid PID snapshot.")

        parts = result.split(",")

        if len(parts) != 23:
            raise ValueError("Invalid speed snapshot length.")

        sample_interval_ms = float(parts[0])

        if (
            not math.isfinite(sample_interval_ms)
            or sample_interval_ms < 0
        ):
            raise ValueError("Invalid PID sample interval.")

        motors = {}

        for motor_id, offset in (
            ("M1", 1),
            ("M2", 12)
        ):

            mode = int(parts[offset])

            target_mmps = float(parts[offset + 1])
            actual_mmps = float(parts[offset + 2])
            error_mmps = float(parts[offset + 3])

            target_rpm = float(parts[offset + 4])
            actual_rpm = float(parts[offset + 5])
            error_rpm = float(parts[offset + 6])

            pwm = int(parts[offset + 7])

            kp = float(parts[offset + 8])
            ki = float(parts[offset + 9])
            kd = float(parts[offset + 10])

            if mode not in CONTROL_MODES:
                raise ValueError("Invalid control mode.")

            if abs(pwm) > MOTOR_PWM_MAX:
                raise ValueError("Invalid PID PWM.")

            if not all(
                math.isfinite(value)
                for value in (
                    target_mmps,
                    actual_mmps,
                    error_mmps,
                    target_rpm,
                    actual_rpm,
                    error_rpm,
                    kp,
                    ki,
                    kd
                )
            ):
                raise ValueError("Invalid PID numeric value.")

            self._validate_number(
                target_mmps,
                -MAX_TARGET_MMPS - 0.001,
                MAX_TARGET_MMPS + 0.001,
                "target_mmps"
            )

            self._validate_number(
                target_rpm,
                -MAX_TARGET_RPM - 0.001,
                MAX_TARGET_RPM + 0.001,
                "target_rpm"
            )

            self._validate_number(kp, 0, MAX_KP, "kp")
            self._validate_number(ki, 0, MAX_KI, "ki")
            self._validate_number(kd, 0, MAX_KD, "kd")

            motors[motor_id] = {
                "mode": CONTROL_MODES[mode],

                "target_mmps": target_mmps,
                "actual_mmps": actual_mmps,
                "error_mmps": error_mmps,

                "target_rpm": target_rpm,
                "actual_rpm": actual_rpm,
                "error_rpm": error_rpm,

                "pwm": pwm,

                "kp": kp,
                "ki": ki,
                "kd": kd
            }

        return {
            "sample_interval_ms": sample_interval_ms,
            "motors": motors
        }


    # =================================================
    # 9. 死区前馈快照解析
    # =================================================

    def _parse_deadzone_snapshot(self, result):
        """
        @description : 解析双轮死区前馈参数
        @param result : M1、M2 前馈 PWM 字符串
        @return : 双轮前馈参数
        """

        if not isinstance(result, str):
            raise TypeError("Invalid dead-zone snapshot.")

        parts = result.split(",")

        if len(parts) != 2:
            raise ValueError("Invalid dead-zone snapshot length.")

        return {
            "m1_pwm": self._validate_deadzone_pwm(
                int(parts[0].strip()),
                "m1_pwm"
            ),
            "m2_pwm": self._validate_deadzone_pwm(
                int(parts[1].strip()),
                "m2_pwm"
            )
        }


    # =================================================
    # 10. 底盘状态解析
    # =================================================

    def _parse_chassis_snapshot(self, result):
        """
        @description : 解析 MCU 差速底盘状态
        @param result : 58 字段 CSV 数据
        @return : 底盘状态字典
        """

        if not isinstance(result, str):
            raise TypeError("Invalid chassis snapshot.")

        parts = result.split(",")

        if len(parts) != (
            16
            + IMU_SNAPSHOT_FIELDS
            + HEADING_SNAPSHOT_FIELDS
            + WHEEL_ODOM_SNAPSHOT_FIELDS
        ):
            raise ValueError("Invalid chassis snapshot length.")

        mode = int(parts[0])

        active = int(parts[1])

        limited = int(parts[2])

        waiting_for_stop = int(parts[3])

        if mode not in MOTION_CONTROL_MODES:
            raise ValueError("Invalid motion control mode.")

        if any(
            value not in (0, 1)
            for value in (
                active,
                limited,
                waiting_for_stop
            )
        ):
            raise ValueError("Invalid chassis status flags.")

        values = [
            float(value.strip())
            for value in parts[4:16]
        ]

        if not all(
            math.isfinite(value)
            for value in values
        ):
            raise ValueError("Invalid chassis numeric value.")

        snapshot = {
            "control_mode": MOTION_CONTROL_MODES[mode],
            "active": bool(active),
            "limited": bool(limited),
            "waiting_for_stop": bool(waiting_for_stop)
        }

        snapshot.update(
            dict(zip(CHASSIS_STATE_FIELDS, values))
        )

        # 检查最终目标与斜坡目标轮速
        for key in (
            "target_right_mmps",
            "target_left_mmps",
            "ramped_right_mmps",
            "ramped_left_mmps"
        ):

            self._validate_number(
                snapshot[key],
                -MAX_TARGET_MMPS - 0.001,
                MAX_TARGET_MMPS + 0.001,
                key
            )

        # IMU 异常与底盘运动状态分离
        try:

            snapshot["imu"] = parse_imu_snapshot(
                parts[16:16 + IMU_SNAPSHOT_FIELDS]
            )

        except (ValueError, TypeError) as error:

            snapshot["imu"] = {
                "status": "error",
                "initialized": False,
                "valid": False,
                "message": str(error)
            }

        heading_start = 16 + IMU_SNAPSHOT_FIELDS

        odom_start = (
            heading_start + HEADING_SNAPSHOT_FIELDS
        )

        snapshot["heading"] = parse_heading_snapshot(
            parts[heading_start:odom_start]
        )

        # 里程计异常不影响原有底盘运动状态
        try:

            snapshot["odom"] = parse_wheel_odom_snapshot(
                parts[odom_start:]
            )

        except (ValueError, TypeError) as error:

            snapshot["odom"] = {
                "valid": False,
                "message": str(error)
            }

        return snapshot


    # =================================================
    # 11. MCU 通信检测
    # =================================================

    def probe(self):
        """
        @description : 检测 MCU 协议及底盘接口
        @return : MCU 当前状态
        """

        version = None

        try:

            version, version_latency = self._call(
                RPC_PROTOCOL_VERSION
            )

            if type(version) is not int:
                raise ValueError("Invalid RPC version.")

            if version != MCU_RPC_VERSION:

                return self._save_status(
                    self._create_status(
                        "error",
                        "MCU RPC protocol version mismatch.",
                        rpc_version=version,
                        latency_ms=version_latency,
                        reachable=True
                    )
                )

            total_latency = version_latency

            interfaces = (
                (
                    RPC_ENCODER_SNAPSHOT,
                    self._parse_encoder_snapshot
                ),
                (
                    RPC_SPEED_SNAPSHOT,
                    self._parse_speed_snapshot
                ),
                (
                    RPC_DEADZONE_GET,
                    self._parse_deadzone_snapshot
                ),
                (
                    RPC_CHASSIS_GET_STATE,
                    self._parse_chassis_snapshot
                )
            )

            for method, parser in interfaces:

                result, latency = self._call(method)

                parser(result)

                total_latency += latency

            return self._save_status(
                self._create_status(
                    "connected",
                    f"MCU RPC V{MCU_RPC_VERSION} chassis and telemetry ready.",
                    rpc_version=version,
                    latency_ms=round(total_latency, 3),
                    reachable=True,
                    motion_ready=True
                )
            )

        except TimeoutError:

            return self._save_status(
                self._create_status(
                    "disconnected",
                    "MCU RPC response timed out.",
                    rpc_version=version
                )
            )

        except Exception as error:

            logger.warning(
                "MCU probe failed: %s",
                error
            )

            return self._save_status(
                self._create_status(
                    "error",
                    str(error),
                    rpc_version=version,
                    reachable=type(version) is int
                )
            )


    # =================================================
    # 12. 实时数据读取
    # =================================================

    def get_encoder_counts(self):
        """
        @description : 获取双轮编码器状态
        @return : 编码器快照
        """

        return self._read_snapshot(
            RPC_ENCODER_SNAPSHOT,
            self._parse_encoder_snapshot
        )


    def get_speed_snapshot(self):
        """
        @description : 获取双轮速度 PID 状态
        @return : PID 快照
        """

        return self._read_snapshot(
            RPC_SPEED_SNAPSHOT,
            self._parse_speed_snapshot
        )


    def get_chassis_state(self):
        """
        @description : 获取底盘实时运动状态
        @return : 底盘状态快照
        """

        return self._read_snapshot(
            RPC_CHASSIS_GET_STATE,
            self._parse_chassis_snapshot
        )


    # =================================================
    # 13. 驱动器控制
    # =================================================

    def enable_driver(self):
        """
        @description : 使能电机驱动器
        @return : 执行结果
        """

        return self._call_motor(RPC_MOTOR_ENABLE)


    def disable_driver(self):
        """
        @description : 停止电机并关闭驱动器
        @return : 执行结果
        """

        return self._call_motor(
            RPC_MOTOR_DISABLE,
            require_ready=False
        )


    def keepalive(self):
        """
        @description : 更新 MCU 控制心跳
        @return : 执行结果
        """

        return self._call_motor(RPC_KEEPALIVE)


    # =================================================
    # 14. 开环 PWM 控制
    # =================================================

    def set_motor_pwm(self, motor_id, pwm):
        """
        @description : 设置指定电机开环 PWM
        @param motor_id : M1 或 M2
        @param pwm : 有符号 PWM
        @return : 执行结果
        """

        motor = self._get_motor_index(motor_id)

        if type(pwm) is not int:
            raise TypeError("PWM must be an integer.")

        if not -MOTOR_PWM_MAX <= pwm <= MOTOR_PWM_MAX:
            raise ValueError("PWM out of range.")

        return self._call_motor(
            RPC_MOTOR_SET_PWM,
            motor,
            pwm
        )


    # =================================================
    # 15. 速度闭环控制
    # =================================================

    def set_speed_target_mmps(
        self,
        motor_id,
        target_mmps
    ):
        """
        @description : 设置指定电机目标线速度
        @param motor_id : M1 或 M2
        @param target_mmps : 目标速度，单位 mm/s
        @return : 执行结果
        """

        motor = self._get_motor_index(motor_id)

        target_mmps = self._validate_number(
            target_mmps,
            -MAX_TARGET_MMPS,
            MAX_TARGET_MMPS,
            "target_mmps"
        )

        return self._call_motor(
            RPC_SPEED_SET_TARGET_MMPS,
            motor,
            target_mmps
        )



    def set_speed_targets_mmps(
        self,
        m1_target_mmps,
        m2_target_mmps
    ):
        """
        @description : 同步设置双轮目标线速度
        @param m1_target_mmps : M1 右轮目标速度
        @param m2_target_mmps : M2 左轮目标速度
        @return : 双轮控制结果
        """

        m1 = self._validate_number(
            m1_target_mmps,
            -MAX_TARGET_MMPS,
            MAX_TARGET_MMPS,
            "m1_target_mmps"
        )

        m2 = self._validate_number(
            m2_target_mmps,
            -MAX_TARGET_MMPS,
            MAX_TARGET_MMPS,
            "m2_target_mmps"
        )

        if abs(m1) < 0.001 or abs(m2) < 0.001:

            raise ValueError(
                "Both wheel targets must be non-zero."
            )

        if m1 * m2 < 0:

            raise ValueError(
                "Both wheels must use the same direction."
            )

        result = self._call_motor(
            RPC_SPEED_SET_TARGETS_MMPS,
            m1,
            m2
        )

        return {
            **result,
            "m1_target_mmps": m1,
            "m2_target_mmps": m2
        }


    def set_speed_target(
        self,
        motor_id,
        target_rpm
    ):
        """
        @description : 设置目标转速，兼容 RPM 接口
        @param motor_id : M1 或 M2
        @param target_rpm : 目标转速
        @return : 执行结果
        """

        motor = self._get_motor_index(motor_id)

        target_rpm = self._validate_number(
            target_rpm,
            -MAX_TARGET_RPM,
            MAX_TARGET_RPM,
            "target_rpm"
        )

        return self._call_motor(
            RPC_SPEED_SET_TARGET,
            motor,
            target_rpm
        )


    def set_speed_pid(
        self,
        motor_id,
        kp,
        ki,
        kd
    ):
        """
        @description : 更新指定电机 PID 参数
        @param motor_id : M1 或 M2
        @param kp : 比例系数
        @param ki : 积分系数
        @param kd : 微分系数
        @return : 执行结果
        """

        motor = self._get_motor_index(motor_id)

        kp = self._validate_number(kp, 0, MAX_KP, "kp")

        ki = self._validate_number(ki, 0, MAX_KI, "ki")

        kd = self._validate_number(kd, 0, MAX_KD, "kd")

        return self._call_motor(
            RPC_SPEED_SET_PID,
            motor,
            kp,
            ki,
            kd
        )


    # =================================================
    # 16. 死区前馈参数
    # =================================================

    def get_deadzone_feedforward(self):
        """
        @description : 获取 MCU 当前双轮死区前馈参数
        @return : 双轮前馈参数及 RPC 延迟
        """

        return self._read_snapshot(
            RPC_DEADZONE_GET,
            self._parse_deadzone_snapshot
        )


    def set_deadzone_feedforward(
        self,
        m1_pwm,
        m2_pwm
    ):
        """
        @description : 设置双轮死区前馈并读取确认
        @param m1_pwm : M1 右轮前馈 PWM
        @param m2_pwm : M2 左轮前馈 PWM
        @return : MCU 实际前馈参数
        """

        m1_pwm = self._validate_deadzone_pwm(
            m1_pwm,
            "m1_pwm"
        )

        m2_pwm = self._validate_deadzone_pwm(
            m2_pwm,
            "m2_pwm"
        )

        result = self._call_motor(
            RPC_DEADZONE_SET,
            m1_pwm,
            m2_pwm
        )

        snapshot = self.get_deadzone_feedforward()

        if (
            snapshot["m1_pwm"] != m1_pwm
            or snapshot["m2_pwm"] != m2_pwm
        ):
            raise RuntimeError("Feedforward readback mismatch.")

        return {
            **snapshot,
            "success": True,
            "latency_ms": round(
                result["latency_ms"]
                + snapshot["latency_ms"],
                3
            )
        }


    # =================================================
    # 17. 差速底盘控制
    # =================================================

    def set_chassis_velocity(
        self,
        linear_mmps,
        angular_radps,
        heading_hold=False
    ):
        """
        @description : 设置差速底盘目标运动速度
        @param linear_mmps : 线速度，单位 mm/s
        @param angular_radps : 角速度，单位 rad/s
        @return : 执行结果
        """

        linear_mmps = self._validate_number(
            linear_mmps,
            -MAX_CHASSIS_LINEAR_MMPS,
            MAX_CHASSIS_LINEAR_MMPS,
            "linear_mmps"
        )

        angular_radps = self._validate_number(
            angular_radps,
            -MAX_CHASSIS_ANGULAR_RADPS,
            MAX_CHASSIS_ANGULAR_RADPS,
            "angular_radps"
        )

        if type(heading_hold) is not bool:
            raise TypeError("heading_hold must be boolean.")

        if linear_mmps == 0 and angular_radps == 0:

            return self.stop_chassis()

        result = self._call_motor(
            RPC_CHASSIS_SET_VELOCITY,
            linear_mmps,
            angular_radps,
            int(heading_hold)
        )

        return {
            **result,
            "linear_mmps": linear_mmps,
            "angular_radps": angular_radps,
            "heading_hold": heading_hold
        }



    def set_heading_pid(self, kp, ki, kd):
        """
        @description : 设置航向外环 PID 参数
        @return : MCU 指令执行结果
        """

        kp = self._validate_number(kp, 0.0, 5.0, "kp")
        ki = self._validate_number(ki, 0.0, 2.0, "ki")
        kd = self._validate_number(kd, 0.0, 1.0, "kd")

        result = self._call_motor(
            RPC_CHASSIS_SET_HEADING_PID,
            kp,
            ki,
            kd
        )

        return {
            **result,
            "kp": kp,
            "ki": ki,
            "kd": kd
        }


    def stop_chassis(self):
        """
        @description : 停止底盘全部运动
        @return : 执行结果
        """

        return self._call_motor(
            RPC_CHASSIS_STOP,
            require_ready=False
        )


    # =================================================
    # 18. 电机停止
    # =================================================

    def stop_motor(self, motor_id):
        """
        @description : 停止指定电机
        @param motor_id : M1 或 M2
        @return : 执行结果
        """

        return self._call_motor(
            RPC_MOTOR_STOP,
            self._get_motor_index(motor_id),
            require_ready=False
        )


    def stop_all_motors(self):
        """
        @description : 停止全部电机
        @return : 执行结果
        """

        return self._call_motor(
            RPC_MOTOR_STOP_ALL,
            require_ready=False
        )