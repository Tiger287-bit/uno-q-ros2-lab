"""
@description : Motor PID Lab 电机指令服务
             : 负责网页控制指令校验及业务转换
"""

import logging


logger = logging.getLogger(__name__)


# =========================================
# 1. 电机配置
# =========================================

MOTOR_INDEX = {

    "M1": 0,

    "M2": 1

}

# 初期测试最大 PWM
MAX_MANUAL_PWM = 80

# 前端 PWM 输入范围
FRONTEND_PWM_MAX = 255


# =========================================
# 2. 电机指令服务
# =========================================

class MotorCommandService:

    """
    @description : 管理网页到 MCU 的电机控制指令
    """

    def __init__(self, mcu_service):

        """
        @description : 初始化电机指令服务
        @param mcu_service : MCU 通信服务
        @return : None
        """

        self._mcu = mcu_service


    # =====================================
    # 3. 验证电机编号
    # =====================================

    def _get_motor_index(self, motor_id):

        """
        @description : 获取电机对应的 MCU 索引
        @param motor_id : M1 或 M2
        @return : int，电机索引
        """

        if motor_id not in MOTOR_INDEX:

            raise ValueError(
                "Invalid motor ID. Expected M1 or M2."
            )

        return MOTOR_INDEX[motor_id]


    # =====================================
    # 4. 统一指令入口
    # =====================================

    def execute(self, command, payload):

        """
        @description : 执行网页电机业务指令
        @param command : 指令名称
        @param payload : 指令参数
        @return : dict，执行结果
        """

        if not isinstance(payload, dict):

            raise TypeError(
                "Command payload must be a dictionary."
            )

        handlers = {

            "motor.enable": self._enable,

            "motor.disable": self._disable,

            "motor.set_pwm": self._set_pwm,

            "motor.stop": self._stop_motor,

            "motor.stop_all": self._disable,

            "telemetry.request": self._get_motor_state

        }

        handler = handlers.get(command)

        if handler is None:

            raise ValueError(
                f"Unsupported motor command: {command}"
            )

        result = handler(payload)

        return {

            "success": True,

            "command": command,

            "result": result

        }


    # =====================================
    # 5. 使能电机
    # =====================================

    def _enable(self, payload):

        """
        @description : 使能双轮电机驱动器
        @param payload : 指令参数
        @return : dict，使能结果
        """

        return self._mcu.enable_motors()


    # =====================================
    # 6. 关闭电机
    # =====================================

    def _disable(self, payload):

        """
        @description : 停止全部电机
        @param payload : 指令参数
        @return : dict，停止结果
        """

        return self._mcu.disable_motors()


    # =====================================
    # 7. 设置电机 PWM
    # =====================================

    def _set_pwm(self, payload):

        """
        @description : 设置指定电机 PWM 和方向
        @param payload : 电机编号、PWM 和方向
        @return : dict，实际执行结果
        """

        motor_id = payload.get("motor_id")

        pwm = payload.get("pwm")

        direction = payload.get("direction")

        motor_index = self._get_motor_index(
            motor_id
        )

        if (
            type(pwm) is not int
            or not 0 <= pwm <= FRONTEND_PWM_MAX
        ):

            raise ValueError(
                "PWM must be between 0 and 255."
            )

        if pwm == 0:

            signed_pwm = 0

            direction = "stopped"

        else:

            if direction not in ("forward", "reverse"):

                raise ValueError(
                    "Direction must be forward or reverse."
                )

            # 限制初期测试最大 PWM
            applied_pwm = min(
                pwm,
                MAX_MANUAL_PWM
            )

            signed_pwm = (
                applied_pwm
                if direction == "forward"
                else -applied_pwm
            )

        result = self._mcu.set_motor_pwm(
            motor_index,
            signed_pwm
        )

        return {

            "motor_id": motor_id,

            "requested_pwm": pwm,

            "applied_pwm": abs(signed_pwm),

            "direction": direction,

            "latency_ms": result["latency_ms"]

        }


    # =====================================
    # 8. 停止指定电机
    # =====================================

    def _stop_motor(self, payload):

        """
        @description : 停止指定电机
        @param payload : 电机编号
        @return : dict，停止结果
        """

        motor_id = payload.get("motor_id")

        motor_index = self._get_motor_index(
            motor_id
        )

        return self._mcu.stop_motor(
            motor_index
        )


    # =====================================
    # 9. 获取电机状态
    # =====================================

    def _get_motor_state(self, payload):

        """
        @description : 获取 MCU 当前电机状态
        @param payload : 指令参数
        @return : dict，电机状态
        """

        return self._mcu.get_motor_state()