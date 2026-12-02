cd ~/ArduinoApps/ros2_test

python3 - <<'PY'
from pathlib import Path

path = Path("python/main.py")

source = path.read_text(encoding="utf-8")

patches = [

    # 1. 导入 ROS 2 业务服务

    (
        "from services.odom_origin import OdomOrigin",
        "from services.odom_origin import OdomOrigin\n"
        "from services.ros2_service import ROS2Service"
    ),

    # 2. 创建服务实例

    (
        "odom_origin = OdomOrigin()",
        "odom_origin = OdomOrigin()\n\n"
        "ros2_service = ROS2Service()"
    ),

    # 3. 保存底盘快照系统时间

    (
        "            chassis_timestamp = time.monotonic()",
        "            chassis_timestamp = time.monotonic()\n"
        "            chassis_stamp_ns = time.time_ns()"
    ),

    # 4. 发布已经完成原点转换和 EKF 更新的遥测数据

    (
        "            _latest_telemetry_at = chassis_timestamp",
        "            _latest_telemetry_at = chassis_timestamp\n\n"
        "            ros2_service.publish_telemetry(\n"
        "                telemetry,\n"
        "                chassis_stamp_ns\n"
        "            )"
    ),

    # 5. 增加 ROS 2 状态查询 API

    (
        "def initialize_webui():",
        "def get_ros2_status():\n"
        '    """获取 ROS 2 通信服务状态。"""\n'
        "    return {\n"
        '        "success": True,\n'
        '        "ros2": ros2_service.get_status()\n'
        "    }\n\n\n"
        "def initialize_webui():"
    ),

    (
        "    ui.on_connect(handle_connect)",
        '    ui.expose_api("GET", "/api/ros2/status", get_ros2_status)\n\n'
        "    ui.on_connect(handle_connect)"
    ),

    # 6. 管理 ROS 2 通信线程生命周期

    (
        "    initialize_application()\n\n"
        "    App.run(\n"
        "        user_loop=user_loop\n"
        "    )",

        "    initialize_application()\n\n"
        "    ros2_service.start()\n\n"
        "    try:\n"
        "        App.run(\n"
        "            user_loop=user_loop\n"
        "        )\n"
        "    finally:\n"
        "        ros2_service.stop()"
    )

]

if "ros2_service = ROS2Service()" in source:
    raise SystemExit("ROS 2 integration already exists.")

updated = source

for index, (old, new) in enumerate(patches, 1):

    count = updated.count(old)

    if count != 1:

        raise SystemExit(
            f"Patch {index} failed: "
            f"expected 1 anchor, found {count}"
        )

    updated = updated.replace(old, new, 1)

compile(updated, str(path), "exec")

path.write_text(updated, encoding="utf-8")

print("ROS 2 integration completed.")
PY