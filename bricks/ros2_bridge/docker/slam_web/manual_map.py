"""
@description : 历史地图加载及手动初始位姿标定
             : 通过融合里程计持续计算地图坐标
"""

import base64
import math
import time
import uuid

import yaml

from rclpy.time import Time

from tf2_ros import (
    TransformBroadcaster,
    TransformException
)

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid


def normalize_angle(angle):
    """
    @description : 将角度归一化到-pi至pi
    @param angle : 原始角度，单位rad
    @return : 归一化后的角度
    """

    return math.atan2(
        math.sin(angle),
        math.cos(angle)
    )


def compose_pose(a, b):
    """
    @description : 二维刚体坐标变换组合
    @param a : 第一个位姿[x,y,yaw]
    @param b : 第二个位姿[x,y,yaw]
    @return : 组合后的位姿
    """

    c = math.cos(a[2])
    s = math.sin(a[2])

    return [
        a[0] + c * b[0] - s * b[1],
        a[1] + s * b[0] + c * b[1],
        normalize_angle(a[2] + b[2])
    ]


def inverse_pose(pose):
    """
    @description : 计算二维位姿的逆变换
    @param pose : 原始位姿
    @return : 逆变换位姿
    """

    x, y, yaw = pose

    c = math.cos(yaw)
    s = math.sin(yaw)

    return [
        -c * x - s * y,
        s * x - c * y,
        normalize_angle(-yaw)
    ]


def quaternion_yaw(q):
    """
    @description : 从四元数提取航向角
    @param q : ROS四元数
    @return : 航向角，单位rad
    """

    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


class ManualMapMixin:

    def init_manual_map(self):
        """
        @description : 初始化历史地图定位模块
        """

        self.manual_publisher = None

        self.manual_offset = None

        self.manual_revision = None

        self.manual_odom_stamp = None

        self.manual_reason = "尚未加载地图"

        self.manual_tf = TransformBroadcaster(self)

    def manual_active(self):
        """
        @description : 判断历史地图模式是否启用
        """

        return self.manual_publisher is not None

    def manual_ready(self):
        """
        @description : 判断手动定位是否有效
        """

        return (
            self.manual_active()
            and self.manual_offset is not None
            and self.pose_at is not None
            and time.monotonic() - self.pose_at < 0.5
        )

    def read_manual_odom(self):
        """
        @description : 读取最新融合里程计TF
        @return : 位姿及ROS时间戳
        """

        try:

            tf = self.tf_buffer.lookup_transform(
                "odom",
                "base_footprint",
                Time()
            )

        except TransformException as error:

            raise RuntimeError(
                "尚未获取有效融合里程计TF"
            ) from error

        stamp = (
            tf.header.stamp.sec * 1000000000
            + tf.header.stamp.nanosec
        )

        now = self.get_clock().now().nanoseconds

        age = (now - stamp) / 1000000000.0

        if stamp <= 0 or not -0.05 <= age < 0.5:

            raise RuntimeError("融合里程计TF已过期")

        translation = tf.transform.translation

        pose = [
            float(translation.x),
            float(translation.y),
            quaternion_yaw(tf.transform.rotation)
        ]

        if not all(math.isfinite(v) for v in pose):

            raise RuntimeError("无效里程计位姿")

        return pose, stamp, tf.header.stamp, age

    def create_manual_grid(self, data):
        """
        @description : 将历史PGM地图转换为OccupancyGrid
        @param data : 已加载的历史地图数据
        @return : ROS2占据栅格地图
        """

        width = data["width"]
        height = data["height"]

        resolution = float(data["resolution"])

        origin = data["origin"]

        if (
            not math.isfinite(resolution)
            or resolution <= 0
            or len(origin) != 3
            or not all(math.isfinite(v) for v in origin)
        ):

            raise RuntimeError("历史地图元数据无效")

        pixels = base64.b64decode(data["gray"])

        if len(pixels) != width * height:

            raise RuntimeError("历史地图尺寸无效")

        # 本版本使用Nav2保存的三值PGM地图。
        # 黑色为障碍物，白色为自由区域，
        # 灰色或其他未明确标识的区域保留为未知。
        lookup = [
            100 if p <= 10
            else 0 if p >= 250
            else -1
            for p in range(256)
        ]

        grid = OccupancyGrid()

        grid.header.frame_id = "map"

        grid.header.stamp = (
            self.get_clock().now().to_msg()
        )

        grid.info.map_load_time = grid.header.stamp

        grid.info.width = width
        grid.info.height = height
        grid.info.resolution = resolution

        grid.info.origin.position.x = float(origin[0])
        grid.info.origin.position.y = float(origin[1])

        grid.info.origin.orientation.z = math.sin(
            origin[2] / 2.0
        )

        grid.info.origin.orientation.w = math.cos(
            origin[2] / 2.0
        )

        # 将PGM图像左上角坐标转换为ROS左下角坐标。
        grid.data = [
            lookup[p]
            for y in range(height - 1, -1, -1)
            for p in pixels[y * width:(y + 1) * width]
        ]

        return grid

    def open_manual_map(self, name):
        """
        @description : 加载历史地图并进入手动定位模式
        @param name : 地图目录名称
        """

        if self.running():

            raise RuntimeError("请先停止SLAM建图")

        path = self.map_path(name)

        if not self.complete_map(path):

            raise RuntimeError("历史地图文件不完整")

        metadata = yaml.safe_load(
            (path / "map.yaml").read_text()
        )

        if (
            metadata.get("mode", "trinary") != "trinary"
            or metadata.get("negate", 0) != 0
        ):

            raise RuntimeError("仅支持当前系统保存的三值地图")

        with self.data_lock:

            own_publisher = int(self.manual_active())

            if self.count_publishers("/map") > own_publisher:

                raise RuntimeError("检测到其他地图发布节点")

            # 切换地图必须废弃上一张地图的标定。
            self.close_manual_map()

            # 复用现有PGM及YAML解析逻辑。
            self.preview_map(name)

            grid = self.create_manual_grid(
                self.map_data
            )

            qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL
            )

            publisher = self.create_publisher(
                OccupancyGrid,
                "/map",
                qos
            )

            try:

                publisher.publish(grid)

            except Exception:

                self.destroy_publisher(publisher)
                raise

            self.manual_publisher = publisher

            self.manual_revision = uuid.uuid4().hex

            self.manual_offset = None
            self.manual_odom_stamp = None

            self.manual_reason = "请在地图上标定初始位姿"

            self.map_data["kind"] = "manual"

            self.pose = None
            self.pose_at = None

            self.phase = "manual"

    def close_manual_map(self):
        """
        @description : 退出历史地图定位模式
                     : 停止发布地图及全局TF
        """

        with self.data_lock:

            if not self.manual_active():

                return

            self.destroy_publisher(
                self.manual_publisher
            )

            self.manual_publisher = None

            self.manual_offset = None

            self.manual_revision = None

            self.manual_odom_stamp = None

            self.manual_reason = "尚未加载地图"

            self.pose = None
            self.pose_at = None

            self.phase = "idle"

            if self.map_data is not None:

                self.map_data["kind"] = "preview"

    def set_manual_pose(self, payload):
        """
        @description : 标定机器人在历史地图中的初始位姿
        @param payload : 地图代次及x/y/yaw
        """

        with self.data_lock:

            if not self.manual_active():

                raise RuntimeError("请先加载历史地图")

            if payload.get("revision") != self.manual_revision:

                raise RuntimeError("地图已经切换，请重新标定")

            values = [
                payload.get("x"),
                payload.get("y"),
                payload.get("yaw")
            ]

            if not all(
                type(v) in (int, float)
                and math.isfinite(v)
                for v in values
            ):

                raise RuntimeError("初始位姿无效")

            x, y, yaw = map(float, values)

            data = self.map_data

            mx, my, angle = data["origin"]

            dx = x - mx
            dy = y - my

            resolution = data["resolution"]

            gx = math.floor(
                (
                    math.cos(angle) * dx
                    + math.sin(angle) * dy
                ) / resolution
            )

            gy = math.floor(
                (
                    -math.sin(angle) * dx
                    + math.cos(angle) * dy
                ) / resolution
            )

            width = data["width"]
            height = data["height"]

            if not (
                0 <= gx < width
                and 0 <= gy < height
            ):

                raise RuntimeError("标定位置超出地图范围")

            pixels = base64.b64decode(data["gray"])

            index = (
                (height - gy - 1) * width + gx
            )

            if pixels[index] < 250:

                raise RuntimeError("请在白色自由区域标定")

            odom, stamp, _, age = self.read_manual_odom()

            target = [
                x,
                y,
                normalize_angle(yaw)
            ]

            # T_map_odom = T_map_base * inv(T_odom_base)
            self.manual_offset = compose_pose(
                target,
                inverse_pose(odom)
            )

            self.manual_odom_stamp = stamp

            self.pose = {
                "frame_id": "map",
                "value": target
            }

            self.pose_at = (
                time.monotonic() - max(0.0, age)
            )

            self.manual_reason = "手动标定成功"

    def invalidate_manual_pose(self, reason):
        """
        @description : 里程计异常时撤销定位有效性
        @param reason : 失效原因
        """

        self.manual_offset = None

        self.manual_odom_stamp = None

        self.manual_reason = reason

    def update_manual_pose(self):
        """
        @description : 持续更新机器人全局位姿并发布TF
                     : 静止时同样保持位置更新
        """

        if (
            not self.manual_active()
            or self.manual_offset is None
        ):

            return

        try:

            odom, stamp, stamp_msg, age = (
                self.read_manual_odom()
            )

        except RuntimeError:

            if (
                self.pose_at is None
                or time.monotonic() - self.pose_at > 1.0
            ):

                self.invalidate_manual_pose(
                    "里程计中断，请重新标定"
                )

            return

        # 检测时间回退或长时间的里程计断流。
        if self.manual_odom_stamp is not None:

            delta = stamp - self.manual_odom_stamp

            if delta < 0 or delta > 1000000000:

                self.invalidate_manual_pose(
                    "里程计连续性异常，请重新标定"
                )

                return

        self.manual_odom_stamp = stamp

        self.pose = {
            "frame_id": "map",
            "value": compose_pose(
                self.manual_offset,
                odom
            )
        }

        self.pose_at = (
            time.monotonic() - max(0.0, age)
        )

        x, y, yaw = self.manual_offset

        tf = TransformStamped()

        tf.header.frame_id = "map"

        # 使用实际里程计时间戳，不伪造新鲜TF。
        tf.header.stamp = stamp_msg

        tf.child_frame_id = "odom"

        tf.transform.translation.x = x
        tf.transform.translation.y = y

        tf.transform.rotation.z = math.sin(yaw / 2.0)
        tf.transform.rotation.w = math.cos(yaw / 2.0)

        self.manual_tf.sendTransform(tf)
