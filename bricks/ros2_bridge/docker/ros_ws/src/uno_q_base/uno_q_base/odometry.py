"""
@description : UNO Q 标准 ROS 2 里程计转换模块
"""

import math

from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped


UNKNOWN_VARIANCE = 1e6


# =====================================================
# 1. 数据有效性检查
# =====================================================

def finite(value):
    """
    @description : 检查输入是否为有限数值
    @param value : 输入数值
    @return : true 表示有效
    """

    return (
        type(value) in (int, float)
        and math.isfinite(value)
    )


def valid_odometry(data):
    """
    @description : 检查里程计数据有效性
    @param data : 底盘里程计字典
    @return : true 表示有效
    """

    if not isinstance(data, dict):
        return False

    if data.get("valid") is not True:
        return False

    if data.get("velocity_valid") is not True:
        return False

    return all(
        finite(data.get(key))
        for key in (
            "x_m",
            "y_m",
            "yaw_rad",
            "linear_mps",
            "angular_radps"
        )
    )


# =====================================================
# 2. 四元数转换
# =====================================================

def yaw_to_quaternion(yaw):
    """
    @description : 二维航向角转换为四元数
    @param yaw : 航向角，单位 rad
    @return : x、y、z、w
    """

    return (
        0.0,
        0.0,
        math.sin(yaw * 0.5),
        math.cos(yaw * 0.5)
    )


# =====================================================
# 3. 协方差转换
# =====================================================

def unknown_covariance():
    """
    @description : 创建高不确定性的协方差矩阵
    @return : 36 元素数组
    """

    covariance = [0.0] * 36

    for i in range(6):

        covariance[i * 6 + i] = UNKNOWN_VARIANCE

    return covariance


def convert_pose_covariance(data):
    """
    @description : 将二维 EKF 协方差转换为 ROS 2 格式
    @param data : 里程计字典
    @return : ROS 2 6x6 位姿协方差
    """

    covariance = unknown_covariance()

    matrix = data.get("pose_covariance")

    if matrix is None:
        return covariance

    if not (
        isinstance(matrix, list)
        and len(matrix) == 3
        and all(
            isinstance(row, list)
            and len(row) == 3
            and all(finite(value) for value in row)
            for row in matrix
        )
    ):

        raise ValueError("Invalid pose covariance.")

    if any(matrix[i][i] < 0 for i in range(3)):

        raise ValueError(
            "Negative pose covariance diagonal."
        )

    # EKF 顺序：x、y、yaw
    # ROS 顺序：x、y、z、roll、pitch、yaw

    indices = (0, 1, 5)

    for i in range(3):

        for j in range(3):

            covariance[
                indices[i] * 6 + indices[j]
            ] = float(matrix[i][j])

    return covariance


# =====================================================
# 4. ROS 2 里程计消息转换
# =====================================================

def create_odometry(
    data,
    stamp,
    odom_frame,
    base_frame
):
    """
    @description : 创建 ROS 2 Odometry 消息
    @param data : 底盘里程计
    @param stamp : ROS 2 时间戳
    @param odom_frame : 父坐标系
    @param base_frame : 子坐标系
    @return : Odometry 消息
    """

    if not valid_odometry(data):

        raise ValueError("Invalid odometry data.")

    msg = Odometry()

    msg.header.stamp = stamp

    msg.header.frame_id = odom_frame

    msg.child_frame_id = base_frame

    # 机器人在 odom 坐标系中的位置

    msg.pose.pose.position.x = float(data["x_m"])

    msg.pose.pose.position.y = float(data["y_m"])

    msg.pose.pose.position.z = 0.0

    # 航向转换为四元数

    qx, qy, qz, qw = yaw_to_quaternion(
        data["yaw_rad"]
    )

    msg.pose.pose.orientation.x = qx

    msg.pose.pose.orientation.y = qy

    msg.pose.pose.orientation.z = qz

    msg.pose.pose.orientation.w = qw

    # base_link 坐标系下的速度

    msg.twist.twist.linear.x = float(
        data["linear_mps"]
    )

    msg.twist.twist.angular.z = float(
        data["angular_radps"]
    )

    # 协方差

    msg.pose.covariance = convert_pose_covariance(
        data
    )

    msg.twist.covariance = unknown_covariance()

    return msg


# =====================================================
# 5. TF 转换
# =====================================================

def create_transform(odom):
    """
    @description : 根据 Odometry 创建动态 TF
    @param odom : ROS 2 里程计消息
    @return : TransformStamped
    """

    transform = TransformStamped()

    transform.header = odom.header

    transform.child_frame_id = odom.child_frame_id

    position = odom.pose.pose.position

    transform.transform.translation.x = position.x

    transform.transform.translation.y = position.y

    transform.transform.translation.z = position.z

    transform.transform.rotation = (
        odom.pose.pose.orientation
    )

    return transform