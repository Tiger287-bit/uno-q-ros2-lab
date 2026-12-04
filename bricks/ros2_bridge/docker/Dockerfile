FROM ros:jazzy-ros-base-noble

SHELL ["/bin/bash", "-c"]

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    ROS_DOMAIN_ID=0 \
    ROS_DISTRO=jazzy

WORKDIR /ros_ws


# =====================================================
# 1. APT 软件源与网络优化
# =====================================================

ARG UBUNTU_PORTS_MIRROR=https://mirrors.ustc.edu.cn/ubuntu-ports

RUN find /etc/apt -type f \
        \( -name "*.list" -o -name "*.sources" \) \
        -exec sed -i \
        -e "s|http://ports.ubuntu.com/ubuntu-ports|${UBUNTU_PORTS_MIRROR}|g" \
        -e "s|https://ports.ubuntu.com/ubuntu-ports|${UBUNTU_PORTS_MIRROR}|g" \
        {} + && \
    printf 'Acquire::Retries "5";\nAcquire::http::Timeout "30";\nAcquire::https::Timeout "30";\nAcquire::http::No-Cache "true";\n' \
        > /etc/apt/apt.conf.d/99-network


# =====================================================
# 2. 复制完整 ROS2 工作空间
# =====================================================

COPY ros_ws/src/ /ros_ws/src/


# =====================================================
# 3. 安装 ROS2 运行依赖
# =====================================================

RUN apt-get clean && \
    rm -rf /var/lib/apt/lists/* && \
    apt-get -o APT::Update::Error-Mode=any update && \
    apt-get install -y --no-install-recommends \
        ros-jazzy-rosbridge-server \
        ros-jazzy-foxglove-bridge \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-joy \
        ros-jazzy-teleop-twist-joy \
        ros-jazzy-slam-toolbox \
        ros-jazzy-nav2-map-server \
        ros-jazzy-tf2-ros \
        ros-jazzy-lifecycle-msgs \
        python3-yaml && \
    rosdep install \
        --from-paths /ros_ws/src \
        --ignore-src \
        --rosdistro jazzy \
        -y && \
    rm -rf /var/lib/apt/lists/*


# =====================================================
# 4. 编译完整 ROS2 工作空间
# =====================================================

RUN source /opt/ros/jazzy/setup.bash && \
    colcon build \
        --executor sequential && \
    rm -rf /ros_ws/build /ros_ws/log


# =====================================================
# 5. SLAM 配置及地图目录
# =====================================================

RUN mkdir -p \
        /opt/uno_q_slam/config \
        /opt/uno_q_slam/web \
        /maps

COPY ros_ws/src/uno_q_bringup/config/slam.yaml \
     /opt/uno_q_slam/config/slam.yaml


# =====================================================
# 6. SLAM WebUI、地图与导航
# =====================================================

COPY slam_web/ /opt/uno_q_slam/web/


# =====================================================
# 7. 容器启动脚本
# =====================================================

COPY docker-entrypoint.sh /docker-entrypoint.sh

RUN chmod +x /docker-entrypoint.sh


# =====================================================
# 8. 容器端口
# =====================================================

EXPOSE 9090
EXPOSE 8765


# =====================================================
# 9. 启动完整机器人系统
# =====================================================

WORKDIR /ros_ws

ENTRYPOINT ["/docker-entrypoint.sh"]

CMD ["ros2", "launch", "/opt/uno_q_slam/web/webui_bringup.launch.py"]

