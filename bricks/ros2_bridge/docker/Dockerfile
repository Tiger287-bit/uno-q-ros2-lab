FROM ros:jazzy-ros-base-noble

SHELL ["/bin/bash", "-c"]

ENV DEBIAN_FRONTEND=noninteractive

ENV PYTHONUNBUFFERED=1


# =====================================================
# 1. 设置 ROS 2 工作空间
# =====================================================

WORKDIR /ros_ws


# =====================================================
# 2. 复制工作空间源码
# =====================================================

COPY ros_ws/src/ /ros_ws/src/


# =====================================================
# 3. 安装 ROS 2 功能包依赖
# =====================================================

ARG UBUNTU_PORTS_MIRROR=https://mirrors.ustc.edu.cn/ubuntu-ports

RUN find /etc/apt -type f \
        \( -name "*.list" -o -name "*.sources" \) \
        -exec sed -i \
        "s|http://ports.ubuntu.com/ubuntu-ports|${UBUNTU_PORTS_MIRROR}|g" {} + && \
    printf 'Acquire::Retries "5";\nAcquire::http::Timeout "30";\nAcquire::https::Timeout "30";\nAcquire::http::No-Cache "true";\n' \
        > /etc/apt/apt.conf.d/99-network && \
    apt-get clean && \
    rm -rf /var/lib/apt/lists/* && \
    apt-get -o APT::Update::Error-Mode=any update && \
    rosdep install \
        --from-paths /ros_ws/src \
        --ignore-src \
        --rosdistro jazzy \
        -y && \
    rm -rf /var/lib/apt/lists/*


# =====================================================
# 4. 编译 ROS 2 工作空间
# =====================================================

RUN source /opt/ros/jazzy/setup.bash && \
    colcon build \
        --executor sequential


# =====================================================
# 5. 配置容器启动脚本
# =====================================================

COPY docker-entrypoint.sh /docker-entrypoint.sh

RUN chmod +x /docker-entrypoint.sh


# =====================================================
# 6. 容器启动配置
# =====================================================

ENTRYPOINT ["/docker-entrypoint.sh"]

CMD ["ros2", "launch", "uno_q_bringup", "bringup.launch.py"]