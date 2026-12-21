FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive
ENV PYTHONUNBUFFERED=1

# --- ROS 2 Humble + Gazebo Classic 11 + плагины ---
RUN apt-get update && apt-get install -y --no-install-recommends \
    gazebo \
    libgazebo-dev \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-plugins \
    ros-humble-gazebo-ros \
    ros-humble-xacro \
    ros-humble-rviz2 \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-robot-state-publisher \
    ros-humble-tf2-ros \
    ros-humble-tf2-tools \
    python3-pip \
    python3-numpy \
    python3-scipy \
    python3-pandas \
    python3-yaml \
    python3-matplotlib \
    python3-sympy \
    libgl1-mesa-glx \
    libgl1-mesa-dri \
    mesa-utils \
    x11-apps \
    && rm -rf /var/lib/apt/lists/*

# --- pip-пакеты, которых может не быть в apt ---
RUN pip3 install --no-cache-dir --upgrade pip && \
    pip3 install --no-cache-dir \
        sympy \
        numpy \
        scipy \
        pandas \
        pyyaml \
        matplotlib

# --- source ROS 2 в каждом shell ---
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc

WORKDIR /ws

CMD ["/bin/bash"]