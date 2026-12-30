# syntax=docker/dockerfile:1.7
FROM docker.io/osrf/ros:jazzy-desktop

ARG USERNAME=strider
ARG USER_UID=1000
ARG USER_GID=1000

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8 \
    ROS_DISTRO=jazzy \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    CYCLONEDDS_URI=file:///strider_ws/docker/cyclonedds_loopback.xml \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all \
    CCACHE_DIR=/home/${USERNAME}/.ccache \
    COLCON_DEFAULTS_FILE=/strider_ws/colcon_defaults.yaml

# Install build tools, static analysis, debuggers, math/3D libs, and ROS 2 Jazzy + Gazebo Harmonic deps
RUN apt-get update && apt-get install -y --no-install-recommends \
    # Build & developer tooling
    build-essential \
    cmake \
    ninja-build \
    ccache \
    clang \
    clangd \
    clang-format \
    clang-tidy \
    cppcheck \
    gdb \
    valgrind \
    git \
    curl \
    wget \
    sudo \
    tmux \
    locales \
    # OpenGL / X11 diagnostics & runtime support
    mesa-utils \
    libgl1 \
    libegl1 \
    libx11-6 \
    libxext6 \
    libxrender1 \
    libxrandr2 \
    libxi6 \
    libxkbcommon-x11-0 \
    # Core math & 3D libraries
    libeigen3-dev \
    libpcl-dev \
    libopencv-dev \
    libgtest-dev \
    # Python tooling for colcon and evaluation scripts
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-pytest \
    python3-numpy \
    python3-matplotlib \
    python3-yaml \
    # ROS 2 Jazzy middleware, simulation, perception, lifecycle, and testing
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-ros-gz \
    ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-plotjuggler-ros \
    ros-jazzy-rosbag2-storage-mcap \
    ros-jazzy-pcl-ros \
    ros-jazzy-pcl-conversions \
    ros-jazzy-cv-bridge \
    ros-jazzy-rclcpp-lifecycle \
    ros-jazzy-lifecycle-msgs \
    ros-jazzy-tf2-ros \
    ros-jazzy-tf2-eigen \
    ros-jazzy-tf2-geometry-msgs \
    ros-jazzy-ament-cmake-gtest \
    ros-jazzy-launch-testing-ament-cmake \
    ros-jazzy-launch-testing-ros \
    ros-jazzy-rosidl-default-generators \
    ros-jazzy-rosidl-default-runtime \
    && locale-gen en_US.UTF-8 \
    && rm -rf /var/lib/apt/lists/*

# Create non-root developer user (handles Ubuntu 24.04's default 'ubuntu' user on UID/GID 1000)
RUN set -eux; \
    if getent passwd "${USER_UID}" >/dev/null; then \
        OLD_USER="$(getent passwd "${USER_UID}" | cut -d: -f1)"; \
        if [ "${OLD_USER}" != "${USERNAME}" ]; then \
            usermod -l "${USERNAME}" -d "/home/${USERNAME}" -m "${OLD_USER}"; \
        fi; \
    else \
        if ! getent group "${USER_GID}" >/dev/null; then \
            groupadd --gid "${USER_GID}" "${USERNAME}"; \
        fi; \
        useradd --uid "${USER_UID}" --gid "${USER_GID}" -m -s /bin/bash "${USERNAME}"; \
    fi; \
    if getent group "${USER_GID}" >/dev/null; then \
        OLD_GROUP="$(getent group "${USER_GID}" | cut -d: -f1)"; \
        if [ "${OLD_GROUP}" != "${USERNAME}" ]; then \
            groupmod -n "${USERNAME}" "${OLD_GROUP}"; \
        fi; \
    fi; \
    mkdir -p "/home/${USERNAME}/.ccache" /strider_ws; \
    chown -R "${USER_UID}:${USER_GID}" "/home/${USERNAME}" /strider_ws; \
    echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}"; \
    chmod 0440 "/etc/sudoers.d/${USERNAME}"

COPY docker/entrypoint.sh /usr/local/bin/strider-entrypoint.sh
RUN chmod +x /usr/local/bin/strider-entrypoint.sh

USER ${USERNAME}
WORKDIR /strider_ws

RUN { \
      echo 'source /opt/ros/jazzy/setup.bash'; \
      echo 'if [ -f /strider_ws/install/setup.bash ]; then source /strider_ws/install/setup.bash; fi'; \
      echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'; \
      echo 'export CYCLONEDDS_URI=file:///strider_ws/docker/cyclonedds_loopback.xml'; \
      echo 'export COLCON_DEFAULTS_FILE=/strider_ws/colcon_defaults.yaml'; \
      echo 'export PATH="/usr/lib/ccache:${PATH}"'; \
    } >> "/home/${USERNAME}/.bashrc"

ENTRYPOINT ["/usr/local/bin/strider-entrypoint.sh"]
CMD ["bash"]
