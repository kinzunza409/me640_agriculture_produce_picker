FROM docker.io/library/ros:jazzy-ros-base-noble AS kortex-builder

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

ARG KORTEX_COMMIT=63944dee465d836ea714a114ea3657dfa1617d95
ARG KORTEX_API_URL=https://artifactory.kinovaapps.com/artifactory/generic-public/kortex/API/2.8.0/linux_x86-64_gcc_5.4.zip
ARG KORTEX_API_MD5=b9b68885df8e1dd0e5a2ba7285f14c0d
ARG KORTEX_DRIVER_URL=https://artifactory.kinovaapps.com:443/artifactory/generic-public/kortex/API/2.5.0/linux_x86-64_x86_gcc.zip
ARG KORTEX_DRIVER_MD5=64bd86e7ab8bda90ef1fc7d6a356e080

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    curl \
    git \
    python3-colcon-common-extensions \
    unzip \
    ros-jazzy-hardware-interface \
    ros-jazzy-pluginlib \
    ros-jazzy-rclcpp \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /tmp/kortex_ws
RUN git clone https://github.com/Kinovarobotics/ros2_kortex.git src/ros2_kortex_official \
    && git -C src/ros2_kortex_official checkout --detach "${KORTEX_COMMIT}" \
    && curl --fail --location --retry 3 --output /tmp/kortex_api.zip "${KORTEX_API_URL}" \
    && echo "${KORTEX_API_MD5}  /tmp/kortex_api.zip" | md5sum --check --status \
    && curl --fail --location --retry 3 --output /tmp/kortex_driver.zip "${KORTEX_DRIVER_URL}" \
    && echo "${KORTEX_DRIVER_MD5}  /tmp/kortex_driver.zip" | md5sum --check --status \
    && mkdir -p vendor/kortex_api_2.8.0 vendor/kortex_driver_2.5.0 \
    && unzip -q /tmp/kortex_api.zip -d vendor/kortex_api_2.8.0 \
    && unzip -q /tmp/kortex_driver.zip -d vendor/kortex_driver_2.5.0

RUN source /opt/ros/jazzy/setup.bash \
    && colcon --log-base log build \
      --base-paths src/ros2_kortex_official \
      --build-base build \
      --install-base /opt/kinova_kortex \
      --packages-select kortex_api \
      --cmake-args -Wno-dev \
        -DFETCHCONTENT_SOURCE_DIR_KINOVA_BINARY_API=/tmp/kortex_ws/vendor/kortex_api_2.8.0 \
    && source /opt/kinova_kortex/setup.bash \
    && colcon --log-base log build \
      --base-paths src/ros2_kortex_official \
      --build-base build \
      --install-base /opt/kinova_kortex \
      --packages-select kortex_driver \
      --cmake-args -Wno-dev \
        -DFETCHCONTENT_SOURCE_DIR_KINOVA_BINARY_API=/tmp/kortex_ws/vendor/kortex_driver_2.5.0

FROM docker.io/library/ros:jazzy-ros-base-noble

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    curl \
    git \
    iproute2 \
    iputils-ping \
    python3-colcon-common-extensions \
    python3-pip \
    python3-rosdep \
    python3-vcstool \
    tmux \
    unzip \
    ros-jazzy-geometry-msgs \
    ros-jazzy-hardware-interface \
    ros-jazzy-kinova-gen3-7dof-robotiq-2f-85-moveit-config \
    ros-jazzy-launch \
    ros-jazzy-launch-ros \
    ros-jazzy-imu-filter-madgwick \
    ros-jazzy-moveit-servo \
    ros-jazzy-pluginlib \
    ros-jazzy-rclcpp \
    ros-jazzy-rclpy \
    ros-jazzy-rmw-fastrtps-cpp \
    ros-jazzy-robot-localization \
    ros-jazzy-ros2controlcli \
    ros-jazzy-rosbag2-py \
    ros-jazzy-rosbag2-storage-mcap \
    ros-jazzy-sensor-msgs \
    ros-jazzy-std-srvs \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-tf2-geometry-msgs \
    ros-jazzy-tf2-ros \
    ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*

COPY --from=kortex-builder /opt/kinova_kortex /opt/kinova_kortex

# Jazzy's released Kortex and Robotiq descriptions disagree on several xacro
# argument names. Apply the tested compatibility change inline because
# scripts/husky_deploy.sh deliberately builds this Dockerfile with an empty
# context; adding COPY here would break that deployment contract.
RUN set -eux; \
    file=/opt/ros/jazzy/share/kortex_description/grippers/robotiq_2f_85/urdf/robotiq_2f_85_macro.xacro; \
    sed -i 's/\r$//' "$file"; \
    sed -i \
      -e 's/mock_sensor_commands="${fake_sensor_commands}"/fake_sensor_commands="${fake_sensor_commands}"/' \
      -e 's/sim_gazebo="${sim_gazebo}"/sim_ignition="${sim_gazebo}"/' \
      -e 's/sim_isaac="${sim_isaac}"/sim_isaac="${sim_isaac}">/' \
      -e '/isaac_joint_commands="${isaac_joint_commands}"/d' \
      -e '/isaac_joint_states="${isaac_joint_states}"/d' \
      "$file"; \
    ! grep -q 'mock_sensor_commands=' "$file"; \
    set +u; . /opt/ros/jazzy/setup.sh; set -u; \
    xacro "$file" >/tmp/robotiq_xacro_check.urdf; \
    rm /tmp/robotiq_xacro_check.urdf

# ---------------------------------------------------------------------------
# RealSense: build librealsense + realsense-ros from source with the RSUSB
# (user-space libusb) backend instead of the stock apt packages.
#
# The stock ros-jazzy-librealsense2 apt package uses the default V4L2
# kernel-driver backend (/dev/videoN + uvcvideo + hid-sensor-hub). On the
# D435i this reliably triggers a USB re-enumeration when the IMU/HID sensor
# hub is powered on, breaking gyro/accel streaming. FORCE_RSUSB_BACKEND=ON
# builds a user-space libusb backend that bypasses V4L2/uvcvideo/hid entirely.
# This is a build-time-only CMake flag (no runtime/env switch exists), so both
# librealsense and the realsense-ros wrapper must be built from source.
# ---------------------------------------------------------------------------

# librealsense from source (RSUSB backend). Kept in its own layer so it caches
# independently and compile failures are easy to isolate.
ARG LIBREALSENSE_VERSION=v2.58.2
RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    git \
    pkg-config \
    libssl-dev \
    libusb-1.0-0-dev \
    libudev-dev \
    && rm -rf /var/lib/apt/lists/* \
    && git clone --depth 1 --branch ${LIBREALSENSE_VERSION} \
        https://github.com/IntelRealSense/librealsense.git /tmp/librealsense \
    && cmake -S /tmp/librealsense -B /tmp/librealsense/build \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DFORCE_RSUSB_BACKEND=ON \
        -DBUILD_EXAMPLES=OFF \
        -DBUILD_GRAPHICAL_EXAMPLES=OFF \
        -DBUILD_PYTHON_BINDINGS=OFF \
        -DBUILD_UNIT_TESTS=OFF \
        -DBUILD_TOOLS=OFF \
        -DBUILD_WITH_OPENMP=ON \
    && cmake --build /tmp/librealsense/build --target install -- -j$(nproc) \
    && ldconfig \
    && rm -rf /tmp/librealsense

# realsense-ros (realsense2_camera + msgs + description) built against the
# custom librealsense above, into an overlay workspace at /opt/realsense_ws.
ARG REALSENSE_ROS_VERSION=4.58.2
RUN mkdir -p /opt/realsense_ws/src \
    && git clone --depth 1 --branch ${REALSENSE_ROS_VERSION} \
        https://github.com/IntelRealSense/realsense-ros.git \
        /opt/realsense_ws/src/realsense-ros \
    && apt-get update \
    && rosdep update --rosdistro jazzy \
    && rosdep install --from-paths /opt/realsense_ws/src --ignore-src -r -y \
        --skip-keys=librealsense2 \
    && rm -rf /var/lib/apt/lists/* \
    && cd /opt/realsense_ws \
    && . /opt/ros/jazzy/setup.sh \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf /opt/realsense_ws/build /opt/realsense_ws/log

RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc \
    && echo 'source /opt/kinova_kortex/setup.bash' >> /root/.bashrc \
    && echo 'source /opt/realsense_ws/install/setup.bash' >> /root/.bashrc \
    && echo '[ -f /project/ros_ws/install/setup.bash ] && source /project/ros_ws/install/setup.bash' >> /root/.bashrc

WORKDIR /project
