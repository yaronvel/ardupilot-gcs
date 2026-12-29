FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    git cmake build-essential \
    libpcl-dev libeigen3-dev libapr1-dev \
    python3-dev python3-numpy \
    ros-humble-pcl-ros ros-humble-pcl-conversions \
    ros-humble-rosbag2 ros-humble-rosbag2-storage-default-plugins \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt
RUN git clone --depth 1 https://github.com/Livox-SDK/Livox-SDK2.git \
    && cmake -S Livox-SDK2 -B Livox-SDK2/build \
    && cmake --build Livox-SDK2/build -j"$(nproc)" \
    && cmake --install Livox-SDK2/build \
    && ldconfig

RUN mkdir -p /ws_livox/src \
    && git clone --depth 1 https://github.com/Livox-SDK/livox_ros_driver2.git /ws_livox/src/livox_ros_driver2
COPY MID360s_config.json /ws_livox/src/livox_ros_driver2/config/MID360s_config.json
RUN /bin/bash -lc "source /opt/ros/humble/setup.bash && cd /ws_livox/src/livox_ros_driver2 && ./build.sh humble"

RUN mkdir -p /ws_fastlio/src \
    && git clone --depth 1 --branch ROS2 --recursive https://github.com/hku-mars/FAST_LIO.git /ws_fastlio/src/fast_lio
COPY mid360.yaml /ws_fastlio/src/fast_lio/config/mid360.yaml
COPY laserMapping.cpp /ws_fastlio/src/fast_lio/src/laserMapping.cpp
RUN /bin/bash -lc "source /opt/ros/humble/setup.bash && source /ws_livox/install/setup.bash && cd /ws_fastlio && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release"

COPY bridge.py start.sh record.sh /opt/official_lio/
RUN chmod +x /opt/official_lio/start.sh /opt/official_lio/bridge.py /opt/official_lio/record.sh

CMD ["/opt/official_lio/start.sh"]
