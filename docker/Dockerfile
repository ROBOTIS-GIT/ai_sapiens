FROM ros:jazzy

WORKDIR /root

ARG ONNXRUNTIME_VERSION=1.23.2
ARG INSTALL_JETSON_TENSORRT=auto

COPY scripts/install_onnxruntime.sh scripts/install_jetson_tensorrt.sh /tmp/
RUN apt-get update && \
    apt-get install -y --no-install-recommends curl ca-certificates unzip vim nano tmux && \
    bash /tmp/install_onnxruntime.sh "$ONNXRUNTIME_VERSION" && \
    if [ "$INSTALL_JETSON_TENSORRT" = "1" ] || \
       { [ "$INSTALL_JETSON_TENSORRT" = "auto" ] && [ "$(dpkg --print-architecture)" = "arm64" ]; }; then \
      bash /tmp/install_jetson_tensorrt.sh; \
    fi && \
    rm -rf /var/lib/apt/lists/* /tmp/install_onnxruntime.sh /tmp/install_jetson_tensorrt.sh

ENV COLCON_WS=/root/ros2_ws
WORKDIR ${COLCON_WS}

RUN mkdir -p ${COLCON_WS}/src

COPY ai_sapiens_ci.repos /tmp/
RUN apt-get update && \
    apt-get install -y --no-install-recommends git python3-vcstool && \
    vcs import src < /tmp/ai_sapiens_ci.repos && \
    rm -rf /var/lib/apt/lists/*

COPY . ${COLCON_WS}/src/ai_sapiens

ENV ROS_DISTRO=jazzy

RUN cd ${COLCON_WS} && \
    apt-get update && \
    rosdep update && \
    rosdep install -i --from-path src --rosdistro $ROS_DISTRO --skip-keys="librealsense2" -y && \
    rm -rf /var/lib/apt/lists/*

RUN apt update && apt install ros-jazzy-rmw-zenoh-cpp -y

RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    MAKEFLAGS="-j8 -l8" colcon build --executor sequential --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc  && \
    echo "source ${COLCON_WS}/install/setup.bash" >> ~/.bashrc  && \
    echo "alias cb='colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF --parallel-workers 1'" >> ~/.bashrc && \
    echo "alias sb='source ~/.bashrc'" >> ~/.bashrc && \
    echo "alias zenoh='ros2 run rmw_zenoh_cpp rmw_zenohd'">> ~/.bashrc
