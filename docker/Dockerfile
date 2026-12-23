FROM ros:jazzy

WORKDIR /root

ARG ONNXRUNTIME_VERSION=1.23.2
ARG INSTALL_JETSON_TENSORRT=auto

COPY scripts/install_onnxruntime.sh scripts/install_jetson_tensorrt.sh /tmp/
RUN apt-get update && \
    apt-get install -y --no-install-recommends curl ca-certificates unzip xz-utils vim nano tmux && \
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

RUN apt-get update && \
    apt-get install -y ros-jazzy-rmw-zenoh-cpp ros-jazzy-diagnostic-aggregator && \
    rm -rf /var/lib/apt/lists/*

RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    MAKEFLAGS="-j8 -l8" colcon build --executor sequential --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc  && \
    echo "source ${COLCON_WS}/install/setup.bash" >> ~/.bashrc  && \
    echo "export ZENOH_CONFIG_OVERRIDE=transport/shared_memory/enabled=true" >> ~/.bashrc && \
    echo "alias cb='colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF --parallel-workers 1'" >> ~/.bashrc && \
    echo "alias sb='source ~/.bashrc'" >> ~/.bashrc && \
    echo "alias zenoh='ros2 run rmw_zenoh_cpp rmw_zenohd'">> ~/.bashrc

ARG TARGETARCH
ARG S6_OVERLAY_VERSION=3.2.3.0

RUN set -eu; \
    case "$TARGETARCH" in \
      amd64) S6_ARCH=x86_64 ;; \
      arm64) S6_ARCH=aarch64 ;; \
      *) echo "Unsupported TARGETARCH: $TARGETARCH" >&2; exit 1 ;; \
    esac; \
    for arch in noarch "$S6_ARCH"; do \
      curl -fsSL --retry 3 "https://github.com/just-containers/s6-overlay/releases/download/v${S6_OVERLAY_VERSION}/s6-overlay-${arch}.tar.xz" -o /tmp/s6-overlay.tar.xz; \
      tar -C / -Jxpf /tmp/s6-overlay.tar.xz; \
      rm -f /tmp/s6-overlay.tar.xz; \
    done

ENV PATH=/command:${PATH}

ARG CYCLO_MANAGER_VERSION=1.2.3
RUN apt-get update && \
    apt-get install -y --no-install-recommends python3-venv && \
    rm -rf /var/lib/apt/lists/* && \
    git clone --depth 1 --branch "${CYCLO_MANAGER_VERSION}" \
      https://github.com/ROBOTIS-GIT/cyclo_manager.git /opt/cyclo_manager && \
    python3 -m venv /opt/s6-agent && \
    /opt/s6-agent/bin/pip install --no-cache-dir -r /opt/cyclo_manager/requirements-agent.txt && \
    echo /opt/cyclo_manager > "$(/opt/s6-agent/bin/python -c 'import site; print(site.getsitepackages()[0])')/cyclo_manager.pth" && \
    ln -s /opt/s6-agent/bin/uvicorn /usr/local/bin/uvicorn

COPY docker/s6-agent/ /etc/s6-overlay/s6-rc.d/s6-agent/
RUN mkdir -p /etc/s6-overlay/s6-rc.d/user/contents.d && \
    touch /etc/s6-overlay/s6-rc.d/user/contents.d/s6-agent

# Keep ROS 2 services and their loggers out of the autostart bundle.
COPY docker/s6-services/ /etc/s6-overlay/s6-rc.d/
RUN set -eu; \
    cd /etc/s6-overlay/s6-rc.d; \
    mv common /usr/local/lib/s6-services; \
    for service in zenoh_daemon ai_sapiens_bringup ai_sapiens_sim2real; do \
      chmod +x "$service/run" "$service/finish" "$service-log/run"; \
      install -d -o nobody -g nogroup -m 2755 "/var/log/$service"; \
    done

ENTRYPOINT ["/init"]
