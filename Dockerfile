FROM ros:jazzy-ros-base AS builder
WORKDIR /ws/src/scan_slam
COPY . .
RUN apt-get update -qq && apt-get install -y -qq \
    cmake g++ libeigen3-dev python3-colcon-common-extensions \
    ros-jazzy-rclcpp-lifecycle ros-jazzy-rclcpp-components \
    ros-jazzy-sensor-msgs ros-jazzy-nav-msgs ros-jazzy-geometry-msgs \
    ros-jazzy-diagnostic-msgs ros-jazzy-lifecycle-msgs \
    ros-jazzy-std-msgs ros-jazzy-std-srvs ros-jazzy-tf2-ros && \
    rm -rf /var/lib/apt/lists/*
WORKDIR /ws
RUN bash -lc "source /opt/ros/jazzy/setup.bash && \
    colcon build --packages-select scan_slam \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF"

FROM ros:jazzy-ros-base
RUN apt-get update -qq && apt-get install -y -qq \
    ros-jazzy-rclcpp-lifecycle ros-jazzy-rclcpp-components \
    ros-jazzy-sensor-msgs ros-jazzy-nav-msgs ros-jazzy-geometry-msgs \
    ros-jazzy-diagnostic-msgs ros-jazzy-lifecycle-msgs \
    ros-jazzy-std-msgs ros-jazzy-std-srvs ros-jazzy-tf2-ros && \
    rm -rf /var/lib/apt/lists/*
COPY --from=builder /ws/install /opt/scan_slam
ENTRYPOINT ["/bin/bash", "-lc", "source /opt/ros/jazzy/setup.bash && source /opt/scan_slam/setup.bash && exec \"$@\"", "--"]
CMD ["ros2", "launch", "scan_slam", "localizer.launch.py", "profile:=prod"]
