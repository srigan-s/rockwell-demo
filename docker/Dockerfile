FROM ros:jazzy-ros-base

WORKDIR /workspace/dock_to_workcell
COPY . .

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    ros-jazzy-ros-gz \
    ros-jazzy-nav2-bringup \
    ros-jazzy-rviz2 \
  && rm -rf /var/lib/apt/lists/*

RUN chmod +x docker/entrypoint.sh scripts/*.sh
RUN . /opt/ros/jazzy/setup.sh && colcon build --symlink-install

ENTRYPOINT ["/workspace/dock_to_workcell/docker/entrypoint.sh"]
CMD ["ros2", "launch", "dock_to_workcell_bringup", "simulation.launch.py", "headless:=true"]
