# PC side of the system: ROS 2 Jazzy + visualisation and teleop tools.
FROM osrf/ros:jazzy-desktop

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-jazzy-teleop-twist-keyboard \
      ros-jazzy-plotjuggler-ros \
 && rm -rf /var/lib/apt/lists/*

# Source ROS in every shell (docker compose exec / run).
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc
WORKDIR /ros
