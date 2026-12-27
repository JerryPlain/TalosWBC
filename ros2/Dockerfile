# ROS 2 Humble with everything that TalosWBC needs. Build it from the root of the repository:
#
#     docker build -f ros2/Dockerfile -t taloswbc .
FROM osrf/ros:humble-desktop

RUN apt-get update && apt-get install -y --no-install-recommends python3-pip && rm -rf /var/lib/apt/lists/*
# the pip of Ubuntu 22.04 is too old: it would install an empty package called UNKNOWN
RUN pip3 install --no-cache-dir --upgrade pip

COPY pyproject.toml README.md LICENSE /opt/taloswbc/
COPY src /opt/taloswbc/src
RUN pip3 install --no-cache-dir /opt/taloswbc

COPY ros2/taloswbc_msgs /ws/src/taloswbc_msgs
COPY ros2/taloswbc_ros /ws/src/taloswbc_ros
WORKDIR /ws
RUN . /opt/ros/humble/setup.sh && colcon build && echo "source /ws/install/setup.bash" >> /root/.bashrc

CMD ["bash", "-c", "source install/setup.bash && ros2 launch taloswbc_ros talos.launch.py"]
