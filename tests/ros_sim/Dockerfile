# Hardware-free end-to-end test of the recorder on ROS 2 Humble.
#   docker build -t autorec-sim -f tests/ros_sim/Dockerfile --build-context rwr_system=<path to rwr_system> .
#   docker run --rm autorec-sim
FROM ros:humble
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip python3-opencv \
      ros-humble-cv-bridge ros-humble-rosbag2-py ros-humble-rosbag2-storage-default-plugins \
      ros-humble-rmw-cyclonedds-cpp && rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir "numpy<2" h5py scipy pyyaml pytest
COPY --from=rwr_system . /ws/src/rwr_system
WORKDIR /ws
RUN . /opt/ros/humble/setup.sh && colcon build --packages-select ingress logger --cmake-args -DBUILD_TESTING=OFF
# newer setuptools (PEP 660 editable) only after colcon, it breaks ament_cmake_python
RUN pip3 install --no-cache-dir -U pip "setuptools>=64,<70" && pip3 install --no-deps -e /ws/src/rwr_system
COPY . /autorec
CMD ["bash", "/autorec/tests/ros_sim/run_sim.sh"]
