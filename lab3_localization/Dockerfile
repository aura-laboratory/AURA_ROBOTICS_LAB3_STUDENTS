ARG ROS_BASE=osrf/ros:jazzy-desktop@sha256:2f520187e84304fffb60d19c9a7d8e2e79d563a6e579a090427e5994eb1b8c45
FROM ${ROS_BASE}

# The Jazzy desktop image includes RViz, NumPy, colcon and rosidl.
WORKDIR /opt/aura-lab3
COPY interfaces/ src/aura_lab3_msgs/
COPY rviz_plugin/ src/aura_lab3_rviz/
RUN bash -ec 'source /opt/ros/jazzy/setup.bash && colcon build --base-paths src --packages-up-to aura_lab3_rviz'
RUN bash -ec 'source install/setup.bash && /usr/bin/python3 -c "from aura_lab3_msgs.msg import SensorFrame; SensorFrame(left_delta_rad=0.0, right_delta_rad=0.0)"'
