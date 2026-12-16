FROM ur5-humble:airbot-sensors-2026-09-18
USER root
COPY python /opt/nero/python
COPY vendor /opt/nero/src
COPY control_gate /opt/nero/control_gate
ENV PYTHONPATH=/opt/nero/python
SHELL ["/bin/bash", "-c"]
RUN source /opt/ros/humble/setup.bash && cd /opt/nero && \
    colcon build --merge-install --packages-up-to agx_arm_ctrl topic_based_ros2_control --cmake-args -DBUILD_TESTING=OFF && \
    source install/local_setup.bash && python3 -c 'from agx_arm_ctrl import agx_arm_ctrl_single_node; import can' && \
    chmod +x /opt/nero/control_gate && rm -rf build log
USER ros
