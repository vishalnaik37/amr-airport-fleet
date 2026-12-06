# ROS 2 Jazzy side of the AMR fleet in a container: Nav2, SLAM Toolbox, Open-RMF (traffic schedule, task dispatcher,
# fleet adapter), the LiDAR merger, bag-run tasks, scenarios and RViz. Isaac Sim stays on the host and talks to it over
# DDS (host network). Build and run it with tools/ros_docker.sh (README, "Docker: the ROS 2 side").
#
# The image holds the dependencies only. The workspace is mounted from the host at its own path, and colcon builds it
# inside the container into Docker volumes (build/, install/, log/), so the host's own build is left alone.
FROM ros:jazzy-ros-base

ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000
ENV DEBIAN_FRONTEND=noninteractive

# Build tools, both DDS implementations, RViz and small utilities used by the scripts
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions python3-yaml python3-numpy \
        ros-jazzy-rmw-fastrtps-cpp ros-jazzy-rmw-cyclonedds-cpp \
        ros-jazzy-rviz2 ros-jazzy-nav2-rviz-plugins ros-jazzy-rmf-visualization-rviz2-plugins \
        iproute2 procps less nano \
    && rm -rf /var/lib/apt/lists/*

# Everything the workspace's packages depend on, read from their package.xml files (the only files of src/ in the
# build context, see .dockerignore). Test dependencies are left out.
COPY --chmod=644 src /tmp/ws_src
RUN apt-get update && rosdep update --rosdistro jazzy \
    && rosdep install --from-paths /tmp/ws_src --ignore-src -y --rosdistro jazzy \
        --dependency-types build --dependency-types buildtool --dependency-types build_export \
        --dependency-types buildtool_export --dependency-types exec \
    && rm -rf /var/lib/apt/lists/* /tmp/ws_src

# A user with the host user's ids, so files written into the mounted workspace belong to the host user. The base
# image's "ubuntu" user (uid 1000) makes way for it.
RUN if getent passwd ${USER_UID} > /dev/null; then userdel -r "$(getent passwd ${USER_UID} | cut -d: -f1)"; fi \
    && if ! getent group ${USER_GID} > /dev/null; then groupadd -g ${USER_GID} ${USERNAME}; fi \
    && useradd -m -s /bin/bash -u ${USER_UID} -g ${USER_GID} ${USERNAME} \
    && echo 'source /opt/ros/jazzy/setup.bash' >> /home/${USERNAME}/.bashrc \
    && echo '[ -f "$AMR_WS/install/setup.bash" ] && source "$AMR_WS/install/setup.bash"' >> /home/${USERNAME}/.bashrc

COPY docker/entrypoint.sh /usr/local/bin/amr_entrypoint.sh
RUN chmod 755 /usr/local/bin/amr_entrypoint.sh
ENTRYPOINT ["/usr/local/bin/amr_entrypoint.sh"]
CMD ["bash"]
