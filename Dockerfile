# ROS 2 Jazzy + Gazebo Harmonic. Ubuntu 24.04 inside, because Omarchy is not a supported ROS 2 system.
FROM osrf/ros:jazzy-desktop

ARG UID=1000
ARG GID=1000

# packages.ros.org drops connections from here, so retry. The cache mount keeps finished downloads between tries and between builds.
RUN --mount=type=cache,target=/var/cache/apt/archives,sharing=locked \
    printf 'Acquire::Retries "5";\nAcquire::http::Timeout "30";\n' > /etc/apt/apt.conf.d/80-retries; \
    for attempt in 1 2 3 4 5 6; do \
      apt-get update && apt-get install -y \
        sudo git ros-dev-tools python3-opencv python3-pytest \
        ros-jazzy-ros-gz \
        ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
        ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-joint-state-publisher-gui \
        ros-jazzy-teleop-twist-keyboard ros-jazzy-cv-bridge ros-jazzy-tf2-tools \
        ros-jazzy-rosbridge-suite \
      && rm -rf /var/lib/apt/lists/* && exit 0; \
      echo "Download failed, try $attempt of 6. Waiting 60 s."; sleep 60; \
    done; exit 1

# Same user id as the host, so files created in ws/ stay yours and the X display accepts the container.
# The base image already has a user with uid 1000, which would take over the home folder, so remove it first.
RUN for u in $(getent passwd "$UID" | cut -d: -f1); do userdel "$u"; done \
 && for g in $(getent group "$GID" | cut -d: -f1); do groupdel "$g"; done \
 && groupadd -g "$GID" dev \
 && useradd -m -u "$UID" -g "$GID" -s /bin/bash dev \
 && echo 'dev ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/dev \
 && echo 'source /opt/ros/jazzy/setup.bash' >> /home/dev/.bashrc \
 && echo '[ -f ~/ws/install/setup.bash ] && source ~/ws/install/setup.bash' >> /home/dev/.bashrc

USER dev
WORKDIR /home/dev/ws
