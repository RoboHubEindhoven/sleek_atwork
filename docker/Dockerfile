# Copyright (C) 2025  RoboHub Eindhoven
#
# This program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public License
# version 2 as published by the Free Software Foundation.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

# ROS distribution to use
ARG ROS_DISTRO=humble
#################################
# Install Apt packages for ROS2 #
#################################
FROM ros:${ROS_DISTRO} AS dev
ENV ROS_DISTRO=${ROS_DISTRO}
SHELL ["/bin/bash", "-lc"]

# Install basic apt packages
RUN apt-get update && apt-get install -y --no-install-recommends \
    cmake unzip wget git apt-utils software-properties-common\
    python3-pip libcanberra-gtk-module libcanberra-gtk3-module fuse3 libfuse2 libqt5svg5-dev nano

# Install additional ROS packages
RUN apt-get update && apt-get install -y --no-install-recommends \ 
    libspdlog-dev libsuitesparse-dev qtdeclarative5-dev qt5-qmake libqglviewer-dev-qt5 libeigen3-dev libpcl-dev \ 
    ros-${ROS_DISTRO}-moveit \
    ros-${ROS_DISTRO}-rviz-common ros-${ROS_DISTRO}-xacro\
    ros-${ROS_DISTRO}-robot-localization ros-${ROS_DISTRO}-joint-state-publisher ros-${ROS_DISTRO}-robot-state-publisher ros-${ROS_DISTRO}-vision-msgs \
    ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    ros-${ROS_DISTRO}-teleop-twist-keyboard

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Development Environment
ARG USERNAME=devuser
ARG UID=1000
ARG GID=${UID}
ARG H=/home/${USERNAME}
# Create new user and home directory
RUN groupadd --gid $GID $USERNAME \
    && useradd --uid ${GID} --gid ${UID} --create-home ${USERNAME} \
    && echo ${USERNAME} ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME} \
    && mkdir -p ${H} \
    && chown -R ${UID}:${GID} ${H}

# Set up the entrypoint
WORKDIR ${H}
COPY ./docker/entrypoint.sh /
ENTRYPOINT [ "/entrypoint.sh" ]

# Set the user and source entrypoint in the user's .bashrc file
USER ${USERNAME}
RUN echo "source /entrypoint.sh" >> /home/${USERNAME}/.bashrc

##########################################
# Overlay Workspace for Sleek Base #
##########################################
FROM dev AS sleek-base

RUN mkdir -p ${H}/sleek_base_ws/src/ \
    && chown -R ${UID}:${GID} ${H}/sleek_base_ws/ \
    && mkdir -p /tmp/gazebo/ \
    && chown -R ${UID}:${GID} /tmp/gazebo 
 
#${H}/sleek_base_ws/src/gazebo_ros_pkgs
# arm64 gazebo classic installation
RUN if uname -m | grep -i -E "arm64|aarch64" > /dev/null; then \
    cd /tmp/gazebo \
    && wget "https://launchpad.net/~openrobotics/+archive/ubuntu/gazebo11-non-amd64/+build/24866894/+files/gazebo-plugin-base_11.10.2+dfsg-1osrf6_arm64.deb" \
    && wget "https://launchpad.net/~openrobotics/+archive/ubuntu/gazebo11-non-amd64/+build/24866894/+files/gazebo_11.10.2+dfsg-1osrf6_arm64.deb" \
    && wget "https://launchpad.net/~openrobotics/+archive/ubuntu/gazebo11-non-amd64/+build/24866894/+files/libgazebo-dev_11.10.2+dfsg-1osrf6_arm64.deb" \
    && wget "https://launchpad.net/~openrobotics/+archive/ubuntu/gazebo11-non-amd64/+build/24866894/+files/libgazebo11_11.10.2+dfsg-1osrf6_arm64.deb" \
    && sudo chmod 777 * \
    && sudo apt-get install -y --no-install-recommends ./* \
    && sudo mkdir -p /tmp/gazebo/gazebo_ros_ws/src \
    && sudo chown -R ${UID}:${GID} /tmp/gazebo/gazebo_ros_ws; \
    fi

ADD ./sleek_gazebo/gazebo_ros_pkgs /tmp/gazebo/gazebo_ros_ws/src/gazebo_ros_pkgs    

RUN if uname -m | grep -i -E "arm64|aarch64" > /dev/null; then \
    source /opt/ros/${ROS_DISTRO}/setup.bash \
    && cd /tmp/gazebo/gazebo_ros_ws/src \
    && git clone -b humble https://github.com/ros-controls/gazebo_ros2_control.git \
    && sudo apt-get install -y --no-install-recommends ros-humble-ros2-control \
    && cd /tmp/gazebo/gazebo_ros_ws \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src -r -y \
    && colcon build --symlink-install --parallel-workers 2; \
    fi

ADD ./sleek_base ${H}/sleek_base_ws/src/sleek_base/
WORKDIR ${H}/sleek_base_ws/
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && if uname -m | grep -i -E "arm64|aarch64" > /dev/null; then source /tmp/gazebo/gazebo_ros_ws/install/setup.bash; fi \
    && sudo apt-get update -y \
    && sudo apt-get upgrade -y \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src --rosdistro ${ROS_DISTRO} -y \
    && colcon build --symlink-install --parallel-workers 2

# Set up the entrypoint
COPY ./docker/entrypoint.sh /
ENTRYPOINT [ "/entrypoint.sh" ]

##########################################
# Overlay Workspace for Sleek Navigation #
##########################################
FROM dev AS overlay-nav
RUN mkdir -p ${H}/sleek_nav_ws/src/ \
    && chown -R ${UID}:${GID} ${H}/sleek_nav_ws/ 

# Build the overlay Colcon workspace, installing dependencies first.
ADD ./sleek_navigation ${H}/sleek_nav_ws/src/sleek_navigation/
WORKDIR ${H}/sleek_nav_ws/
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && sudo apt-get update -y \
    && sudo apt-get upgrade -y \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src --rosdistro ${ROS_DISTRO} -y \
    && colcon build --symlink-install --parallel-workers 2

# Set up the entrypoint
COPY ./docker/entrypoint.sh /
ENTRYPOINT [ "/entrypoint.sh" ]


##########################################
# Overlay Workspace for Sleek Simulation #
##########################################
FROM sleek-base AS overlay-sim

RUN mkdir -p ${H}/sleek_sim_ws/src/ \
    && chown -R ${UID}:${GID} ${H}/sleek_sim_ws/ 

# This ADD is deviating from the rest, only include the sleek_gazebo package (gazebo_ros_pkgs already installed in sleek-base layer)
ADD ./sleek_gazebo/sleek_gazebo ${H}/sleek_sim_ws/src/sleek_gazebo

# Build the overlay Colcon workspace, installing dependencies first.
WORKDIR ${H}/sleek_sim_ws/
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && source ${H}/sleek_base_ws/install/setup.bash \
    && if uname -m | grep -i -E "arm64|aarch64" > /dev/null; then source /tmp/gazebo/gazebo_ros_ws/install/setup.bash; fi \
    && sudo apt-get update -y \
    && sudo apt-get upgrade -y \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src --rosdistro ${ROS_DISTRO} -y \
    && colcon build --symlink-install --parallel-workers 2

# Set up the entrypoint
COPY ./docker/entrypoint.sh /
ENTRYPOINT [ "/entrypoint.sh" ]


##############################################
# Overlay Workspace for Sleek Behaviour Tree #
##############################################
FROM sleek-base AS overlay-bt

RUN mkdir -p ${H}/sleek_bt_ws/src/ \
    && chown -R ${UID}:${GID} ${H}/sleek_bt_ws/ 

# Install packages for behaviour tree software
# Download Groot2 AppImage and place it in the home folder.
# Set the working directory to /tmp/groot2
WORKDIR /tmp/groot2
# Download Groot2.AppImage and ensure it's placed in the /tmp/groot2 directory
RUN curl -o /tmp/groot2/Groot2.AppImage https://s3.us-west-1.amazonaws.com/download.behaviortree.dev/groot2_linux_installer/Groot2-v1.6.1-x86_64.AppImage && \
    chmod a+x /tmp/groot2/Groot2.AppImage
# Move Groot to the home directory
RUN mv /tmp/groot2/Groot2.AppImage /home/${USERNAME} \ 
&& chown ${UID}:${GID} /home/${USERNAME}/Groot2.AppImage

# Remove display warnings
RUN mkdir /tmp/runtime-root
ENV XDG_RUNTIME_DIR "/tmp/runtime-root"
RUN chmod -R 0700 /tmp/runtime-root
ENV NO_AT_BRIDGE 1

# Clone BehaviorTree.CPP
WORKDIR ${H}/sleek_bt_ws/src
RUN git clone https://github.com/BehaviorTree/BehaviorTree.ROS2
RUN git clone https://github.com/BehaviorTree/BehaviorTree.CPP.git

# Build the overlay Colcon workspace, installing dependencies first.
# both task planner + behaviour tree + sleek vision interfaces
ADD ./sleek_vision/sleek_vision_interfaces ${H}/sleek_bt_ws/src/sleek_vision_interfaces
ADD ./sleek_behavior_tree ${H}/sleek_bt_ws/src/sleek_behavior_tree
ADD ./sleek_task_planner ${H}/sleek_bt_ws/src/sleek_task_planner
WORKDIR ${H}/sleek_bt_ws/
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && source ${H}/sleek_base_ws/install/setup.bash \
    && if uname -m | grep -i -E "arm64|aarch64" > /dev/null; then source /tmp/gazebo/gazebo_ros_ws/install/setup.bash; fi \
    && sudo apt-get update -y \
    && sudo apt-get upgrade -y \
    && sudo apt-get install -y \
        nlohmann-json3-dev \
        python3-pip \
        python3-matplotlib \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src --rosdistro ${ROS_DISTRO} -y \
    && pip3 install --no-cache-dir rosbags \
    && sudo apt-get install -y python3-matplotlib \
    && colcon build --symlink-install --parallel-workers 2

# Set up the entrypoint
COPY ./docker/entrypoint.sh /
ENTRYPOINT [ "/entrypoint.sh" ]
