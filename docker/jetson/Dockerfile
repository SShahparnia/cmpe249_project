# Jetson ROS stack (Module 2 / Block E): Ubuntu 22.04 + ROS 2 Humble (arm64) in a container.
# The board runs JetPack 7 (L4T R39, Ubuntu 24.04), which has no Humble debs, so SLAM, Nav2,
# the planners, the recorder and the power logger run in here with host networking.
# Same ROS distro and package versions as the sim machine (docs/common_rules.md rule 1).
# Build and run through scripts/jetson/ros.sh; see docs/jetson_setup.md.
FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 LC_ALL=C.UTF-8
# Orin's Cortex-A78AE trips OpenBLAS's core auto-detection: apt numpy then fails its BLAS
# sanity check once torch is loaded. Pinning the core type is the standard Jetson workaround.
ENV OPENBLAS_CORETYPE=ARMV8

# Same ROS package list as scripts/jetson/setup_jetson.sh, plus what the planners and the
# offline tools need (octomap for ARiADNE-ROS-Planner; numpy/pandas/scipy/skimage).
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-slam-toolbox \
      ros-humble-navigation2 \
      ros-humble-nav2-bringup \
      ros-humble-turtlebot4-navigation \
      ros-humble-rmw-cyclonedds-cpp \
      ros-humble-octomap-server \
      ros-humble-octomap-msgs \
      ros-dev-tools \
      python3-colcon-common-extensions \
      python3-rosdep \
      python3-pip \
      python3-numpy python3-yaml python3-pandas python3-scipy python3-matplotlib python3-skimage \
      stress-ng openssh-client iputils-ping iproute2 procps sudo \
 && rm -rf /var/lib/apt/lists/*

# ARiADNE-ROS-Planner: CPU PyTorch, as in its README and on the sim machine.
# arm64 only: apt numpy 1.21 uses the system OpenBLAS (pulled in by scipy/skimage), which
# clashes with the OpenBLAS bundled in the torch wheel ("numpy fails sanity check" when torch
# is imported first). pip numpy 1.26 bundles its own BLAS; it is still numpy 1.x, so the apt
# extensions built against 1.21 (ROS msgs, scipy, pandas, skimage) keep working.
# apt scipy 1.8 / skimage 0.18 link the system OpenBLAS too: with torch loaded, scipy.linalg.inv
# deadlocks or fails with "undefined symbol sbgemm_" (rl_planner uses both). The pip wheels
# bundle their own BLAS and accept numpy 1.26.
# pip may pull a newer setuptools into /usr/local, which breaks colcon's ament_python builds
# on Humble, so it is removed again.
RUN python3 -m pip install --no-cache-dir --ignore-installed "numpy==1.26.4" \
 && echo 'numpy==1.26.4' > /tmp/c.txt \
 && python3 -m pip install --no-cache-dir -c /tmp/c.txt torch --index-url https://download.pytorch.org/whl/cpu \
 && python3 -m pip install --no-cache-dir -c /tmp/c.txt --ignore-installed "scipy==1.11.4" "scikit-image==0.22.0" \
 && python3 -m pip install --no-cache-dir -c /tmp/c.txt rospkg \
 && if [ -d /usr/local/lib/python3.10/dist-packages/setuptools ]; then python3 -m pip uninstall -y setuptools; fi \
 && python3 -c "import torch, numpy, scipy, pandas, skimage, setuptools; print('torch', torch.__version__, 'numpy', numpy.__version__, 'scipy', scipy.__version__, 'pandas', pandas.__version__, 'setuptools', setuptools.__version__)" \
 && bash -c "source /opt/ros/humble/setup.bash && python3 -c 'import torch, rclpy, numpy; from nav_msgs.msg import OccupancyGrid; print(\"rclpy ok\")'"

# roadmap-explorer (Module 7 fallback, 2026-11-29): its package.xml build dependencies that the
# list above does not already bring in. A separate layer, so adding it keeps the layers above cached.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-pcl-ros \
      nlohmann-json3-dev \
      libboost-dev \
      ros-humble-nav2-theta-star-planner \
 && rm -rf /var/lib/apt/lists/*

# Same user and UID as on the board, so files written to the bind-mounted repo (logs/,
# build/, install/) belong to that user on the host. Passwordless sudo inside the container only.
ARG USERNAME=sjsujetson
ARG UID=1000
ARG GID=1000
RUN groupadd -g "$GID" "$USERNAME" \
 && useradd -m -u "$UID" -g "$GID" -s /bin/bash "$USERNAME" \
 && echo "$USERNAME ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/90-$USERNAME \
 && chmod 440 /etc/sudoers.d/90-$USERNAME

# The repo is bind-mounted at the same path as on the host (scripts/jetson/ros.sh), so paths
# in manifests and in ~/.bashrc are the same inside and outside the container.
ARG REPO=/home/sjsujetson/cmpe249_project
RUN echo "source $REPO/scripts/ros_env.sh" >> /home/$USERNAME/.bashrc

USER $USERNAME
WORKDIR $REPO
CMD ["sleep", "infinity"]
