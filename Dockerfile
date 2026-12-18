# Surgical Robotics Challenge (RAL 2022, Munawar et al.) -- AMBF 3.0 + ROS 2 Jazzy, headless demo
#
# Builds, inside one ROS 2 Jazzy image (Ubuntu 24.04):
#   * AMBF 3.0 simulator (WPI-AIM/ambf, branch ambf-3.0 pinned to the last commit on or before this
#     repository's HEAD date, 2026-06-19) with its ROS 2 modules (ambf_server, ambf_client, ambf_msgs)
#   * this repository's Python package (scripts/, pip install -e)
#
# Build:   docker build --progress=plain -t osrr/surgical-robotics-ai__surgical_robotics_challenge:demo .
#
# Run the headless demo (CPU only, Xvfb + Mesa llvmpipe; a few minutes):
#          docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=90 \
#              --name osrr_src osrr/surgical-robotics-ai__surgical_robotics_challenge:demo
#   1. PSM kinematics self-test (FK -> IK -> FK on random joint configurations, no simulator)
#   2. launches ambf_simulator with the paper's scene (simple suturing phantom + two PSMs + ECM)
#   3. drives PSM1/PSM2 through the CRTK method API (servo_jp) and checks the measured joint positions
#   4. runs the challenge evaluation (evaluation.py) for Task 1, 2 and 3 against the upstream
#      verification script that moves the needle through the holes, and checks "Task Successful".
#   Ends with "[demo] RESULT: PASS|FAIL".
#
# Interactive simulator (Linux host with X11):
#          xhost +local:docker
#          docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#              osrr/surgical-robotics-ai__surgical_robotics_challenge:demo ./run_env_SIMPLE_LND_420006.sh
# Build args: MAKE_JOBS (default 3), AMBF_COMMIT.

FROM ros:jazzy-ros-base

ARG MAKE_JOBS=3
ARG AMBF_COMMIT=0d88fee33502c93f249a7770f64f35d2004cbd9e
ENV DEBIAN_FRONTEND=noninteractive

# AMBF apt requirements (non-ROS part of core/install/apt-requirements.txt), ROS 2 deps of the
# ambf ROS modules and of the challenge scripts, headless X for the demo
RUN apt-get update && apt-get install -y --no-install-recommends \
        curl ca-certificates libglvnd0 libgl1 libglx0 libegl1 pkg-config libglvnd-dev libxext6 libx11-6 \
        libegl1-mesa-dev build-essential python3-dev python3-pip libasound2-dev libusb-1.0-0-dev \
        libgl1-mesa-dev xorg-dev libyaml-cpp-dev freeglut3-dev libboost-dev libboost-program-options-dev \
        libboost-filesystem-dev cmake python3-setuptools libopenmpi-dev zlib1g-dev python3-yaml \
        ros-jazzy-tf2 ros-jazzy-tf2-ros ros-jazzy-tf2-eigen ros-jazzy-tf2-geometry-msgs ros-jazzy-tf2-msgs \
        ros-jazzy-cv-bridge ros-jazzy-image-transport ros-jazzy-sensor-msgs-py ros-jazzy-image-geometry \
        ros-jazzy-orocos-kdl-vendor ros-jazzy-python-orocos-kdl-vendor \
        python3-numpy python3-scipy python3-opencv python3-matplotlib \
        xvfb x11-utils mesa-utils libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*

# ---- AMBF 3.0 (ROS 2 / colcon) ----
RUN mkdir -p /opt/ambf_ws/src/ambf \
    && curl -fsSL https://codeload.github.com/WPI-AIM/ambf/tar.gz/${AMBF_COMMIT} \
       | tar -xz -C /opt/ambf_ws/src/ambf --strip-components=1
WORKDIR /opt/ambf_ws
RUN . /opt/ros/jazzy/setup.sh \
    && MAKEFLAGS=-j${MAKE_JOBS} colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log

# ---- this repository ----
COPY . /ws/surgical_robotics_challenge
WORKDIR /ws/surgical_robotics_challenge
RUN python3 -m pip install --no-cache-dir --break-system-packages --no-deps -e scripts

RUN useradd -m -s /bin/bash demo && chown -R demo:demo /ws
USER demo
CMD ["/ws/surgical_robotics_challenge/docker/run_demo.sh"]
