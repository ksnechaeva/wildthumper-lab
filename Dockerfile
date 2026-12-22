FROM ros:humble-ros-base-jammy
ENV DEBIAN_FRONTEND=noninteractive GZ_VERSION=harmonic
RUN apt-get update && apt-get install -y --no-install-recommends curl ca-certificates gnupg && \
    curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/gazebo.gpg && \
    echo "deb [signed-by=/usr/share/keyrings/gazebo.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" >/etc/apt/sources.list.d/gazebo.list && \
    apt-get update && apt-get install -y --no-install-recommends \
    gz-harmonic ros-humble-ros-gzharmonic ros-humble-rviz2 ros-humble-robot-state-publisher \
    ros-humble-tf2-ros libgz-sim8-dev rapidjson-dev libopencv-dev libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev libjsoncpp-dev libeigen3-dev libgl1-mesa-dri mesa-utils \
    python3-colcon-common-extensions liburdfdom-tools build-essential cmake git pkg-config gawk rsync file ccache python-is-python3 \
    python3-dev python3-pip python3-dateutil python3-pyparsing python3-numpy python3-lxml python3-scipy python3-psutil \
    python3-matplotlib python3-wxgtk4.0 python3-future python3-pexpect python3-serial python3-setuptools python3-wheel \
    xvfb x11vnc openbox xterm xauth dbus-x11 fonts-dejavu-core locales && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir 'empy==3.3.4' pexpect pymavlink MAVProxy \
    dronecan intelhex 'setuptools<81' packaging pyserial ptyprocess pyyaml
RUN useradd -m -s /bin/bash student && mkdir /lab && chown student:student /lab
USER student
WORKDIR /lab
COPY --chown=student:student scripts/dependencies.sh scripts/
RUN bash scripts/dependencies.sh
COPY --chown=student:student . .
RUN . /opt/ros/humble/setup.sh && python3 scripts/test_model.py && colcon build && \
    check_urdf build/mobile_manipulator/description/robot.urdf && \
    GZ_SIM_RESOURCE_PATH=/lab/src/mobile_manipulator/models gz sdf -k build/mobile_manipulator/description/lab.sdf
ENV DISPLAY=:1 LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1
CMD ["bash","scripts/desktop.sh"]
